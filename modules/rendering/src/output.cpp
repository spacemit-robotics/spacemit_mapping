// SPDX-License-Identifier: Apache-2.0
/**
 * @file output.cpp
 * @brief Manage EGL contexts, DMA buffers and DRM presentation.
 */

#include "output.h"

#include <drm_fourcc.h>
#include <fcntl.h>
#include <linux/dma-heap.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <stdexcept>
#include <system_error>

namespace spacemit_mapping::rendering::detail
{
namespace
{
using Clock = std::chrono::steady_clock;

[[noreturn]] void SystemError(const char* action)
{
    throw std::system_error(errno, std::generic_category(), action);
}

void EglCheck(bool pass, const char* action)
{
    if (!pass)
        throw std::runtime_error(
            std::string(action) + " (EGL " + std::to_string(eglGetError()) + ")");
}

GLuint Shader(GLenum type, const char* source)
{
    const GLuint object = glCreateShader(type);
    glShaderSource(object, 1, &source, nullptr);
    glCompileShader(object);
    GLint valid = 0;
    glGetShaderiv(object, GL_COMPILE_STATUS, &valid);
    if (!valid)
    {
        GLint length = 0;
        glGetShaderiv(object, GL_INFO_LOG_LENGTH, &length);
        std::string log(std::max(length, 1), '\0');
        glGetShaderInfoLog(object, length, nullptr, log.data());
        glDeleteShader(object);
        throw std::runtime_error("Rendering shader compilation: " + log);
    }
    return object;
}

GLuint Program(const std::vector<GLuint>& shaders)
{
    const GLuint object = glCreateProgram();
    for (auto stage : shaders)
        glAttachShader(object, stage);
    glLinkProgram(object);
    for (auto stage : shaders)
        glDeleteShader(stage);
    GLint valid = 0;
    glGetProgramiv(object, GL_LINK_STATUS, &valid);
    if (!valid)
    {
        GLint length = 0;
        glGetProgramiv(object, GL_INFO_LOG_LENGTH, &length);
        std::string log(std::max(length, 1), '\0');
        glGetProgramInfoLog(object, length, nullptr, log.data());
        glDeleteProgram(object);
        throw std::runtime_error("Rendering program link: " + log);
    }
    return object;
}
}  // namespace

void GlCheck(const char* action)
{
    const auto error = glGetError();
    if (error != GL_NO_ERROR)
        throw std::runtime_error(std::string(action) + " (GLES " + std::to_string(error) + ")");
}

void WaitGpu()
{
    GLsync fence = glFenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE, 0);
    if (!fence)
        throw std::runtime_error("Cannot create render completion fence");
    glFlush();
    const auto result = glClientWaitSync(fence, GL_SYNC_FLUSH_COMMANDS_BIT, 1000000000ULL);
    glDeleteSync(fence);
    if (result != GL_ALREADY_SIGNALED && result != GL_CONDITION_SATISFIED)
        throw std::runtime_error("Render completion fence failed or timed out");
}

GLuint GraphicsProgram(const char* vertex, const char* fragment)
{
    const auto first = Shader(GL_VERTEX_SHADER, vertex);
    GLuint second = 0;
    try
    {
        second = Shader(GL_FRAGMENT_SHADER, fragment);
    }
    catch (...)
    {
        glDeleteShader(first);
        throw;
    }
    return Program({first, second});
}

GLuint ComputeProgram(const char* source)
{
    return Program({Shader(GL_COMPUTE_SHADER, source)});
}

Output::Output(const RendererOptions& options)
    : options_(options), width_(options.width), height_(options.height)
{
    try
    {
        render_fd_ = ::open(options_.render_device.c_str(), O_RDWR | O_CLOEXEC);
        if (render_fd_ < 0)
            SystemError("Open rendering device");
        allocator_ = gbm_create_device(render_fd_);
        if (!allocator_)
            throw std::runtime_error("Cannot create buffer allocator");
        if (!options_.headless)
            OpenDisplay();
        OpenContext();
        for (auto& buffer : buffers_)
            Allocate(buffer);
    }
    catch (...)
    {
        Cleanup();
        throw;
    }
}

Output::~Output()
{
    Cleanup();
}

void Output::OpenDisplay()
{
    display_fd_ = ::open(options_.display_device.c_str(), O_RDWR | O_CLOEXEC);
    if (display_fd_ < 0)
        SystemError("Open display device");
    if (drmIsMaster(display_fd_) != 1)
        throw std::runtime_error("Display device is not available as DRM master");
    std::unique_ptr<drmModeRes, decltype(&drmModeFreeResources)> resources(
        drmModeGetResources(display_fd_), drmModeFreeResources);
    if (!resources)
        throw std::runtime_error("Cannot enumerate display resources");
    for (int i = 0; i < resources->count_connectors && !connector_; ++i)
    {
        std::unique_ptr<drmModeConnector, decltype(&drmModeFreeConnector)> connector(
            drmModeGetConnector(display_fd_, resources->connectors[i]), drmModeFreeConnector);
        if (!connector || connector->connection != DRM_MODE_CONNECTED || !connector->count_modes)
            continue;
        for (int j = 0; j < connector->count_encoders && !crtc_; ++j)
        {
            std::unique_ptr<drmModeEncoder, decltype(&drmModeFreeEncoder)> encoder(
                drmModeGetEncoder(display_fd_, connector->encoders[j]), drmModeFreeEncoder);
            if (!encoder)
                continue;
            if (encoder->crtc_id)
                crtc_ = encoder->crtc_id;
            else
                for (int k = 0; k < resources->count_crtcs; ++k)
                    if (encoder->possible_crtcs & (1U << k))
                    {
                        crtc_ = resources->crtcs[k];
                        break;
                    }
        }
        if (!crtc_)
            continue;
        connector_ = connector->connector_id;
        mode_ = connector->modes[0];
        for (int j = 0; j < connector->count_modes; ++j)
        {
            const auto& candidate = connector->modes[j];
            if (candidate.type & DRM_MODE_TYPE_PREFERRED)
                mode_ = candidate;
            if (candidate.hdisplay == options_.width && candidate.vdisplay == options_.height)
            {
                mode_ = candidate;
                break;
            }
        }
    }
    if (!connector_)
        throw std::runtime_error("No connected display with a usable CRTC");
    saved_ = drmModeGetCrtc(display_fd_, crtc_);
    if (!saved_)
        throw std::runtime_error("Cannot save display CRTC");
    for (int i = 0; i < resources->count_connectors; ++i)
    {
        std::unique_ptr<drmModeConnector, decltype(&drmModeFreeConnector)> c(
            drmModeGetConnector(display_fd_, resources->connectors[i]), drmModeFreeConnector);
        if (!c || !c->encoder_id)
            continue;
        std::unique_ptr<drmModeEncoder, decltype(&drmModeFreeEncoder)> e(
            drmModeGetEncoder(display_fd_, c->encoder_id), drmModeFreeEncoder);
        if (e && e->crtc_id == crtc_)
            saved_connectors_.push_back(c->connector_id);
    }
    width_ = mode_.hdisplay;
    height_ = mode_.vdisplay;
}

void Output::OpenContext()
{
    auto platform = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(
        eglGetProcAddress("eglGetPlatformDisplayEXT"));
    if (!platform)
        throw std::runtime_error("GBM EGL platform entry point unavailable");
    display_ = platform(EGL_PLATFORM_GBM_KHR, allocator_, nullptr);
    EglCheck(display_ != EGL_NO_DISPLAY && eglInitialize(display_, nullptr, nullptr) &&
            eglBindAPI(EGL_OPENGL_ES_API),
        "Initialize rendering display");
    const EGLint attributes[] = {EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT, EGL_NONE};
    EGLConfig config{};
    EGLint count = 0;
    EglCheck(eglChooseConfig(display_, attributes, &config, 1, &count) && count == 1,
        "Choose rendering configuration");
    const EGLint version[] = {EGL_CONTEXT_MAJOR_VERSION, 3, EGL_CONTEXT_MINOR_VERSION, 1, EGL_NONE};
    context_ = eglCreateContext(display_, config, EGL_NO_CONTEXT, version);
    EglCheck(context_ != EGL_NO_CONTEXT, "Create GLES context");
    if (!eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, context_))
    {
        const EGLint tiny[] = {EGL_WIDTH, 1, EGL_HEIGHT, 1, EGL_NONE};
        surface_ = eglCreatePbufferSurface(display_, config, tiny);
        EglCheck(
            surface_ != EGL_NO_SURFACE && eglMakeCurrent(display_, surface_, surface_, context_),
            "Activate GLES context");
    }
    create_image_ =
        reinterpret_cast<PFNEGLCREATEIMAGEKHRPROC>(eglGetProcAddress("eglCreateImageKHR"));
    destroy_image_ =
        reinterpret_cast<PFNEGLDESTROYIMAGEKHRPROC>(eglGetProcAddress("eglDestroyImageKHR"));
    image_texture_ = reinterpret_cast<PFNGLEGLIMAGETARGETTEXTURE2DOESPROC>(
        eglGetProcAddress("glEGLImageTargetTexture2DOES"));
    if (!create_image_ || !destroy_image_ || !image_texture_)
        throw std::runtime_error("Required DMA image entry points unavailable");
}

void Output::Allocate(Buffer& buffer)
{
    if (options_.headless)
    {
        const int heap = ::open("/dev/dma_heap/linux,cma", O_RDWR | O_CLOEXEC);
        if (heap >= 0)
        {
            buffer.stride = (width_ * 4 + 63) & ~63;
            dma_heap_allocation_data request{};
            request.len = std::uint64_t(buffer.stride) * height_;
            request.fd_flags = O_RDWR | O_CLOEXEC;
            const int result = ioctl(heap, DMA_HEAP_IOCTL_ALLOC, &request);
            const int error = errno;
            ::close(heap);
            if (result != 0)
            {
                errno = error;
                SystemError("Allocate output DMA buffer");
            }
            buffer.fd = static_cast<int>(request.fd);
        }
    }
    if (buffer.fd < 0)
    {
        buffer.allocation = gbm_bo_create(allocator_, width_, height_, GBM_FORMAT_XRGB8888,
            GBM_BO_USE_LINEAR | GBM_BO_USE_RENDERING);
        if (!buffer.allocation)
            throw std::runtime_error("Cannot allocate linear output buffer");
        buffer.fd = gbm_bo_get_fd(buffer.allocation);
        buffer.stride = static_cast<int>(gbm_bo_get_stride(buffer.allocation));
        if (buffer.fd < 0)
            SystemError("Export output buffer");
    }
    if (!options_.headless)
    {
        if (drmPrimeFDToHandle(display_fd_, buffer.fd, &buffer.gem) != 0)
            SystemError("Import display buffer");
        const std::uint32_t handles[] = {buffer.gem, 0, 0, 0},
                            pitches[] = {std::uint32_t(buffer.stride), 0, 0, 0},
                            offsets[] = {0, 0, 0, 0};
        if (drmModeAddFB2(display_fd_, width_, height_, DRM_FORMAT_XRGB8888, handles, pitches,
                offsets, &buffer.framebuffer, 0) != 0)
            SystemError("Register display framebuffer");
    }
    const EGLint image[] = {EGL_WIDTH, width_, EGL_HEIGHT, height_, EGL_LINUX_DRM_FOURCC_EXT,
        DRM_FORMAT_XRGB8888, EGL_DMA_BUF_PLANE0_FD_EXT, buffer.fd, EGL_DMA_BUF_PLANE0_OFFSET_EXT, 0,
        EGL_DMA_BUF_PLANE0_PITCH_EXT, buffer.stride, EGL_NONE};
    buffer.image = create_image_(display_, EGL_NO_CONTEXT, EGL_LINUX_DMA_BUF_EXT, nullptr, image);
    EglCheck(buffer.image != EGL_NO_IMAGE_KHR, "Import output image");
    auto storage = reinterpret_cast<PFNGLEGLIMAGETARGETRENDERBUFFERSTORAGEOESPROC>(
        eglGetProcAddress("glEGLImageTargetRenderbufferStorageOES"));
    if (!storage)
        throw std::runtime_error("Image renderbuffer entry point unavailable");
    glGenRenderbuffers(1, &buffer.color);
    glBindRenderbuffer(GL_RENDERBUFFER, buffer.color);
    storage(GL_RENDERBUFFER, buffer.image);
    glGenRenderbuffers(1, &buffer.depth);
    glBindRenderbuffer(GL_RENDERBUFFER, buffer.depth);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, width_, height_);
    glGenFramebuffers(1, &buffer.target);
    glBindFramebuffer(GL_FRAMEBUFFER, buffer.target);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, buffer.color);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, buffer.depth);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
        throw std::runtime_error("Output framebuffer is incomplete");
    GlCheck("Create output target");
}

void Output::Activate()
{
    EglCheck(eglMakeCurrent(display_, surface_, surface_, context_), "Activate renderer");
}

GLuint Output::Begin()
{
    Activate();
    next_ = (current_ + 1) % 3;
    return buffers_[next_].target;
}

void Output::WaitDisplay()
{
    const auto deadline = Clock::now() + std::chrono::seconds(2);
    while (pending_)
    {
        const auto remaining =
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count();
        if (remaining <= 0)
            throw std::runtime_error("Display page flip timed out");
        pollfd descriptor{display_fd_, POLLIN, 0};
        const int ready = poll(&descriptor, 1, static_cast<int>(remaining));
        if (ready < 0 && errno == EINTR)
            continue;
        if (ready <= 0 || (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)))
            throw std::runtime_error("Display page flip event failed");
        drmEventContext events{};
        events.version = DRM_EVENT_CONTEXT_VERSION;
        events.page_flip_handler = [](int, unsigned, unsigned, unsigned, void* flag)
        { *static_cast<bool*>(flag) = false; };
        if (drmHandleEvent(display_fd_, &events) != 0)
            SystemError("Read display event");
    }
}

FrameView Output::Present(std::uint64_t number)
{
    const auto start = Clock::now();
    auto& buffer = buffers_[next_];
    if (!options_.headless)
    {
        WaitDisplay();
        if (!changed_display_)
        {
            if (drmModeSetCrtc(
                    display_fd_, crtc_, buffer.framebuffer, 0, 0, &connector_, 1, &mode_) != 0)
                SystemError("Set display mode");
            changed_display_ = true;
        }
        else
        {
            pending_ = true;
            if (drmModePageFlip(display_fd_, crtc_, buffer.framebuffer, DRM_MODE_PAGE_FLIP_EVENT,
                    &pending_) != 0)
            {
                pending_ = false;
                SystemError("Submit display page flip");
            }
            if (options_.wait_for_display)
                WaitDisplay();
        }
    }
    flip_ms_ = options_.headless
        ? 0
        : std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    current_ = next_;
    return {buffer.fd, width_, height_, buffer.stride, number};
}

EGLImageKHR Output::ImportNv12(Nv12Buffer input)
{
    const EGLint attributes[] = {EGL_WIDTH, input.width, EGL_HEIGHT, input.height,
        EGL_LINUX_DRM_FOURCC_EXT, DRM_FORMAT_NV12, EGL_DMA_BUF_PLANE0_FD_EXT, input.dma_fd,
        EGL_DMA_BUF_PLANE0_OFFSET_EXT, 0, EGL_DMA_BUF_PLANE0_PITCH_EXT, input.stride_bytes,
        EGL_DMA_BUF_PLANE1_FD_EXT, input.dma_fd, EGL_DMA_BUF_PLANE1_OFFSET_EXT,
        input.stride_bytes * input.height, EGL_DMA_BUF_PLANE1_PITCH_EXT, input.stride_bytes,
        EGL_YUV_COLOR_SPACE_HINT_EXT, EGL_ITU_REC601_EXT, EGL_SAMPLE_RANGE_HINT_EXT,
        EGL_YUV_NARROW_RANGE_EXT, EGL_NONE};
    const auto image =
        create_image_(display_, EGL_NO_CONTEXT, EGL_LINUX_DMA_BUF_EXT, nullptr, attributes);
    EglCheck(image != EGL_NO_IMAGE_KHR, "Import NV12 image");
    return image;
}

void Output::ImageTexture(GLenum target, EGLImageKHR image)
{
    image_texture_(target, image);
}

void Output::ReleaseImage(EGLImageKHR image) noexcept
{
    if (image != EGL_NO_IMAGE_KHR)
        destroy_image_(display_, image);
}

void Output::Cleanup() noexcept
{
    if (changed_display_ && saved_)
    {
        try
        {
            WaitDisplay();
        }
        catch (...)
        {
        }
        drmModeSetCrtc(display_fd_, saved_->crtc_id, saved_->buffer_id, saved_->x, saved_->y,
            saved_connectors_.empty() ? nullptr : saved_connectors_.data(),
            static_cast<int>(saved_connectors_.size()),
            saved_->mode_valid ? &saved_->mode : nullptr);
    }
    // A partial open or failed activation can leave a different renderer current.
    // Do not delete its GL names or release its binding.
    const bool current = context_ != EGL_NO_CONTEXT && eglGetCurrentContext() == context_ &&
        eglGetCurrentDisplay() == display_;
    for (auto& buffer : buffers_)
    {
        if (current && buffer.target)
            glDeleteFramebuffers(1, &buffer.target);
        if (current && buffer.depth)
            glDeleteRenderbuffers(1, &buffer.depth);
        if (current && buffer.color)
            glDeleteRenderbuffers(1, &buffer.color);
        if (buffer.image != EGL_NO_IMAGE_KHR && destroy_image_)
            destroy_image_(display_, buffer.image);
        if (buffer.framebuffer)
            drmModeRmFB(display_fd_, buffer.framebuffer);
        if (buffer.gem)
        {
            drm_gem_close request{};
            request.handle = buffer.gem;
            ioctl(display_fd_, DRM_IOCTL_GEM_CLOSE, &request);
        }
        if (buffer.fd >= 0)
            ::close(buffer.fd);
        if (buffer.allocation)
            gbm_bo_destroy(buffer.allocation);
        buffer = {};
    }
    if (saved_)
        drmModeFreeCrtc(saved_);
    if (display_ != EGL_NO_DISPLAY)
    {
        if (current)
            eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        if (surface_ != EGL_NO_SURFACE)
            eglDestroySurface(display_, surface_);
        if (context_ != EGL_NO_CONTEXT)
            eglDestroyContext(display_, context_);
        eglTerminate(display_);
    }
    if (allocator_)
        gbm_device_destroy(allocator_);
    if (render_fd_ >= 0)
        ::close(render_fd_);
    if (display_fd_ >= 0)
        ::close(display_fd_);
}
}  // namespace spacemit_mapping::rendering::detail
