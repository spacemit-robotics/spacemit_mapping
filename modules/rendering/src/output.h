// SPDX-License-Identifier: Apache-2.0
/**
 * @file output.h
 * @brief Manage EGL contexts, DMA buffers and DRM presentation.
 */

#ifndef OUTPUT_H
#define OUTPUT_H

#include "spacemit_mapping/rendering/renderer.h"

#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl31.h>

#include <GLES2/gl2ext.h>
#include <gbm.h>
#include <xf86drm.h>
#include <xf86drmMode.h>

namespace spacemit_mapping::rendering::detail
{
void GlCheck(const char* operation);
void WaitGpu();
GLuint GraphicsProgram(const char* vertex, const char* fragment);
GLuint ComputeProgram(const char* source);

class Output
{
public:
    explicit Output(const RendererOptions& options);
    ~Output();
    void Activate();
    GLuint Begin();
    FrameView Present(std::uint64_t number);

    int GetWidth() const noexcept { return width_; }

    int GetHeight() const noexcept { return height_; }

    double FlipMs() const noexcept { return flip_ms_; }

    EGLImageKHR ImportNv12(Nv12Buffer input);
    void ReleaseImage(EGLImageKHR image) noexcept;
    void ImageTexture(GLenum target, EGLImageKHR image);

private:
    struct Buffer
    {
        gbm_bo* allocation = nullptr;
        int fd = -1, stride = 0;
        std::uint32_t gem = 0, framebuffer = 0;
        EGLImageKHR image = EGL_NO_IMAGE_KHR;
        GLuint color = 0, depth = 0, target = 0;
    };

    void OpenDisplay();
    void OpenContext();
    void Allocate(Buffer&);
    void WaitDisplay();
    void Cleanup() noexcept;
    RendererOptions options_;
    int render_fd_ = -1, display_fd_ = -1, width_ = 0, height_ = 0, current_ = -1, next_ = 0;
    gbm_device* allocator_ = nullptr;
    EGLDisplay display_ = EGL_NO_DISPLAY;
    EGLContext context_ = EGL_NO_CONTEXT;
    EGLSurface surface_ = EGL_NO_SURFACE;
    PFNEGLCREATEIMAGEKHRPROC create_image_ = nullptr;
    PFNEGLDESTROYIMAGEKHRPROC destroy_image_ = nullptr;
    PFNGLEGLIMAGETARGETTEXTURE2DOESPROC image_texture_ = nullptr;
    drmModeCrtc* saved_ = nullptr;
    std::vector<std::uint32_t> saved_connectors_;
    std::uint32_t connector_ = 0, crtc_ = 0;
    drmModeModeInfo mode_{};
    bool changed_display_ = false, pending_ = false;
    double flip_ms_ = 0;
    std::array<Buffer, 3> buffers_{};
};
}  // namespace spacemit_mapping::rendering::detail

#endif  // OUTPUT_H
