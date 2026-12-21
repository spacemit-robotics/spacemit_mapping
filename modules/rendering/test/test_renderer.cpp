// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_renderer.cpp
 * @brief Verify renderer settings and context lifecycle constraints.
 */

#include "spacemit_mapping/rendering/renderer.h"

#include <GLES3/gl31.h>
#include <linux/dma-buf.h>
#include <sys/ioctl.h>
#include <sys/mman.h>

#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

namespace
{

using spacemit_mapping::rendering::FrameView;
using spacemit_mapping::rendering::Renderer;
using spacemit_mapping::rendering::RendererOptions;

void Require(bool value, const char* message)
{
    if (!value)
        throw std::runtime_error(message);
}

template <class Action> void Rejects(Action action)
{
    try
    {
        action();
    }
    catch (const std::exception&)
    {
        return;
    }
    throw std::runtime_error("Invalid renderer operation accepted");
}

std::array<std::uint8_t, 3> Pixel(FrameView frame)
{
    const auto length = std::size_t(frame.stride_bytes) * frame.height;
    void* memory = mmap(nullptr, length, PROT_READ, MAP_SHARED, frame.dma_fd, 0);
    Require(memory != MAP_FAILED, "Cannot map rendered output");
    dma_buf_sync sync{};
    sync.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ;
    if (ioctl(frame.dma_fd, DMA_BUF_IOCTL_SYNC, &sync) != 0)
    {
        munmap(memory, length);
        throw std::runtime_error("Cannot synchronize output read");
    }
    const auto* p = static_cast<const std::uint8_t*>(memory) +
        std::size_t(frame.height / 2) * frame.stride_bytes + (frame.width / 2) * 4;
    const std::array<std::uint8_t, 3> result = {p[2], p[1], p[0]};
    sync.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ;
    const auto status = ioctl(frame.dma_fd, DMA_BUF_IOCTL_SYNC, &sync);
    munmap(memory, length);
    Require(status == 0, "Cannot end output read");
    return result;
}

void Lifecycle()
{
    RendererOptions config;
    config.render_device = "/dev/spacemit-mapping-missing-device";
    Renderer renderer(config);
    int calls = 0;
    Require(!renderer.IsOpen(), "Construction opened a device");
    Rejects([&] { renderer.Render([&](int, int) { ++calls; }); });
    Require(calls == 0, "Callback ran before open");
    Rejects([&] { renderer.GetCurrentFrame(); });
    Rejects([&] { renderer.ReplaceTrajectory({}); });
    Rejects([&] { renderer.Open(); });
    Require(!renderer.IsOpen(), "Failed initialization left an open renderer");
    renderer.Close();
    renderer.Close();
    config.width = 0;
    Rejects([&] { Renderer invalid(config); });
}

void Device(bool display, bool wait = true)
{
    RendererOptions options;
    options.headless = !display;
    options.wait_for_display = wait;
    options.width = display ? 1920 : 64;
    options.height = display ? 1080 : 48;
    options.maximum_blocks = 4;
    options.maximum_trajectory_points = 8;
    options.clear_color = {0, 0, 0, 1};
    Renderer renderer(options);
    renderer.Open();
    std::thread other([&renderer] { renderer.Close(); });
    other.join();
    Require(renderer.IsOpen(), "A foreign thread closed the owner's renderer");
    int calls = 0;
    for (int i = 0; i < 120; ++i)
    {
        FrameView frame;
        if (i % 3 == 0)
            frame = renderer.Render(
                [&](int w, int h)
                {
                    ++calls;
                    renderer.Close();
                    Require(renderer.IsOpen(), "Reentrant close destroyed an active frame");
                    Require(w > 0 && h > 0, "Invalid callback dimensions");
                    GLint target = 0;
                    glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &target);
                    Require(target != 0, "Callback output FBO not bound");
                    const GLfloat color[] = {i % 2 ? 0.0F : 1.0F, i % 2 ? 1.0F : 0.0F, 0, 1};
                    glClearBufferfv(GL_COLOR, 0, color);
                });
        else
            frame = renderer.Render();
        Require(frame.number == std::uint64_t(i) && frame.dma_fd >= 0 &&
                frame.stride_bytes >= frame.width * 4,
            "Output metadata differs");
        const std::array<std::uint8_t, 3> expected = i % 3 == 0
            ? (i % 2 ? std::array<std::uint8_t, 3>{0, 255, 0}
                    : std::array<std::uint8_t, 3>{255, 0, 0})
            : std::array<std::uint8_t, 3>{0, 0, 0};
        Require(Pixel(frame) == expected, "Missing or stale overlay pixels across output reuse");
    }
    Require(calls == 40 && renderer.GetStats().frames == 120,
        "Callback was retained or frame count differs");
    renderer.Close();
    Require(!renderer.IsOpen(), "Close retained rendering resources");
    std::cout << "PASS device output frames=120 callbacks=40 display=" << display
                << " wait=" << wait << '\n';
}
}  // namespace

int main(int argc, char** argv)
{
    try
    {
        if (argc == 1)
            Lifecycle();
        else if (std::string(argv[1]) == "--headless")
            Device(false);
        else if (std::string(argv[1]) == "--display")
            Device(true);
        else if (std::string(argv[1]) == "--display-async")
            Device(true, false);
        else
            throw std::invalid_argument("Unknown renderer check");
        std::cout << "PASS renderer lifecycle\n";
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
