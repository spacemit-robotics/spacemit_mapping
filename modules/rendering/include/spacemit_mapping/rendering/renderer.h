// SPDX-License-Identifier: Apache-2.0
/**
 * @file renderer.h
 * @brief Upload changed geometry and draw the map and camera overlays.
 */

#ifndef RENDERER_H
#define RENDERER_H

#include "spacemit_mapping/core/image_view.h"
#include "spacemit_mapping/geometry/camera.h"
#include "spacemit_mapping/rendering/scene.h"

#include <functional>
#include <memory>
#include <string>

namespace spacemit_mapping::rendering
{

struct RendererOptions
{
    std::string render_device = "/dev/dri/renderD128";
    std::string display_device = "/dev/dri/card1";
    bool headless = true;
    int width = 1920, height = 1080;
    std::size_t maximum_blocks = 4096, maximum_vertices_per_block = 7680,
                maximum_indices_per_block = 7680;
    std::size_t maximum_trajectory_points = 8192;
    float point_size_pixels = 2, trajectory_step_m = 0.01F, camera_axis_m = 0.25F;
    std::array<float, 4> clear_color{0.015F, 0.020F, 0.030F, 1};
    bool frustum_culling = true, colored_cubes = false;
    bool wait_for_display = true;
    bool secondary_camera_indicator = true;
    float secondary_fov_degrees = 70, secondary_fov_range_m = 1.5F, secondary_marker_m = 0.12F;
    float secondary_marker_pixels = 18;
    float secondary_overlay_z_m = 0;
    int overlay_x = 16, overlay_y = 16, overlay_maximum_width = 0;
};

struct FrameView
{
    int dma_fd = -1, width = 0, height = 0, stride_bytes = 0;
    std::uint64_t number = 0;
};

struct Nv12View
{
    ImageView<std::uint8_t> y, uv;  // UV width is measured in bytes, same as Y width.
};

struct Nv12Buffer
{
    int dma_fd = -1, width = 0, height = 0, stride_bytes = 0;
};

struct RawDepthView
{
    ImageView<float> depth;
    ImageView<Rgb8> rgb;
    PinholeCamera camera;
    float minimum_depth_m = 0.05F, maximum_depth_m = 10;
};

struct RenderStats
{
    std::uint64_t frames = 0, updates = 0, removals = 0, evictions = 0, uploaded_bytes = 0,
                    compute_dispatches = 0;
    std::size_t resident_blocks = 0, visible_blocks = 0, resident_vertices = 0,
                gpu_capacity_bytes = 0;
    bool indexed_multi_draw = false;
    double prepare_ms = 0, draw_ms = 0, fence_ms = 0, page_flip_ms = 0;
};

// After Open(), use and destroy the renderer on the opening thread until closed.
// Close() from another thread or a draw callback leaves IsOpen() true.
class Renderer
{
public:
    explicit Renderer(RendererOptions options = {});
    ~Renderer();
    Renderer(const Renderer&) = delete;
    Renderer& operator=(const Renderer&) = delete;
    // Create the rendering context on the calling thread.
    void Open();
    // Release the context on its owning thread after rendering callbacks have returned.
    void Close() noexcept;
    bool IsOpen() const noexcept;
    void SetView(ViewMode mode);
    void SetProjection(const Matrix4& projection, SceneLayer layer = SceneLayer::kPrimary);
    void SetPointSize(float pixels);
    // Apply changed or removed geometry blocks to the chosen scene layer.
    void Update(
        const std::vector<GeometryBlock>& geometry, SceneLayer layer = SceneLayer::kPrimary);
    // Remove all geometry from the selected layer.
    void Clear(SceneLayer layer = SceneLayer::kPrimary);
    void SetCamera(const RigidTransform& pose);
    void ReplaceTrajectory(const std::vector<Vector3f>& positions);
    void SetRawDepth(const RawDepthView& frame);
    void SetOverlay(Nv12View frame);
    void SetOverlay(Nv12Buffer buffer);
    void ClearImages();
    // Draw one frame and run the optional overlay callback on the current GL context. The
    // returned frame borrows the output buffer.
    FrameView Render(const std::function<void(int, int)>& draw_overlay = {});
    // Borrow the last rendered frame until it is replaced or the renderer closes.
    FrameView GetCurrentFrame() const;
    const RenderStats& GetStats() const noexcept;

private:
    struct State;
    std::unique_ptr<State> state_;
};

}  // namespace spacemit_mapping::rendering

#endif  // RENDERER_H
