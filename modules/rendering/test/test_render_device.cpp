// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_render_device.cpp
 * @brief Verify rendering and overlay operations on a graphics device.
 */

#include "spacemit_mapping/rendering/renderer.h"

#include <GLES3/gl31.h>
#include <fcntl.h>
#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace
{
using spacemit_mapping::EsdfLayer;
using spacemit_mapping::Index3D;
using spacemit_mapping::PinholeCamera;
using spacemit_mapping::Rgb8;
using spacemit_mapping::RigidTransform;
using spacemit_mapping::TsdfLayer;
using spacemit_mapping::Vector3f;
using spacemit_mapping::rendering::DistanceCells;
using spacemit_mapping::rendering::FrameView;
using spacemit_mapping::rendering::Generator;
using spacemit_mapping::rendering::GeometryBlock;
using spacemit_mapping::rendering::GridOptions;
using spacemit_mapping::rendering::kIdentityMatrix;
using spacemit_mapping::rendering::Matrix4;
using spacemit_mapping::rendering::Nv12Buffer;
using spacemit_mapping::rendering::Nv12View;
using spacemit_mapping::rendering::OccupiedCells;
using spacemit_mapping::rendering::PackColor;
using spacemit_mapping::rendering::Primitive;
using spacemit_mapping::rendering::Renderer;
using spacemit_mapping::rendering::RendererOptions;
using spacemit_mapping::rendering::SceneLayer;
using spacemit_mapping::rendering::SurfaceMesh;
using spacemit_mapping::rendering::SurfacePoints;
using spacemit_mapping::rendering::TsdfGrid;
using spacemit_mapping::rendering::ViewMode;
using Pixels = std::vector<Rgb8>;

void Require(bool condition, const char* message)
{
    if (!condition)
        throw std::runtime_error(message);
}

template <class Action> void Rejects(Action action)
{
    try
    {
        action();
    }
    catch (const std::invalid_argument&)
    {
        return;
    }
    throw std::runtime_error("Invalid GPU draw input was accepted");
}

Pixels Read(FrameView frame)
{
    const auto length = std::size_t(frame.stride_bytes) * frame.height;
    void* data = mmap(nullptr, length, PROT_READ, MAP_SHARED, frame.dma_fd, 0);
    Require(data != MAP_FAILED, "Cannot map output pixels");
    dma_buf_sync sync{};
    sync.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ;
    if (ioctl(frame.dma_fd, DMA_BUF_IOCTL_SYNC, &sync) != 0)
    {
        munmap(data, length);
        throw std::runtime_error("Cannot start output pixel read");
    }
    Pixels result(std::size_t(frame.width) * frame.height);
    for (int y = 0; y < frame.height; ++y)
        for (int x = 0; x < frame.width; ++x)
        {
            const auto* p = static_cast<const std::uint8_t*>(data) +
                std::size_t(y) * frame.stride_bytes + x * 4;
            result[std::size_t(y) * frame.width + x] = {p[2], p[1], p[0]};
        }
    sync.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ;
    const auto status = ioctl(frame.dma_fd, DMA_BUF_IOCTL_SYNC, &sync);
    munmap(data, length);
    Require(status == 0, "Cannot end output pixel read");
    return result;
}

std::size_t Visible(const Pixels& pixels)
{
    return std::count_if(pixels.begin(), pixels.end(),
        [](auto p) { return p.red != 0 || p.green != 0 || p.blue != 0; });
}

std::size_t Colored(const Pixels& pixels, Rgb8 color, int tolerance = 2)
{
    return std::count_if(pixels.begin(), pixels.end(),
        [&](auto p)
        {
            return std::abs(int(p.red) - color.red) <= tolerance &&
                std::abs(int(p.green) - color.green) <= tolerance &&
                std::abs(int(p.blue) - color.blue) <= tolerance;
        });
}

void Compare(const Pixels& a, const Pixels& b)
{
    Require(a.size() == b.size(), "Output image sizes differ");
    int maximum = 0;
    for (std::size_t i = 0; i < a.size(); ++i)
        maximum = std::max({maximum, std::abs(int(a[i].red) - b[i].red),
            std::abs(int(a[i].green) - b[i].green), std::abs(int(a[i].blue) - b[i].blue)});
    std::cout << "mesh pixel maximum channel difference=" << maximum << '\n';
    Require(maximum <= 2, "CPU/GPU mesh coverage or colors differ");
}

GeometryBlock Point(Index3D key, Rgb8 color, Vector3f position = {0, 0, 0})
{
    GeometryBlock result;
    result.index = key;
    result.voxel_size_m = 0.125F;
    result.vertices.push_back({position, PackColor(color)});
    return result;
}

void CheckSurfaceHeights(Renderer& renderer)
{
    TsdfLayer layer(0.125F);
    auto& block = layer.Allocate({0, 0, 0});
    // Three isolated vertical crossings in one block exercise both limits on the GPU.
    for (int x : {0, 2, 4})
    {
        const int lower = x * 64 + x;
        block.weight[lower] = block.weight[lower + 1] = 2;
        block.distance_m[lower] = -0.0625F;
        block.distance_m[lower + 1] = 0.0625F;
        block.red[lower] = block.red[lower + 1] = 255;
    }
    renderer.SetView(ViewMode::kSurfacePoints);
    for (auto generator : {Generator::kSurfaceBand, Generator::kSurfacePoints})
    {
        GridOptions options;
        const float height = generator == Generator::kSurfaceBand ? 0.3125F : 0.375F;
        options.minimum_z_m = options.maximum_z_m = height;
        renderer.Update(TsdfGrid(layer, {{0, 0, 0}}, generator, options));
        Require(Visible(Read(renderer.Render())) > 0 && renderer.GetStats().resident_vertices == 1,
            "Surface height limits did not retain only the selected point");
        options.minimum_z_m = options.maximum_z_m = 0.5F;
        renderer.Update(TsdfGrid(layer, {{0, 0, 0}}, generator, options));
        Require(Visible(Read(renderer.Render())) == 0 && renderer.GetStats().resident_blocks == 0,
            "Excluded surface points remained in the cache");
    }
    std::cout << "PASS surface band and interpolated height limits\n";
}

void Geometry(Renderer& renderer)
{
    TsdfLayer layer(0.125F);
    for (int x = 0; x < 2; ++x)
    {
        auto& b = layer.Allocate({x, 0, 0});
        for (int i = 0; i < 512; ++i)
        {
            b.weight[i] = 2;
            b.distance_m[i] = (float(i % 8) - 3.5F) * 0.125F;
            b.color_weight[i] = 1;
            b.red[i] = x ? 197 : 23;
            b.green[i] = x ? 51 : 97;
            b.blue[i] = x ? 83 : 211;
        }
    }
    Matrix4 projection = kIdentityMatrix;
    projection[0] = 0.5F;
    renderer.SetProjection(projection);
    renderer.SetView(ViewMode::kSurfaceMesh);
    renderer.Update(SurfaceMesh(layer, {{0, 0, 0}, {1, 0, 0}}));
    const auto cpu = Read(renderer.Render());
    Require(
        renderer.GetStats().resident_blocks == 2 && renderer.GetStats().resident_vertices == 630,
        "CPU cross-block mesh count differs");
    Require(Colored(cpu, {23, 97, 211}) > 20 && Colored(cpu, {197, 51, 83}) > 20,
        "Two mesh blocks did not produce distinct visible colors");
    auto invalid = Point({0, 0, 0}, {255, 255, 255});
    invalid.indices = {0, 0, 0};
    Rejects([&] { renderer.Update({invalid}); });
    auto generated = TsdfGrid(layer, {{0, 0, 0}}, Generator::kMesh);
    invalid = generated.front();
    invalid.primitive = Primitive::kPoints;
    Rejects([&] { renderer.Update({invalid}); });
    Compare(cpu, Read(renderer.Render()));
    for (auto generator : {Generator::kMesh, Generator::kIndexedMesh})
    {
        renderer.Clear();
        const auto previous = renderer.GetStats().compute_dispatches;
        renderer.Update(TsdfGrid(layer, {{0, 0, 0}, {1, 0, 0}}, generator));
        Compare(cpu, Read(renderer.Render()));
        Require(renderer.GetStats().resident_vertices == 630 &&
                renderer.GetStats().compute_dispatches > previous,
            "Compute geometry did not produce the expected mesh");
        if (generator == Generator::kIndexedMesh)
        {
            for (int i = 2; i < 8; ++i)
                renderer.Update({Point({i, 0, 0}, {255, 255, 255}, {4, 4, 0})});
            Compare(cpu, Read(renderer.Render()));
            Require(renderer.GetStats().resident_blocks == 8 &&
                    renderer.GetStats().resident_vertices == 636,
                "GPU arena growth lost resident commands or indexed geometry");
        }
    }
    renderer.Clear();
    renderer.SetView(ViewMode::kSurfacePoints);
    renderer.Update(TsdfGrid(layer, {{0, 0, 0}, {1, 0, 0}}, Generator::kSurfacePoints));
    const auto cloud = Read(renderer.Render());
    Require(renderer.GetStats().resident_vertices == 128 && Visible(cloud) > 50,
        "Compute surface crossings are absent");
    Require(Colored(cloud, {23, 97, 211}) > 5 && Colored(cloud, {197, 51, 83}) > 5,
        "Compute point block offsets or colors differ");
    renderer.Clear();
    renderer.Update(SurfacePoints(layer, {{0, 0, 0}, {1, 0, 0}}));
    const auto band = Read(renderer.Render());
    renderer.Clear();
    renderer.Update(TsdfGrid(layer, {{0, 0, 0}, {1, 0, 0}}, Generator::kSurfaceBand));
    Compare(band, Read(renderer.Render()));
    Require(renderer.GetStats().resident_vertices == 256, "GPU surface band differs");
    renderer.Clear();
    renderer.Update(TsdfGrid(layer, {{0, 0, 0}, {1, 0, 0}}, Generator::kIndexedMesh));
    layer.Erase({1, 0, 0});
    renderer.Update(TsdfGrid(layer, {{1, 0, 0}}, Generator::kIndexedMesh));
    Read(renderer.Render());
    Require(
        renderer.GetStats().resident_blocks == 1 && renderer.GetStats().resident_vertices == 294,
        "Deleted neighbor left stale GPU geometry");
    renderer.Clear();
    renderer.Update(SurfaceMesh(layer, {{0, 0, 0}}));
    const auto remaining = Read(renderer.Render());
    renderer.Clear();
    renderer.Update(TsdfGrid(layer, {{0, 0, 0}}, Generator::kIndexedMesh));
    Compare(remaining, Read(renderer.Render()));
    renderer.Clear();
    const auto evictions = renderer.GetStats().evictions;
    for (int i = 0; i < 9; ++i)
        renderer.Update({Point({i, 0, 0}, {211, 31, 61})});
    Read(renderer.Render());
    Require(
        renderer.GetStats().resident_blocks == 8 && renderer.GetStats().evictions == evictions + 1,
        "Geometry capacity did not recycle its oldest slot");
    TsdfLayer empty(0.125F);
    std::vector<Index3D> empty_indices;
    for (int i = 10; i < 20; ++i)
    {
        empty.Allocate({i, 0, 0});
        empty_indices.push_back({i, 0, 0});
    }
    renderer.Update(TsdfGrid(empty, empty_indices, Generator::kSurfaceBand));
    Read(renderer.Render());
    Require(
        renderer.GetStats().resident_blocks == 8 && renderer.GetStats().evictions == evictions + 1,
        "Empty generated blocks evicted visible geometry");
    auto deleted = Point({8, 0, 0}, {});
    deleted.removed = true;
    renderer.Update({deleted});
    Read(renderer.Render());
    Require(renderer.GetStats().resident_blocks == 7, "Explicit tombstone was ignored");
    renderer.Clear();
    Require(Visible(Read(renderer.Render())) == 0, "Cleared geometry remained visible");
    renderer.SetProjection(kIdentityMatrix);
    for (bool slice : {false, true})
    {
        renderer.SetView(slice ? ViewMode::kOccupiedSlice : ViewMode::kOccupiedVolume);
        renderer.Update(OccupiedCells(layer, {{0, 0, 0}}, 1, 0, 1, slice));
        const auto occupied = Read(renderer.Render());
        Require(Visible(occupied) > 50, "Occupied cells did not render");
        Require(renderer.GetStats().resident_vertices == 64, "Occupied cell selection differs");
        renderer.Clear();
        renderer.Update(TsdfGrid(layer, {{0, 0, 0}},
            slice ? Generator::kOccupiedSlice : Generator::kOccupiedVolume,
            GridOptions{1, 0.125F, 0, 1}));
        Compare(occupied, Read(renderer.Render()));
        Require(renderer.GetStats().resident_vertices == 64, "GPU occupancy selection differs");
        renderer.Clear();
        EsdfLayer field(0.125F);
        auto& block = field.Allocate({0, 0, 0});
        block.observed[0] = 1;
        block.squared_distance_vox[0] = 4;
        renderer.SetView(slice ? ViewMode::kDistanceSlice : ViewMode::kDistanceVolume);
        renderer.Update(DistanceCells(field, {{0, 0, 0}}, 1, slice));
        Require(Visible(Read(renderer.Render())) > 0, "Distance field did not render");
        renderer.Clear();
    }
    renderer.SetView(ViewMode::kSurfaceAndDistance);
    renderer.Update({Point({0, 0, 0}, {255, 0, 0})});
    renderer.Update({Point({0, 0, 0}, {0, 255, 0})}, SceneLayer::kSecondary);
    const auto split = Read(renderer.Render());
    Require(Colored(split, {255, 0, 0}) > 0 && Colored(split, {0, 255, 0}) > 0,
        "Split scene layer is missing");
    RigidTransform marker;
    marker.rotation = {0, 0, 1, 0, 1, 0, -1, 0, 0};
    renderer.SetCamera(marker);
    renderer.ReplaceTrajectory({});
    const auto navigation = Read(renderer.Render());
    Require(Colored(navigation, {32, 192, 255}) > 10 && Colored(navigation, {255, 255, 255}) > 10,
        "Secondary camera marker or FOV overlay is absent");
    renderer.Clear();
    renderer.Clear(SceneLayer::kSecondary);
    renderer.SetView(ViewMode::kSurfacePoints);
    RigidTransform camera;
    camera.translation = {4, 4, 0};
    renderer.SetCamera(camera);
    renderer.ReplaceTrajectory({{0.015625F, -0.75F, 0}, {0.015625F, 0.75F, 0}});
    Require(Visible(Read(renderer.Render())) > 20, "External trajectory did not render");
    renderer.ReplaceTrajectory({});
    Require(Visible(Read(renderer.Render())) == 0, "Cleared trajectory remained visible");
    std::cout << "PASS compute, mesh pixels, deletion, capacity, seven views and trajectory\n";
}

struct DmaImage
{
    int fd = -1;
    std::size_t length = 64 * 16 * 3 / 2;
    void* data = MAP_FAILED;

    DmaImage()
    {
        const int heap = open("/dev/dma_heap/linux,cma", O_RDWR | O_CLOEXEC);
        Require(heap >= 0, "NV12 device fixture requires CMA heap");
        dma_heap_allocation_data request{};
        request.len = length;
        request.fd_flags = O_RDWR | O_CLOEXEC;
        const auto result = ioctl(heap, DMA_HEAP_IOCTL_ALLOC, &request);
        close(heap);
        Require(result == 0, "Cannot allocate NV12 DMA fixture");
        fd = int(request.fd);
        data = mmap(nullptr, length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        if (data == MAP_FAILED)
        {
            close(fd);
            throw std::runtime_error("Cannot map NV12 fixture");
        }
    }

    ~DmaImage()
    {
        if (data != MAP_FAILED)
            munmap(data, length);
        if (fd >= 0)
            close(fd);
    }

    void Fill(std::uint8_t luma)
    {
        dma_buf_sync sync{};
        sync.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE;
        Require(ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync) == 0, "Cannot start NV12 write");
        auto* p = static_cast<std::uint8_t*>(data);
        std::fill_n(p, 64 * 16, luma);
        std::fill_n(p + 64 * 16, 64 * 8, std::uint8_t(128));
        sync.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE;
        Require(ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync) == 0, "Cannot end NV12 write");
    }
};

void Images(Renderer& renderer)
{
    std::vector<float> depth(20 * 16, 0.5F);
    std::vector<Rgb8> rgb(20 * 16, {13, 113, 219});
    renderer.SetRawDepth({{depth.data(), depth.size(), 16, 16, 20},
        {rgb.data(), rgb.size(), 16, 16, 20}, PinholeCamera(16, 16, 20, 20, 7.5F, 7.5F)});
    std::fill(depth.begin(), depth.end(), 0);
    Require(Colored(Read(renderer.Render()), {13, 113, 219}) > 50,
        "Strided RGBD upload or borrowed input lifetime differs");
    renderer.ClearImages();
    std::vector<std::uint8_t> y(35 * 16, 235), uv(35 * 8, 128);
    renderer.SetOverlay(
        Nv12View{{y.data(), y.size(), 32, 16, 35}, {uv.data(), uv.size(), 32, 8, 35}});
    std::fill(y.begin(), y.end(), 16);
    Require(Colored(Read(renderer.Render()), {255, 255, 255}) > 200,
        "Strided NV12 upload or CPU input lifetime differs");
    renderer.ClearImages();
    Require(Visible(Read(renderer.Render())) == 0, "Cleared image remained visible");
    {
        DmaImage input;
        input.Fill(235);
        renderer.SetOverlay(Nv12Buffer{input.fd, 32, 16, 64});
        input.Fill(16);
    }
    Require(Colored(Read(renderer.Render()), {255, 255, 255}) > 200,
        "NV12 DMA input was retained instead of copied before return");
    renderer.Render(
        [](int width, int height)
        {
            GLint viewport[4]{};
            glGetIntegerv(GL_VIEWPORT, viewport);
            Require(viewport[0] == 0 && viewport[1] == 0 && viewport[2] == width &&
                    viewport[3] == height,
                "DMA overlay did not restore full callback viewport");
        });
    renderer.ClearImages();
    Require(Visible(Read(renderer.Render())) == 0, "Cleared DMA overlay remained visible");
    std::cout << "PASS RGBD, strided NV12 and copied DMA-BUF lifetime\n";
}
}  // namespace

int main()
{
    try
    {
        RendererOptions options;
        options.width = 64;
        options.height = 48;
        options.maximum_blocks = 8;
        options.maximum_trajectory_points = 8;
        options.frustum_culling = false;
        options.colored_cubes = true;
        options.clear_color = {0, 0, 0, 1};
        Renderer renderer(options);
        renderer.Open();
        std::cout << "GLES vendor=" << glGetString(GL_VENDOR)
                    << " renderer=" << glGetString(GL_RENDERER)
                    << " version=" << glGetString(GL_VERSION) << '\n';
        CheckSurfaceHeights(renderer);
        Geometry(renderer);
        Images(renderer);
        std::cout << "PASS device scene frames=" << renderer.GetStats().frames
                    << " dispatches=" << renderer.GetStats().compute_dispatches
                    << " indexed_multi_draw=" << renderer.GetStats().indexed_multi_draw << '\n';
        renderer.Close();
        renderer.Open();
        Require(Visible(Read(renderer.Render())) == 0, "Reopen retained a previous scene");
        renderer.Close();
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
