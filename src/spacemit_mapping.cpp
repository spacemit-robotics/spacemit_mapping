// SPDX-License-Identifier: Apache-2.0
/**
 * @file spacemit_mapping.cpp
 * @brief Manage native mapping handles for the public C++ interface.
 */

#include "spacemit_mapping.h"
#include "mapping_backend.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <new>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace spacemit_mapping::sdk
{
namespace
{
void ThrowOnError(spacemit_mapping_status status)
{
    if (status == SPACEMIT_MAPPING_OK)
        return;
    const char* message = spacemit_mapping_last_error();
    switch (status)
    {
    case SPACEMIT_MAPPING_INVALID_ARGUMENT:
        throw std::invalid_argument(message);
    case SPACEMIT_MAPPING_INVALID_STATE:
        throw std::logic_error(message);
    case SPACEMIT_MAPPING_OUT_OF_MEMORY:
        throw std::bad_alloc();
    default:
        throw std::runtime_error(message);
    }
}

template <class Pointer> auto& RequireLiveObject(const Pointer& pointer)
{
    if (!pointer)
        throw std::logic_error("The object has been moved from.");
    return *pointer;
}

spacemit_mapping_vec3 ToBackendRecord(Vec3 value)
{
    return {value.x, value.y, value.z};
}

spacemit_mapping_pose ToBackendRecord(const Pose& value)
{
    spacemit_mapping_pose result{};
    std::copy(value.rotation.begin(), value.rotation.end(), result.rotation);
    std::copy(value.translation.begin(), value.translation.end(), result.translation);
    return result;
}

std::vector<spacemit_mapping_chunk_key> ToBackendRecord(const std::vector<ChunkKey>& values)
{
    std::vector<spacemit_mapping_chunk_key> output;
    output.reserve(values.size());
    for (const auto& value : values)
        output.push_back({value.low, value.high});
    return output;
}

std::vector<spacemit_mapping_vec3> ToBackendRecord(const std::vector<Vec3>& values)
{
    std::vector<spacemit_mapping_vec3> output;
    output.reserve(values.size());
    for (const auto& value : values)
        output.push_back(ToBackendRecord(value));
    return output;
}

spacemit_mapping_surface_options ToBackendRecord(const SurfaceOptions& value)
{
    spacemit_mapping_surface_options output;
    spacemit_mapping_surface_options_init(&output);
    output.minimum_confidence = value.minimum_confidence;
    output.surface_band_m = value.surface_band_m;
    output.minimum_height_m = value.minimum_height_m;
    output.maximum_height_m = value.maximum_height_m;
    output.interpolate_surface = value.interpolate_surface;
    return output;
}

spacemit_mapping_distance_request ToBackendRecord(const DistanceRequest& value)
{
    spacemit_mapping_distance_request output;
    spacemit_mapping_distance_request_init(&output);
    output.slice = value.slice;
    output.all_input = value.all_input;
    output.minimum_height_m = value.minimum_height_m;
    output.maximum_height_m = value.maximum_height_m;
    output.output_height_m = value.output_height_m;
    return output;
}

RenderFrame ToRenderFrame(const spacemit_mapping_render_frame& value)
{
    return {value.dma_fd, value.width, value.height, value.stride_bytes,
        static_cast<PixelFormat>(value.pixel_format), value.sequence};
}

void AppendSnapshotChanges(
    const spacemit_mapping_snapshot* snapshot, std::vector<spacemit_mapping_change>& output)
{
    if (!snapshot)
        return;
    std::uint64_t count = 0;
    ThrowOnError(spacemit_mapping_snapshot_count(snapshot, &count));
    if (count > output.max_size() - output.size())
        throw std::length_error("The update count exceeds this platform.");
    output.reserve(output.size() + static_cast<std::size_t>(count));
    for (std::uint64_t i = 0; i < count; ++i)
        output.push_back({snapshot, i});
}
}  // namespace

SPACEMIT_MAPPING_API std::uint32_t abi_version() noexcept
{
    return spacemit_mapping_abi_version();
}

SPACEMIT_MAPPING_API const char* version() noexcept
{
    return spacemit_mapping_version();
}

bool ChunkKey::operator==(const ChunkKey& other) const noexcept
{
    return low == other.low && high == other.high;
}

bool ChunkKey::operator!=(const ChunkKey& other) const noexcept
{
    return !(*this == other);
}

std::uint64_t GetCapabilities() noexcept
{
    return spacemit_mapping_capabilities();
}

struct Snapshot::Impl
{
    explicit Impl(const spacemit_mapping_snapshot* value) noexcept : handle(value) {}

    ~Impl() { spacemit_mapping_snapshot_release(handle); }

    static std::shared_ptr<const Impl> AdoptSnapshot(spacemit_mapping_snapshot* value)
    {
        std::unique_ptr<const spacemit_mapping_snapshot,
            decltype(&spacemit_mapping_snapshot_release)>
            guard(value, spacemit_mapping_snapshot_release);
        auto output = std::make_shared<Impl>(value);
        guard.release();
        return output;
    }

    const spacemit_mapping_snapshot* handle;
};

Snapshot::Snapshot() noexcept = default;
Snapshot::~Snapshot() = default;
Snapshot::Snapshot(const Snapshot&) noexcept = default;
Snapshot& Snapshot::operator=(const Snapshot&) noexcept = default;
Snapshot::Snapshot(Snapshot&&) noexcept = default;
Snapshot& Snapshot::operator=(Snapshot&&) noexcept = default;

Snapshot::Snapshot(std::shared_ptr<const Impl> impl) noexcept : impl_(std::move(impl)) {}

std::size_t Snapshot::Size() const
{
    if (!impl_)
        return 0;
    std::uint64_t count = 0;
    ThrowOnError(spacemit_mapping_snapshot_count(impl_->handle, &count));
    if (count > std::numeric_limits<std::size_t>::max())
        throw std::length_error("The snapshot count exceeds this platform.");
    return static_cast<std::size_t>(count);
}

bool Snapshot::IsEmpty() const
{
    return Size() == 0;
}

ChunkInfo Snapshot::GetInfo(std::size_t index) const
{
    if (index >= Size())
        throw std::out_of_range("The snapshot item index is outside its range.");
    spacemit_mapping_chunk_info output{};
    ThrowOnError(spacemit_mapping_snapshot_item(impl_->handle, index, &output));
    return {{output.key.low, output.key.high}, output.removed != 0};
}

std::vector<ChunkInfo> Snapshot::GetChanges() const
{
    std::vector<ChunkInfo> output;
    const auto count = Size();
    output.reserve(count);
    for (std::size_t i = 0; i < count; ++i)
        output.push_back(GetInfo(i));
    return output;
}

Snapshot Snapshot::Select(std::size_t index) const
{
    if (index >= Size())
        throw std::out_of_range("The snapshot item index is outside its range.");
    spacemit_mapping_change change{impl_->handle, index};
    spacemit_mapping_snapshot* output = nullptr;
    ThrowOnError(spacemit_mapping_snapshot_select(&change, 1, &output));
    return Snapshot(Impl::AdoptSnapshot(output));
}

Snapshot Snapshot::Merge(const std::vector<Snapshot>& parts)
{
    std::vector<spacemit_mapping_change> changes;
    for (const auto& part : parts)
        if (part.impl_)
            AppendSnapshotChanges(part.impl_->handle, changes);
    if (changes.empty())
        return {};
    spacemit_mapping_snapshot* output = nullptr;
    ThrowOnError(spacemit_mapping_snapshot_select(changes.data(), changes.size(), &output));
    return Snapshot(Impl::AdoptSnapshot(output));
}

struct Map::Impl
{
    spacemit_mapping_map* handle = nullptr;

    ~Impl() { spacemit_mapping_map_destroy(handle); }
};

Map::Map(const MapOptions& options) : impl_(std::make_unique<Impl>())
{
    spacemit_mapping_map_options input;
    spacemit_mapping_map_options_init(&input);
    input.resolution_m = options.resolution_m;
    input.surface_truncation_m = options.surface_truncation_m;
    input.maximum_observation_distance_m = options.maximum_observation_distance_m;
    input.invalid_observation_decay = options.invalid_observation_decay;
    input.pending_change_limit = options.pending_change_limit;
    ThrowOnError(spacemit_mapping_map_create(&input, &impl_->handle));
}

Map::~Map() = default;
Map::Map(Map&&) noexcept = default;
Map& Map::operator=(Map&&) noexcept = default;

void Map::Clear()
{
    ThrowOnError(spacemit_mapping_map_clear(RequireLiveObject(impl_).handle));
}

IntegrationStats Map::Integrate(const RgbdFrame& frame)
{
    spacemit_mapping_rgbd_frame input;
    spacemit_mapping_rgbd_frame_init(&input);
    input.timestamp_ns = frame.timestamp_ns;
    input.camera = {frame.camera.width, frame.camera.height, frame.camera.fx, frame.camera.fy,
        frame.camera.cx, frame.camera.cy};
    input.map_from_camera = ToBackendRecord(frame.map_from_camera);
    input.depth_m = frame.depth_m;
    input.depth_bytes = frame.depth_bytes;
    input.depth_stride_bytes = frame.depth_stride_bytes;
    input.rgb8 = frame.rgb8;
    input.rgb_bytes = frame.rgb_bytes;
    input.rgb_stride_bytes = frame.rgb_stride_bytes;
    input.exclude_mask = frame.exclude_mask;
    input.mask_bytes = frame.mask_bytes;
    input.mask_stride_bytes = frame.mask_stride_bytes;
    spacemit_mapping_integration_stats output{};
    ThrowOnError(
        spacemit_mapping_map_integrate_rgbd(RequireLiveObject(impl_).handle, &input, &output));
    return {output.allocated_chunks, output.candidate_samples, output.changed_chunks};
}

std::size_t Map::GetChunkCount() const
{
    std::uint64_t output = 0;
    ThrowOnError(spacemit_mapping_map_chunk_count(RequireLiveObject(impl_).handle, &output));
    return static_cast<std::size_t>(output);
}

Snapshot Map::CaptureChanges() const
{
    spacemit_mapping_snapshot* output = nullptr;
    ThrowOnError(spacemit_mapping_map_capture_changes(RequireLiveObject(impl_).handle, &output));
    return Snapshot(Snapshot::Impl::AdoptSnapshot(output));
}

Snapshot Map::CaptureAll() const
{
    spacemit_mapping_snapshot* output = nullptr;
    ThrowOnError(spacemit_mapping_map_capture_all(RequireLiveObject(impl_).handle, &output));
    return Snapshot(Snapshot::Impl::AdoptSnapshot(output));
}

Snapshot Map::CaptureKeys(const std::vector<ChunkKey>& keys) const
{
    const auto input = ToBackendRecord(keys);
    spacemit_mapping_snapshot* output = nullptr;
    ThrowOnError(spacemit_mapping_map_capture_keys(
        RequireLiveObject(impl_).handle, input.data(), input.size(), &output));
    return Snapshot(Snapshot::Impl::AdoptSnapshot(output));
}

void Map::Apply(const std::vector<Snapshot>& updates)
{
    std::vector<spacemit_mapping_change> changes;
    for (const auto& update : updates)
        if (update.impl_)
            AppendSnapshotChanges(update.impl_->handle, changes);
    ThrowOnError(spacemit_mapping_map_apply(
        RequireLiveObject(impl_).handle, changes.data(), changes.size()));
}

Snapshot Map::ClearOutside(Vec3 center, float radius_m)
{
    spacemit_mapping_snapshot* output = nullptr;
    ThrowOnError(spacemit_mapping_map_clear_outside(
        RequireLiveObject(impl_).handle, ToBackendRecord(center), radius_m, &output));
    return Snapshot(Snapshot::Impl::AdoptSnapshot(output));
}

std::vector<Vec3> Map::GetMeshVertices(float minimum_weight) const
{
    std::vector<Vec3> points;
    const auto append = [](void* context, float x, float y, float z)
    {
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
            throw std::runtime_error("Non-finite mesh vertex");
        static_cast<std::vector<Vec3>*>(context)->push_back({x, y, z});
    };
    ThrowOnError(spacemit_mapping_map_mesh_vertices(
        RequireLiveObject(impl_).handle, minimum_weight, &points, append));

    // Adjacent blocks can contain the same vertex. Preserve all distinct sub-voxel positions.
    const auto xyz = [](const Vec3& v) { return std::tie(v.x, v.y, v.z); };
    std::sort(points.begin(), points.end(),
        [&](const Vec3& a, const Vec3& b) { return xyz(a) < xyz(b); });
    const auto same = [&](const Vec3& a, const Vec3& b) { return xyz(a) == xyz(b); };
    points.erase(std::unique(points.begin(), points.end(), same), points.end());
    return points;
}

std::vector<SurfacePoint> Map::GetSurfacePoints(
    const SurfaceOptions& options, std::size_t max_points, std::size_t* total_available) const
{
    if (total_available)
        *total_available = 0;
    const auto input = ToBackendRecord(options);
    std::uint64_t written = 0, total = 0;
    auto* handle = RequireLiveObject(impl_).handle;
    ThrowOnError(spacemit_mapping_map_surface_points(handle, &input, nullptr, 0, &written, &total));
    std::vector<spacemit_mapping_surface_point> storage;
    if (total > storage.max_size())
        throw std::length_error("The surface point count exceeds this platform.");
    const auto capacity = max_points ? std::min(static_cast<std::size_t>(total), max_points)
                                    : static_cast<std::size_t>(total);
    storage.resize(capacity);
    ThrowOnError(spacemit_mapping_map_surface_points(
        handle, &input, storage.data(), storage.size(), &written, &total));
    std::vector<SurfacePoint> output;
    output.reserve(static_cast<std::size_t>(written));
    for (std::size_t i = 0; i < written; ++i)
        output.push_back({storage[i].x, storage[i].y, storage[i].z, storage[i].rgba});
    if (total_available)
        *total_available = static_cast<std::size_t>(total);
    return output;
}

struct DistanceField::Impl
{
    spacemit_mapping_distance* handle = nullptr;

    ~Impl() { spacemit_mapping_distance_destroy(handle); }
};

DistanceField::DistanceField(float resolution_m, const DistanceOptions& options)
    : impl_(std::make_unique<Impl>())
{
    spacemit_mapping_distance_options input;
    spacemit_mapping_distance_options_init(&input);
    input.maximum_distance_m = options.maximum_distance_m;
    input.minimum_surface_confidence = options.minimum_surface_confidence;
    ThrowOnError(spacemit_mapping_distance_create(resolution_m, &input, &impl_->handle));
}

DistanceField::~DistanceField() = default;
DistanceField::DistanceField(DistanceField&&) noexcept = default;
DistanceField& DistanceField::operator=(DistanceField&&) noexcept = default;

DistanceStats DistanceField::Update(
    const Map& map, const std::vector<ChunkKey>& keys, const DistanceRequest& request)
{
    const auto input = ToBackendRecord(keys);
    const auto settings = ToBackendRecord(request);
    spacemit_mapping_distance_stats output{};
    ThrowOnError(spacemit_mapping_distance_update(RequireLiveObject(impl_).handle,
        RequireLiveObject(map.impl_).handle, input.data(), input.size(), &settings, &output));
    return {output.input_chunks, output.changed_chunks, output.propagated_chunks,
        output.resident_chunks};
}

void DistanceField::Retire(
    const Map& map, const std::vector<ChunkKey>& removed, const DistanceRequest& request)
{
    const auto input = ToBackendRecord(removed);
    const auto settings = ToBackendRecord(request);
    ThrowOnError(spacemit_mapping_distance_retire(RequireLiveObject(impl_).handle,
        RequireLiveObject(map.impl_).handle, input.data(), input.size(), &settings));
}

Snapshot DistanceField::GetGeometry(bool slice) const
{
    spacemit_mapping_snapshot* output = nullptr;
    ThrowOnError(spacemit_mapping_distance_capture_geometry(
        RequireLiveObject(impl_).handle, slice, &output));
    return Snapshot(Snapshot::Impl::AdoptSnapshot(output));
}

std::size_t DistanceField::GetChunkCount(bool slice) const
{
    std::uint64_t output = 0;
    ThrowOnError(
        spacemit_mapping_distance_chunk_count(RequireLiveObject(impl_).handle, slice, &output));
    return static_cast<std::size_t>(output);
}

std::vector<DistanceSample> DistanceField::Query(
    const std::vector<Vec3>& positions, bool slice) const
{
    const auto input = ToBackendRecord(positions);
    std::vector<float> distances(input.size(), std::numeric_limits<float>::quiet_NaN());
    std::vector<std::uint8_t> known(input.size());
    ThrowOnError(spacemit_mapping_distance_query(RequireLiveObject(impl_).handle, input.data(),
        input.size(), slice, distances.data(), known.data()));
    std::vector<DistanceSample> output;
    output.reserve(input.size());
    for (std::size_t i = 0; i < input.size(); ++i)
        output.push_back({known[i] != 0, distances[i]});
    return output;
}

struct Renderer::Impl
{
    spacemit_mapping_renderer* handle = nullptr;

    ~Impl() { spacemit_mapping_renderer_destroy(handle); }
};

Renderer::Renderer(const RendererOptions& options) : impl_(std::make_unique<Impl>())
{
    spacemit_mapping_renderer_options input;
    spacemit_mapping_renderer_options_init(&input);
    input.render_device = options.render_device.c_str();
    input.display_device = options.display_device.c_str();
    input.width = options.width;
    input.height = options.height;
    input.headless = options.headless;
    input.split_view = options.split_view;
    input.maximum_chunks = options.maximum_chunks;
    input.maximum_vertices_per_chunk = options.maximum_vertices_per_chunk;
    input.maximum_indices_per_chunk = options.maximum_indices_per_chunk;
    input.maximum_trajectory_points = options.maximum_trajectory_points;
    input.point_size_pixels = options.point_size_pixels;
    input.trajectory_step_m = options.trajectory_step_m;
    input.camera_axis_m = options.camera_axis_m;
    std::copy(options.clear_rgba.begin(), options.clear_rgba.end(), input.clear_rgba);
    input.frustum_culling = options.frustum_culling;
    input.colored_cells = options.colored_cells;
    input.wait_for_display = options.wait_for_display;
    input.secondary_camera_indicator = options.secondary_camera_indicator;
    input.secondary_fov_degrees = options.secondary_fov_degrees;
    input.secondary_fov_range_m = options.secondary_fov_range_m;
    input.secondary_marker_m = options.secondary_marker_m;
    input.secondary_marker_pixels = options.secondary_marker_pixels;
    input.secondary_overlay_height_m = options.secondary_overlay_height_m;
    input.overlay_x = options.overlay_x;
    input.overlay_y = options.overlay_y;
    input.overlay_maximum_width = options.overlay_maximum_width;
    ThrowOnError(spacemit_mapping_renderer_create(&input, &impl_->handle));
}

Renderer::~Renderer() = default;
Renderer::Renderer(Renderer&&) noexcept = default;
Renderer& Renderer::operator=(Renderer&&) noexcept = default;

void Renderer::Open()
{
    ThrowOnError(spacemit_mapping_renderer_open(RequireLiveObject(impl_).handle));
}

void Renderer::Close()
{
    ThrowOnError(spacemit_mapping_renderer_close(RequireLiveObject(impl_).handle));
}

void Renderer::SetProjection(const std::array<float, 16>& matrix, std::uint32_t layer)
{
    ThrowOnError(spacemit_mapping_renderer_projection(
        RequireLiveObject(impl_).handle, matrix.data(), layer));
}

void Renderer::SetCamera(const Pose& pose)
{
    const auto input = ToBackendRecord(pose);
    ThrowOnError(spacemit_mapping_renderer_camera(RequireLiveObject(impl_).handle, &input));
}

void Renderer::SetTrajectory(const std::vector<Vec3>& points)
{
    const auto input = ToBackendRecord(points);
    ThrowOnError(spacemit_mapping_renderer_trajectory(
        RequireLiveObject(impl_).handle, input.data(), input.size()));
}

void Renderer::SetOverlay(const Nv12Overlay& frame)
{
    const spacemit_mapping_nv12_overlay input{
        frame.dma_fd, frame.width, frame.height, frame.stride_bytes};
    ThrowOnError(spacemit_mapping_renderer_overlay(RequireLiveObject(impl_).handle, &input));
}

void Renderer::SetSurface(const std::vector<Snapshot>& updates, const SurfaceOptions& options)
{
    std::vector<spacemit_mapping_change> changes;
    for (const auto& update : updates)
        if (update.impl_)
            AppendSnapshotChanges(update.impl_->handle, changes);
    const auto input = ToBackendRecord(options);
    ThrowOnError(spacemit_mapping_renderer_surface(
        RequireLiveObject(impl_).handle, changes.data(), changes.size(), &input));
}

void Renderer::SetGeometry(const std::vector<Snapshot>& updates, std::uint32_t layer)
{
    std::vector<spacemit_mapping_change> changes;
    for (const auto& update : updates)
        if (update.impl_)
            AppendSnapshotChanges(update.impl_->handle, changes);
    ThrowOnError(spacemit_mapping_renderer_geometry(
        RequireLiveObject(impl_).handle, changes.data(), changes.size(), layer));
}

RenderFrame Renderer::Render(const std::function<void(int, int)>& draw_overlay)
{
    struct Callback
    {
        const std::function<void(int, int)>& draw;
        std::exception_ptr error;

        static void Invoke(void* opaque, std::uint32_t width, std::uint32_t height) noexcept
        {
            auto& self = *static_cast<Callback*>(opaque);
            try
            {
                self.draw(static_cast<int>(width), static_cast<int>(height));
            }
            catch (...)
            {
                self.error = std::current_exception();
            }
        }
    } callback{draw_overlay, {}};

    spacemit_mapping_render_frame output{};
    const auto status = spacemit_mapping_renderer_render(RequireLiveObject(impl_).handle,
        draw_overlay ? Callback::Invoke : nullptr, &callback, &output);
    if (callback.error)
        std::rethrow_exception(callback.error);
    ThrowOnError(status);
    return ToRenderFrame(output);
}

RenderFrame Renderer::GetFrame() const
{
    spacemit_mapping_render_frame output{};
    ThrowOnError(spacemit_mapping_renderer_frame(RequireLiveObject(impl_).handle, &output));
    return ToRenderFrame(output);
}

RenderStats Renderer::GetStatistics() const
{
    spacemit_mapping_render_stats input{};
    ThrowOnError(spacemit_mapping_renderer_statistics(RequireLiveObject(impl_).handle, &input));
    RenderStats output;
#define COPY(field) output.field = input.field
    COPY(frames);
    COPY(updates);
    COPY(removals);
    COPY(evictions);
    COPY(uploaded_bytes);
    COPY(compute_dispatches);
    COPY(resident_chunks);
    COPY(visible_chunks);
    COPY(resident_vertices);
    COPY(gpu_capacity_bytes);
    COPY(indexed_multi_draw);
    COPY(prepare_ms);
    COPY(draw_ms);
    COPY(fence_ms);
    COPY(page_flip_ms);
    COPY(apply_changes_ms);
    COPY(prepare_geometry_ms);
    COPY(submit_geometry_ms);
    COPY(input_chunks);
    COPY(output_chunks);
#undef COPY
    return output;
}

// Keep the original mangled symbols so installed clients can load this library.
std::uint64_t capabilities() noexcept
{
    return GetCapabilities();
}

std::size_t Snapshot::size() const
{
    return Size();
}

bool Snapshot::empty() const
{
    return IsEmpty();
}

ChunkInfo Snapshot::info(std::size_t index) const
{
    return GetInfo(index);
}

std::vector<ChunkInfo> Snapshot::changes() const
{
    return GetChanges();
}

Snapshot Snapshot::select(std::size_t index) const
{
    return Select(index);
}

Snapshot Snapshot::merge(const std::vector<Snapshot>& parts)
{
    return Merge(parts);
}

void Map::clear()
{
    Clear();
}

IntegrationStats Map::integrate(const RgbdFrame& frame)
{
    return Integrate(frame);
}

std::size_t Map::chunk_count() const
{
    return GetChunkCount();
}

Snapshot Map::capture_changes() const
{
    return CaptureChanges();
}

Snapshot Map::capture_all() const
{
    return CaptureAll();
}

Snapshot Map::capture_keys(const std::vector<ChunkKey>& keys) const
{
    return CaptureKeys(keys);
}

void Map::apply(const std::vector<Snapshot>& updates)
{
    Apply(updates);
}

Snapshot Map::clear_outside(Vec3 center, float radius_m)
{
    return ClearOutside(center, radius_m);
}

std::vector<SurfacePoint> Map::surface_points(
    const SurfaceOptions& options, std::size_t max_points, std::size_t* total_available) const
{
    return GetSurfacePoints(options, max_points, total_available);
}

DistanceStats DistanceField::update(
    const Map& map, const std::vector<ChunkKey>& keys, const DistanceRequest& request)
{
    return Update(map, keys, request);
}

void DistanceField::retire(
    const Map& map, const std::vector<ChunkKey>& removed, const DistanceRequest& request)
{
    Retire(map, removed, request);
}

Snapshot DistanceField::geometry(bool slice) const
{
    return GetGeometry(slice);
}

std::size_t DistanceField::chunk_count(bool slice) const
{
    return GetChunkCount(slice);
}

std::vector<DistanceSample> DistanceField::query(
    const std::vector<Vec3>& positions, bool slice) const
{
    return Query(positions, slice);
}

void Renderer::open()
{
    Open();
}

void Renderer::close()
{
    Close();
}

void Renderer::projection(const std::array<float, 16>& matrix, std::uint32_t layer)
{
    SetProjection(matrix, layer);
}

void Renderer::camera(const Pose& pose)
{
    SetCamera(pose);
}

void Renderer::trajectory(const std::vector<Vec3>& points)
{
    SetTrajectory(points);
}

void Renderer::overlay(const Nv12Overlay& frame)
{
    SetOverlay(frame);
}

void Renderer::surface(const std::vector<Snapshot>& updates, const SurfaceOptions& options)
{
    SetSurface(updates, options);
}

void Renderer::geometry(const std::vector<Snapshot>& updates, std::uint32_t layer)
{
    SetGeometry(updates, layer);
}

RenderFrame Renderer::render(const std::function<void(int, int)>& draw_overlay)
{
    return Render(draw_overlay);
}

RenderFrame Renderer::frame() const
{
    return GetFrame();
}

RenderStats Renderer::statistics() const
{
    return GetStatistics();
}
}  // namespace spacemit_mapping::sdk
