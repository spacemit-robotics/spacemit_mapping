// SPDX-License-Identifier: Apache-2.0
/**
 * @file mapping_backend.cpp
 * @brief Bridge the mapping SDK to fusion, distance and rendering modules.
 */

#include "mapping_backend.h"

#include "spacemit_mapping/fusion/frames.h"
#include "spacemit_mapping/distance_field/field.h"
#include "spacemit_mapping/surface/mesh.h"
#include "spacemit_mapping/surface/points.h"
#ifdef SPACEMIT_MAPPING_PRODUCT_RENDERING
#include "spacemit_mapping/rendering/renderer.h"
#endif

#include <algorithm>
#include <atomic>
#include <cmath>
#include <chrono>
#include <cstring>
#include <limits>
#include <memory>
#include <new>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace native = spacemit_mapping;

// One immutable allocation per live block. Removals need only the key, and
// selecting an item for an asynchronous consumer shares just that block.
struct NativeChange
{
    native::Index3D index;
    std::shared_ptr<const native::TsdfBlock> block;
};

struct spacemit_mapping_map
{
    explicit spacemit_mapping_map(const spacemit_mapping_map_options& options)
        : layer(options.resolution_m), fusion(MakeFusionParameters(options)),
            pending_change_limit(options.pending_change_limit)
    {
    }

    static native::TsdfFrameParams MakeFusionParameters(const spacemit_mapping_map_options& options)
    {
        native::TsdfFrameParams settings;
        settings.kernel.truncation_m = options.surface_truncation_m;
        settings.kernel.invalid_depth_weight_factor = options.invalid_observation_decay;
        settings.maximum_distance_m = options.maximum_observation_distance_m;
        return settings;
    }

    // Only offline export allocates a mesh. Live fusion owns a single TSDF layer.
    native::TsdfLayer layer;
    native::TsdfFusion fusion;
    const std::uint64_t pending_change_limit;
    std::vector<native::Index3D> changed;
    bool changes_overflowed = false;

    // A truncated delta would silently leave downstream replicas out of sync.
    void RecordChanges(std::vector<native::Index3D> keys)
    {
        changes_overflowed = keys.size() > pending_change_limit;
        if (changes_overflowed)
            changed.clear();
        else
            changed = std::move(keys);
    }
};

struct spacemit_mapping_distance
{
    spacemit_mapping_distance(float resolution, const native::DistanceFieldParams& options)
        : field(resolution, options)
    {
    }

    native::DistanceField field;
    std::vector<native::Index3D> volume_changed, slice_changed;
};

struct spacemit_mapping_snapshot
{
    enum class Kind
    {
        kSurfaceSource,
        kGeometry
    };
    mutable std::atomic<std::uint64_t> references{1};
    Kind kind = Kind::kSurfaceSource;
    float resolution_m = 0;
    std::vector<NativeChange> source;
#ifdef SPACEMIT_MAPPING_PRODUCT_RENDERING
    std::vector<std::shared_ptr<const native::rendering::GeometryBlock>> geometry;
#endif
};

struct spacemit_mapping_renderer
{
#ifdef SPACEMIT_MAPPING_PRODUCT_RENDERING
    native::rendering::RendererOptions options;
    std::unique_ptr<native::rendering::Renderer> renderer;
    std::unique_ptr<native::TsdfLayer> mirror;
    bool split_view = true;
    double apply_ms = 0, geometry_ms = 0, submit_ms = 0;
    std::size_t input_chunks = 0, output_chunks = 0;
#endif
};

namespace
{
thread_local char error_message[1024] = {};

void SetLastError(const char* message) noexcept
{
    std::size_t i = 0;
    if (message)
        for (; i + 1 < sizeof(error_message) && message[i]; ++i)
            error_message[i] = message[i];
    error_message[i] = 0;
}

void RequireArgument(bool value, const char* message)
{
    if (!value)
        throw std::invalid_argument(message);
}

template <class Function> spacemit_mapping_status RunWithStatus(Function&& function) noexcept
{
    error_message[0] = 0;
    try
    {
        function();
        return SPACEMIT_MAPPING_OK;
    }
    catch (const std::bad_alloc&)
    {
        SetLastError("The operation exceeded available memory.");
        return SPACEMIT_MAPPING_OUT_OF_MEMORY;
    }
    catch (const std::invalid_argument& error)
    {
        SetLastError(error.what());
        return SPACEMIT_MAPPING_INVALID_ARGUMENT;
    }
    catch (const std::out_of_range& error)
    {
        SetLastError(error.what());
        return SPACEMIT_MAPPING_INVALID_ARGUMENT;
    }
    catch (const std::overflow_error& error)
    {
        SetLastError(error.what());
        return SPACEMIT_MAPPING_INVALID_ARGUMENT;
    }
    catch (const std::logic_error& error)
    {
        SetLastError(error.what());
        return SPACEMIT_MAPPING_INVALID_STATE;
    }
    catch (...)
    {
        SetLastError("The mapping backend could not complete the requested operation.");
        return SPACEMIT_MAPPING_BACKEND_ERROR;
    }
}

[[maybe_unused]] spacemit_mapping_status ReportUnsupportedRendering() noexcept
{
    SetLastError("This library build does not provide rendering.");
    return SPACEMIT_MAPPING_NOT_SUPPORTED;
}

template <class Record> void ValidateRecord(const Record* record)
{
    RequireArgument(record != nullptr, "A required input record is missing.");
    RequireArgument(
        record->struct_size >= sizeof(Record), "The input record size is incompatible.");
    RequireArgument(record->abi_version == SPACEMIT_MAPPING_ABI_VERSION,
        "The input record ABI version is incompatible.");
}

std::size_t ToSize(std::uint64_t count)
{
    RequireArgument(
        count <= std::numeric_limits<std::size_t>::max(), "The item count exceeds this platform.");
    return static_cast<std::size_t>(count);
}

template <class Value> void ValidateArray(const Value* values, std::uint64_t count)
{
    RequireArgument(values || count == 0, "A nonempty array requires storage.");
    RequireArgument(ToSize(count) <= std::numeric_limits<std::size_t>::max() / sizeof(Value),
        "The array byte count exceeds this platform.");
}

spacemit_mapping_chunk_key EncodeChunkKey(native::Index3D value)
{
    return {(static_cast<std::uint64_t>(static_cast<std::uint32_t>(value.x)) << 32U) |
            static_cast<std::uint32_t>(value.y),
        static_cast<std::uint32_t>(value.z)};
}

native::Index3D DecodeChunkKey(spacemit_mapping_chunk_key value)
{
    RequireArgument((value.high >> 32U) == 0, "The chunk key is not recognized by this backend.");
    const std::uint32_t parts[] = {static_cast<std::uint32_t>(value.low >> 32U),
        static_cast<std::uint32_t>(value.low), static_cast<std::uint32_t>(value.high)};
    native::Index3D output;
    std::memcpy(&output.x, parts, sizeof(output.x));
    std::memcpy(&output.y, parts + 1, sizeof(output.y));
    std::memcpy(&output.z, parts + 2, sizeof(output.z));
    return output;
}

native::Vector3f ToNativeVector(spacemit_mapping_vec3 value)
{
    return {value.x, value.y, value.z};
}

native::RigidTransform ToNativePose(const spacemit_mapping_pose& value)
{
    native::RigidTransform output;
    for (std::size_t i = 0; i < 9; ++i)
    {
        RequireArgument(std::isfinite(value.rotation[i]), "The pose rotation must be finite.");
        output.rotation[i] = value.rotation[i];
    }
    for (std::size_t i = 0; i < 3; ++i)
        RequireArgument(
            std::isfinite(value.translation[i]), "The pose translation must be finite.");
    output.translation = {value.translation[0], value.translation[1], value.translation[2]};
    return output;
}

std::vector<native::Index3D> DecodeChunkKeys(
    const spacemit_mapping_chunk_key* values, std::uint64_t count)
{
    ValidateArray(values, count);
    std::vector<native::Index3D> result;
    result.reserve(ToSize(count));
    for (std::uint64_t i = 0; i < count; ++i)
        result.push_back(DecodeChunkKey(values[i]));
    return result;
}

std::size_t GetSnapshotSize(const spacemit_mapping_snapshot& snapshot)
{
    if (snapshot.kind == spacemit_mapping_snapshot::Kind::kSurfaceSource)
        return snapshot.source.size();
#ifdef SPACEMIT_MAPPING_PRODUCT_RENDERING
    return snapshot.geometry.size();
#else
    return 0;
#endif
}

void ValidateChange(const spacemit_mapping_change& change, spacemit_mapping_snapshot::Kind expected)
{
    RequireArgument(change.snapshot != nullptr, "A change requires a retained snapshot.");
    RequireArgument(
        change.snapshot->kind == expected, "The snapshot kind does not match the operation.");
    RequireArgument(change.item < GetSnapshotSize(*change.snapshot),
        "The snapshot item index is outside its range.");
}

std::vector<native::Index3D> ApplyChanges(
    native::TsdfLayer& destination, const spacemit_mapping_change* changes, std::uint64_t count)
{
    ValidateArray(changes, count);
    for (std::uint64_t i = 0; i < count; ++i)
    {
        ValidateChange(changes[i], spacemit_mapping_snapshot::Kind::kSurfaceSource);
        RequireArgument(changes[i].snapshot->resolution_m == destination.GetVoxelSize(),
            "The update resolution does not match its destination.");
    }
    std::vector<native::Index3D> applied;
    applied.reserve(ToSize(count));
    for (std::uint64_t i = 0; i < count; ++i)
    {
        const auto& item = changes[i].snapshot->source[ToSize(changes[i].item)];
        if (!item.block)
            destination.Erase(item.index);
        else
            destination.GetBlocks().insert_or_assign(item.index, *item.block);
        applied.push_back(item.index);
    }
    return applied;
}

std::unique_ptr<spacemit_mapping_snapshot> CaptureChunks(
    const spacemit_mapping_map& map, const std::vector<native::Index3D>& selected)
{
    auto output = std::make_unique<spacemit_mapping_snapshot>();
    output->resolution_m = map.layer.GetVoxelSize();
    output->source.reserve(selected.size());
    for (const auto index : selected)
    {
        const auto* block = map.layer.Find(index);
        output->source.push_back(
            {index, block ? std::make_shared<const native::TsdfBlock>(*block) : nullptr});
    }
    return output;
}

template <class Pixel>
native::ImageView<Pixel> MakeImageView(const Pixel* data, std::uint64_t bytes,
    std::uint64_t stride_bytes, std::uint32_t width, std::uint32_t height, bool optional,
    std::vector<Pixel>& packed)
{
    if (!data && optional)
    {
        RequireArgument(bytes == 0 && stride_bytes == 0,
            "An absent optional image must have zero size and stride.");
        return {};
    }
    RequireArgument(data != nullptr, "The image pixel allocation is missing.");
    RequireArgument(width > 0 && height > 0, "Image dimensions must be positive.");
    const auto row_bytes = static_cast<std::uint64_t>(width) * sizeof(Pixel);
    const auto stride = stride_bytes ? stride_bytes : row_bytes;
    RequireArgument(stride >= row_bytes, "The image stride is shorter than its width.");
    RequireArgument(height == 1 ||
            stride <= (std::numeric_limits<std::uint64_t>::max() - row_bytes) / (height - 1U),
        "The image accessible extent overflows.");
    const auto required = (height - 1U) * stride + row_bytes;
    RequireArgument(required <= bytes, "The image allocation is smaller than its declared extent.");
    ToSize(required);
    if (stride % sizeof(Pixel) == 0 && reinterpret_cast<std::uintptr_t>(data) % alignof(Pixel) == 0)
        return {data, ToSize(bytes / sizeof(Pixel)), width, height, ToSize(stride / sizeof(Pixel))};
    RequireArgument(static_cast<std::uint64_t>(width) * height <=
            std::numeric_limits<std::size_t>::max() / sizeof(Pixel),
        "The packed image allocation exceeds this platform.");
    packed.resize(static_cast<std::size_t>(width) * height);
    const auto* source = reinterpret_cast<const std::uint8_t*>(data);
    for (std::uint32_t y = 0; y < height; ++y)
        std::memcpy(packed.data() + static_cast<std::size_t>(y) * width,
            source + ToSize(static_cast<std::uint64_t>(y) * stride), ToSize(row_bytes));
    return {packed.data(), packed.size(), width, height};
}

void ValidateSurfaceOptions(const spacemit_mapping_surface_options* options)
{
    ValidateRecord(options);
    RequireArgument(std::isfinite(options->minimum_confidence) && options->minimum_confidence >= 0,
        "Surface confidence must be finite and nonnegative.");
    RequireArgument(std::isfinite(options->surface_band_m), "The surface band must be finite.");
    RequireArgument(std::isfinite(options->minimum_height_m) &&
            std::isfinite(options->maximum_height_m) &&
            options->minimum_height_m <= options->maximum_height_m,
        "The surface height range must have ordered finite endpoints.");
}

#ifdef SPACEMIT_MAPPING_PRODUCT_RENDERING
void RequireOpenRenderer(spacemit_mapping_renderer* renderer)
{
    RequireArgument(renderer != nullptr, "The rendering handle is missing.");
    if (!renderer->renderer || !renderer->renderer->IsOpen())
        throw std::logic_error("The rendering context is not open.");
}

void WriteRenderFrame(
    const native::rendering::FrameView& input, spacemit_mapping_render_frame* output)
{
    if (!output)
        return;
    *output = {input.dma_fd, static_cast<std::uint32_t>(input.width),
        static_cast<std::uint32_t>(input.height), static_cast<std::uint32_t>(input.stride_bytes),
        SPACEMIT_MAPPING_PIXEL_BGRX8, input.number};
}
#endif
}  // namespace

extern "C"
{
    uint32_t spacemit_mapping_abi_version(void)
    {
        return SPACEMIT_MAPPING_ABI_VERSION;
    }

    const char* spacemit_mapping_version(void)
    {
        return "1.0.0";
    }

    uint64_t spacemit_mapping_capabilities(void)
    {
        std::uint64_t bits = SPACEMIT_MAPPING_CAP_RGBD | SPACEMIT_MAPPING_CAP_DISTANCE |
            SPACEMIT_MAPPING_CAP_DISTANCE_SLICE | SPACEMIT_MAPPING_CAP_SURFACE_POINTS |
            SPACEMIT_MAPPING_CAP_EXCLUSION_MASK;
        if (native::IsFusionRvvCompiled())
            bits |= SPACEMIT_MAPPING_CAP_RVV_FUSION;
#ifdef SPACEMIT_MAPPING_PRODUCT_RENDERING
        bits |= SPACEMIT_MAPPING_CAP_RENDERING;
#endif
        return bits;
    }

    const char* spacemit_mapping_last_error(void)
    {
        return error_message;
    }

    void spacemit_mapping_pose_identity(spacemit_mapping_pose* output)
    {
        if (!output)
            return;
        *output = {};
        output->rotation[0] = output->rotation[4] = output->rotation[8] = 1;
    }

    void spacemit_mapping_map_options_init(spacemit_mapping_map_options* output)
    {
        if (output)
            *output = {sizeof(*output), SPACEMIT_MAPPING_ABI_VERSION, .05F, .2F, 7, -1, 100000};
    }

    void spacemit_mapping_rgbd_frame_init(spacemit_mapping_rgbd_frame* output)
    {
        if (!output)
            return;
        *output = {};
        output->struct_size = sizeof(*output);
        output->abi_version = SPACEMIT_MAPPING_ABI_VERSION;
        spacemit_mapping_pose_identity(&output->map_from_camera);
    }

    void spacemit_mapping_distance_options_init(spacemit_mapping_distance_options* output)
    {
        if (output)
            *output = {sizeof(*output), SPACEMIT_MAPPING_ABI_VERSION, 2, .0001F};
    }

    void spacemit_mapping_distance_request_init(spacemit_mapping_distance_request* output)
    {
        if (output)
            *output = {sizeof(*output), SPACEMIT_MAPPING_ABI_VERSION, 0, 0, -.25F, .25F, 0};
    }

    void spacemit_mapping_surface_options_init(spacemit_mapping_surface_options* output)
    {
        if (output)
            *output = {sizeof(*output), SPACEMIT_MAPPING_ABI_VERSION, 1, -1,
                -std::numeric_limits<float>::max(), std::numeric_limits<float>::max(), 1, 0};
    }

    void spacemit_mapping_renderer_options_init(spacemit_mapping_renderer_options* output)
    {
        if (output)
            *output = {sizeof(*output), SPACEMIT_MAPPING_ABI_VERSION, "/dev/dri/renderD128",
                "/dev/dri/card1", 1280, 720, 1, 1, 4096, 0, 0, 8192, 2, .01F, .25F,
                {.015F, .02F, .03F, 1}, 1, 0, 1, 1, 70, 1.5F, .12F, 18, 0, 16, 16, 0};
    }

    spacemit_mapping_status spacemit_mapping_map_create(
        const spacemit_mapping_map_options* options, spacemit_mapping_map** output)
    {
        if (output)
            *output = nullptr;
        return RunWithStatus(
            [&]
            {
                RequireArgument(output, "The output handle pointer is missing.");
                ValidateRecord(options);
                RequireArgument(options->pending_change_limit > 0,
                    "The pending change limit must be positive.");
                ToSize(options->pending_change_limit);
                *output = new spacemit_mapping_map(*options);
            });
    }

    void spacemit_mapping_map_destroy(spacemit_mapping_map* map)
    {
        delete map;
    }

    spacemit_mapping_status spacemit_mapping_map_clear(spacemit_mapping_map* map)
    {
        return RunWithStatus(
            [&]
            {
                RequireArgument(map, "The map handle is missing.");
                map->RecordChanges(map->layer.GetIndices());
                map->layer.Clear();
            });
    }

    spacemit_mapping_status spacemit_mapping_map_integrate_rgbd(spacemit_mapping_map* map,
        const spacemit_mapping_rgbd_frame* frame, spacemit_mapping_integration_stats* stats)
    {
        if (stats)
            *stats = {};
        return RunWithStatus(
            [&]
            {
                RequireArgument(map, "The map handle is missing.");
                ValidateRecord(frame);
                const auto& camera = frame->camera;
                RequireArgument(
                    camera.width <= static_cast<std::uint32_t>(std::numeric_limits<int>::max()) &&
                        camera.height <=
                            static_cast<std::uint32_t>(std::numeric_limits<int>::max()),
                    "Image dimensions exceed the supported range.");
                std::vector<float> packed_depth;
                std::vector<native::Rgb8> packed_rgb;
                std::vector<std::uint8_t> packed_mask;
                auto depth = MakeImageView(frame->depth_m, frame->depth_bytes,
                    frame->depth_stride_bytes, camera.width, camera.height, false, packed_depth);
                const auto rgb = MakeImageView(reinterpret_cast<const native::Rgb8*>(frame->rgb8),
                    frame->rgb_bytes, frame->rgb_stride_bytes, camera.width, camera.height, true,
                    packed_rgb);
                const auto excluded = MakeImageView(frame->exclude_mask, frame->mask_bytes,
                    frame->mask_stride_bytes, camera.width, camera.height, true, packed_mask);
                std::vector<std::uint8_t> active;
                std::vector<float> visible_depth;
                native::ImageView<std::uint8_t> mask;
                if (!excluded.IsEmpty())
                {
                    RequireArgument(static_cast<std::uint64_t>(camera.width) * camera.height <=
                            std::numeric_limits<std::size_t>::max(),
                        "The mask allocation is too large.");
                    active.resize(static_cast<std::size_t>(camera.width) * camera.height);
                    for (std::uint32_t y = 0; y < camera.height; ++y)
                        for (std::uint32_t x = 0; x < camera.width; ++x)
                            active[static_cast<std::size_t>(y) * camera.width + x] =
                                excluded.At(x, y) ? 0 : 1;
                    mask = {active.data(), active.size(), camera.width, camera.height};
                    // Excluded rays must not allocate chunks, clear free space, decay
                    // existing evidence or update color. The fusion workspace also
                    // skips these pixels before exposing them to either kernel.
                    visible_depth.resize(active.size());
                    for (std::uint32_t y = 0; y < camera.height; ++y)
                        for (std::uint32_t x = 0; x < camera.width; ++x)
                        {
                            const auto i = static_cast<std::size_t>(y) * camera.width + x;
                            visible_depth[i] = active[i] ? depth.At(x, y) : 0.0F;
                        }
                    depth = {
                        visible_depth.data(), visible_depth.size(), camera.width, camera.height};
                }
                auto update = map->fusion.IntegrateCamera(map->layer, depth,
                    {static_cast<int>(camera.width), static_cast<int>(camera.height), camera.fx,
                        camera.fy, camera.cx, camera.cy},
                    ToNativePose(frame->map_from_camera), rgb, mask);
                if (stats)
                    *stats = {update.stats.allocated_blocks, update.stats.candidate_voxels,
                        update.updated_blocks.size()};
                map->RecordChanges(std::move(update.updated_blocks));
            });
    }

    spacemit_mapping_status spacemit_mapping_map_chunk_count(
        const spacemit_mapping_map* map, uint64_t* count)
    {
        if (count)
            *count = 0;
        return RunWithStatus(
            [&]
            {
                RequireArgument(map && count, "The map or count output is missing.");
                *count = map->layer.Size();
            });
    }

    spacemit_mapping_status spacemit_mapping_map_capture_changes(
        const spacemit_mapping_map* map, spacemit_mapping_snapshot** output)
    {
        if (output)
            *output = nullptr;
        return RunWithStatus(
            [&]
            {
                RequireArgument(map && output, "The map or snapshot output is missing.");
                if (map->changes_overflowed)
                    throw std::logic_error(
                        "Pending change limit exceeded. Replace the replica with capture_all().");
                *output = CaptureChunks(*map, map->changed).release();
            });
    }

    spacemit_mapping_status spacemit_mapping_map_capture_all(
        const spacemit_mapping_map* map, spacemit_mapping_snapshot** output)
    {
        if (output)
            *output = nullptr;
        return RunWithStatus(
            [&]
            {
                RequireArgument(map && output, "The map or snapshot output is missing.");
                *output = CaptureChunks(*map, map->layer.GetIndices()).release();
            });
    }

    spacemit_mapping_status spacemit_mapping_map_capture_keys(const spacemit_mapping_map* map,
        const spacemit_mapping_chunk_key* keys, uint64_t count, spacemit_mapping_snapshot** output)
    {
        if (output)
            *output = nullptr;
        return RunWithStatus(
            [&]
            {
                RequireArgument(map && output, "The map or snapshot output is missing.");
                *output = CaptureChunks(*map, DecodeChunkKeys(keys, count)).release();
            });
    }

    spacemit_mapping_status spacemit_mapping_map_apply(
        spacemit_mapping_map* map, const spacemit_mapping_change* changes, uint64_t count)
    {
        return RunWithStatus(
            [&]
            {
                RequireArgument(map, "The map handle is missing.");
                map->RecordChanges(ApplyChanges(map->layer, changes, count));
            });
    }

    spacemit_mapping_status spacemit_mapping_map_clear_outside(spacemit_mapping_map* map,
        spacemit_mapping_vec3 center, float radius, spacemit_mapping_snapshot** removed)
    {
        if (removed)
            *removed = nullptr;
        return RunWithStatus(
            [&]
            {
                RequireArgument(map && removed, "The map or removal output is missing.");
                RequireArgument(std::isfinite(center.x) && std::isfinite(center.y) &&
                        std::isfinite(center.z) && std::isfinite(radius) && radius > 0,
                    "The cleanup region must have a finite center and positive radius.");
                const float extent = map->layer.GetBlockSize();
                const float coordinates[] = {center.x, center.y, center.z};
                std::vector<native::Index3D> retired;
                for (const auto key : map->layer.GetIndices())
                {
                    const std::int32_t indices[] = {key.x, key.y, key.z};
                    float squared = 0;
                    for (int axis = 0; axis < 3; ++axis)
                    {
                        const float low = indices[axis] * extent;
                        const float high =
                            static_cast<float>(std::int64_t(indices[axis]) + 1) * extent;
                        const float delta = coordinates[axis] < low
                            ? low - coordinates[axis]
                            : (coordinates[axis] > high ? coordinates[axis] - high : 0);
                        squared += delta * delta;
                    }
                    if (std::sqrt(squared) > radius)
                        retired.push_back(key);
                }
                for (const auto key : retired)
                    map->layer.Erase(key);
                *removed = CaptureChunks(*map, retired).release();
            });
    }

    spacemit_mapping_status spacemit_mapping_map_mesh_vertices(const spacemit_mapping_map* map,
        float minimum_weight, void* context, void (*append)(void*, float, float, float))
    {
        return RunWithStatus(
            [&]
            {
                RequireArgument(map && append, "The map or vertex callback is missing.");
                native::MeshLayer mesh(map->layer.GetVoxelSize());
                // Millimetre welding can collapse distinct crossings near a voxel corner.
                native::MeshExtractor extractor({minimum_weight, false});
                extractor.UpdateAll(map->layer, mesh);
                for (const auto& entry : mesh.GetBlocks())
                    for (const auto& point : entry.second.vertices)
                        append(context, point.x, point.y, point.z);
            });
    }

    spacemit_mapping_status spacemit_mapping_map_surface_points(const spacemit_mapping_map* map,
        const spacemit_mapping_surface_options* options, spacemit_mapping_surface_point* output,
        uint64_t capacity, uint64_t* written, uint64_t* total)
    {
        if (written)
            *written = 0;
        if (total)
            *total = 0;
        return RunWithStatus(
            [&]
            {
                RequireArgument(
                    map && written && total, "The map or surface count output is missing.");
                ValidateArray(output, capacity);
                ValidateSurfaceOptions(options);
                const float band = options->surface_band_m < 0 ? map->layer.GetVoxelSize()
                                                                : options->surface_band_m;
                const auto eligible = [&](const native::TsdfBlock& block, std::size_t i, float z)
                {
                    return block.weight[i] >= options->minimum_confidence &&
                        std::abs(block.distance_m[i]) <= band && z >= options->minimum_height_m &&
                        z <= options->maximum_height_m;
                };
                const float resolution = map->layer.GetVoxelSize();
                const float extent = map->layer.GetBlockSize();
                std::uint64_t found = 0;
                for (const auto& entry : map->layer.GetBlocks())
                    for (int i = 0; i < native::kVoxelsPerBlock; ++i)
                    {
                        const float z = entry.first.z * extent +
                            (static_cast<float>(i % native::kVoxelsPerSide) + .5F) * resolution;
                        if (eligible(entry.second, static_cast<std::size_t>(i), z))
                            ++found;
                    }
                *total = found;
                if (!capacity || !found)
                    return;
                const std::uint64_t step = found / capacity + (found % capacity != 0);
                std::uint64_t ordinal = 0, copied = 0;
                for (const auto& entry : map->layer.GetBlocks())
                    for (int i = 0; i < native::kVoxelsPerBlock; ++i)
                    {
                        const float z = entry.first.z * extent +
                            (static_cast<float>(i % native::kVoxelsPerSide) + .5F) * resolution;
                        if (!eligible(entry.second, static_cast<std::size_t>(i), z) ||
                            ordinal++ % step)
                            continue;
                        const auto offset = static_cast<std::size_t>(i);
                        const auto& block = entry.second;
                        output[copied++] = {entry.first.x * extent +
                                (static_cast<float>(
                                    i / (native::kVoxelsPerSide * native::kVoxelsPerSide)) +
                                    .5F) *
                                    resolution,
                            entry.first.y * extent +
                                (static_cast<float>(
                                    (i / native::kVoxelsPerSide) % native::kVoxelsPerSide) +
                                    .5F) *
                                    resolution,
                            z,
                            UINT32_C(0xff000000) |
                                (static_cast<std::uint32_t>(block.red[offset]) << 16U) |
                                (static_cast<std::uint32_t>(block.green[offset]) << 8U) |
                                block.blue[offset]};
                    }
                *written = copied;
            });
    }

    void spacemit_mapping_snapshot_retain(const spacemit_mapping_snapshot* snapshot)
    {
        if (snapshot)
            snapshot->references.fetch_add(1, std::memory_order_relaxed);
    }

    void spacemit_mapping_snapshot_release(const spacemit_mapping_snapshot* snapshot)
    {
        if (snapshot && snapshot->references.fetch_sub(1, std::memory_order_acq_rel) == 1)
            delete snapshot;
    }

    spacemit_mapping_status spacemit_mapping_snapshot_count(
        const spacemit_mapping_snapshot* snapshot, uint64_t* count)
    {
        if (count)
            *count = 0;
        return RunWithStatus(
            [&]
            {
                RequireArgument(snapshot && count, "The snapshot or count output is missing.");
                *count = GetSnapshotSize(*snapshot);
            });
    }

    spacemit_mapping_status spacemit_mapping_snapshot_item(
        const spacemit_mapping_snapshot* snapshot, uint64_t offset,
        spacemit_mapping_chunk_info* output)
    {
        if (output)
            *output = {};
        return RunWithStatus(
            [&]
            {
                RequireArgument(snapshot && output, "The snapshot or item output is missing.");
                RequireArgument(offset < GetSnapshotSize(*snapshot),
                    "The snapshot item index is outside its range.");
                if (snapshot->kind == spacemit_mapping_snapshot::Kind::kSurfaceSource)
                {
                    const auto& item = snapshot->source[ToSize(offset)];
                    *output = {EncodeChunkKey(item.index), item.block ? 0U : 1U, 0};
                }
#ifdef SPACEMIT_MAPPING_PRODUCT_RENDERING
                else
                {
                    const auto& item = *snapshot->geometry[ToSize(offset)];
                    *output = {EncodeChunkKey(item.index), item.removed ? 1U : 0U, 0};
                }
#endif
            });
    }

    spacemit_mapping_status spacemit_mapping_snapshot_select(
        const spacemit_mapping_change* changes, uint64_t count, spacemit_mapping_snapshot** output)
    {
        if (output)
            *output = nullptr;
        return RunWithStatus(
            [&]
            {
                RequireArgument(output && count > 0,
                    "Snapshot selection requires at least one item and an output.");
                ValidateArray(changes, count);
                RequireArgument(
                    changes[0].snapshot, "Snapshot selection requires retained source snapshots.");
                auto selected = std::make_unique<spacemit_mapping_snapshot>();
                selected->kind = changes[0].snapshot->kind;
                selected->resolution_m = changes[0].snapshot->resolution_m;
                for (std::uint64_t i = 0; i < count; ++i)
                {
                    ValidateChange(changes[i], selected->kind);
                    RequireArgument(changes[i].snapshot->resolution_m == selected->resolution_m,
                        "Selected snapshots must have the same resolution.");
                    if (selected->kind == spacemit_mapping_snapshot::Kind::kSurfaceSource)
                        selected->source.push_back(
                            changes[i].snapshot->source[ToSize(changes[i].item)]);
#ifdef SPACEMIT_MAPPING_PRODUCT_RENDERING
                    else
                        selected->geometry.push_back(
                            changes[i].snapshot->geometry[ToSize(changes[i].item)]);
#endif
                }
                *output = selected.release();
            });
    }

    spacemit_mapping_status spacemit_mapping_distance_create(float resolution,
        const spacemit_mapping_distance_options* options, spacemit_mapping_distance** output)
    {
        if (output)
            *output = nullptr;
        return RunWithStatus(
            [&]
            {
                RequireArgument(output, "The distance output pointer is missing.");
                ValidateRecord(options);
                native::DistanceFieldParams settings;
                settings.maximum_distance_m = options->maximum_distance_m;
                settings.minimum_tsdf_weight = options->minimum_surface_confidence;
                *output = new spacemit_mapping_distance(resolution, settings);
            });
    }

    void spacemit_mapping_distance_destroy(spacemit_mapping_distance* distance)
    {
        delete distance;
    }

    spacemit_mapping_status spacemit_mapping_distance_update(spacemit_mapping_distance* distance,
        const spacemit_mapping_map* map, const spacemit_mapping_chunk_key* keys, uint64_t count,
        const spacemit_mapping_distance_request* request, spacemit_mapping_distance_stats* stats)
    {
        if (stats)
            *stats = {};
        return RunWithStatus(
            [&]
            {
                RequireArgument(distance && map, "The distance or map handle is missing.");
                RequireArgument(distance->field.GetVoxelSize() == map->layer.GetVoxelSize(),
                    "Map and distance resolutions differ.");
                ValidateRecord(request);
                auto selected = DecodeChunkKeys(keys, count);
                if (request->all_input)
                {
                    const auto resident = map->layer.GetIndices();
                    selected.insert(selected.end(), resident.begin(), resident.end());
                }
                native::DistanceUpdate update;
                if (request->slice)
                {
                    update = distance->field.UpdateSlice(map->layer, selected,
                        native::HeightBand{request->minimum_height_m, request->maximum_height_m,
                            request->output_height_m});
                    distance->slice_changed = update.updated_blocks;
                }
                else
                {
                    update = distance->field.Update(map->layer, selected);
                    distance->volume_changed = update.updated_blocks;
                }
                if (stats)
                    *stats = {update.stats.input_blocks, update.updated_blocks.size(),
                        update.stats.propagated_blocks,
                        request->slice ? distance->field.GetSliceLayer().Size()
                                        : distance->field.GetLayer().Size()};
            });
    }

    spacemit_mapping_status spacemit_mapping_distance_retire(spacemit_mapping_distance* distance,
        const spacemit_mapping_map* map, const spacemit_mapping_chunk_key* removed, uint64_t count,
        const spacemit_mapping_distance_request* request)
    {
        return RunWithStatus(
            [&]
            {
                RequireArgument(distance && map, "The distance or map handle is missing.");
                ValidateRecord(request);
                const auto retired = DecodeChunkKeys(removed, count);
                const float extent = distance->field.GetVoxelSize() * native::kVoxelsPerSide;
                RequireArgument(std::isfinite(request->minimum_height_m) &&
                        std::isfinite(request->maximum_height_m) &&
                        std::isfinite(request->output_height_m) &&
                        request->minimum_height_m <= request->maximum_height_m,
                    "The slice height range must have ordered finite endpoints.");
                const double first =
                    std::floor(static_cast<double>(request->minimum_height_m) / extent);
                const double last =
                    std::floor(static_cast<double>(request->maximum_height_m) / extent);
                const double output =
                    std::floor(static_cast<double>(request->output_height_m) / extent);
                RequireArgument(first >= std::numeric_limits<std::int32_t>::min() &&
                        last <= std::numeric_limits<std::int32_t>::max() &&
                        output >= std::numeric_limits<std::int32_t>::min() &&
                        output <= std::numeric_limits<std::int32_t>::max(),
                    "The slice height exceeds this backend's coordinate range.");
                for (auto item : retired)
                {
                    distance->field.GetLayer().Erase(item);
                    distance->volume_changed.push_back(item);
                    bool supported = false;
                    for (std::int64_t z = static_cast<std::int64_t>(first);
                        z <= static_cast<std::int64_t>(last) && !supported; ++z)
                        supported =
                            map->layer.Contains({item.x, item.y, static_cast<std::int32_t>(z)});
                    const native::Index3D column{item.x, item.y, static_cast<std::int32_t>(output)};
                    if (!supported && distance->field.GetSliceLayer().Erase(column))
                        distance->slice_changed.push_back(column);
                }
            });
    }

    spacemit_mapping_status spacemit_mapping_distance_capture_geometry(
        const spacemit_mapping_distance* distance, uint32_t slice,
        spacemit_mapping_snapshot** output)
    {
        if (output)
            *output = nullptr;
#ifdef SPACEMIT_MAPPING_PRODUCT_RENDERING
        return RunWithStatus(
            [&]
            {
                RequireArgument(distance && output, "The distance or snapshot output is missing.");
                auto snapshot = std::make_unique<spacemit_mapping_snapshot>();
                snapshot->kind = spacemit_mapping_snapshot::Kind::kGeometry;
                snapshot->resolution_m = distance->field.GetVoxelSize();
                auto blocks = native::rendering::DistanceCells(
                    slice ? distance->field.GetSliceLayer() : distance->field.GetLayer(),
                    slice ? distance->slice_changed : distance->volume_changed,
                    distance->field.GetParams().maximum_distance_m, slice != 0);
                snapshot->geometry.reserve(blocks.size());
                for (auto& block : blocks)
                    snapshot->geometry.push_back(
                        std::make_shared<native::rendering::GeometryBlock>(std::move(block)));
                *output = snapshot.release();
            });
#else
        (void)distance;
        (void)slice;
        return ReportUnsupportedRendering();
#endif
    }

    spacemit_mapping_status spacemit_mapping_distance_chunk_count(
        const spacemit_mapping_distance* distance, uint32_t slice, uint64_t* count)
    {
        if (count)
            *count = 0;
        return RunWithStatus(
            [&]
            {
                RequireArgument(distance && count, "The distance or count output is missing.");
                *count = slice ? distance->field.GetSliceLayer().Size()
                                : distance->field.GetLayer().Size();
            });
    }

    spacemit_mapping_status spacemit_mapping_distance_query(
        const spacemit_mapping_distance* distance, const spacemit_mapping_vec3* positions,
        uint64_t count, uint32_t slice, float* distances, uint8_t* found)
    {
        return RunWithStatus(
            [&]
            {
                RequireArgument(distance, "The distance handle is missing.");
                ValidateArray(positions, count);
                ValidateArray(distances, count);
                ValidateArray(found, count);
                if (count)
                    std::fill_n(found, ToSize(count), 0);
                for (std::uint64_t i = 0; i < count; ++i)
                {
                    float value = 0;
                    const bool known = slice
                        ? distance->field.SliceDistanceAt(positions[i].x, positions[i].y, &value)
                        : distance->field.DistanceAt(ToNativeVector(positions[i]), &value);
                    found[i] = known ? 1 : 0;
                    if (known)
                        distances[i] = value;
                }
            });
    }

    spacemit_mapping_status spacemit_mapping_renderer_create(
        const spacemit_mapping_renderer_options* options, spacemit_mapping_renderer** output)
    {
        if (output)
            *output = nullptr;
#ifdef SPACEMIT_MAPPING_PRODUCT_RENDERING
        return RunWithStatus(
            [&]
            {
                RequireArgument(output, "The rendering output pointer is missing.");
                ValidateRecord(options);
                RequireArgument(
                    options->width <= static_cast<std::uint32_t>(std::numeric_limits<int>::max()) &&
                        options->height <=
                            static_cast<std::uint32_t>(std::numeric_limits<int>::max()),
                    "The rendering dimensions exceed the supported range.");
                auto state = std::make_unique<spacemit_mapping_renderer>();
                auto& config = state->options;
                if (options->render_device)
                    config.render_device = options->render_device;
                if (options->display_device)
                    config.display_device = options->display_device;
                config.width = static_cast<int>(options->width);
                config.height = static_cast<int>(options->height);
                config.headless = options->headless != 0;
                state->split_view = options->split_view != 0;
                config.maximum_blocks = ToSize(options->maximum_chunks);
                config.maximum_vertices_per_block = options->maximum_vertices_per_chunk
                    ? ToSize(options->maximum_vertices_per_chunk)
                    : 512;
                config.maximum_indices_per_block = options->maximum_indices_per_chunk
                    ? ToSize(options->maximum_indices_per_chunk)
                    : 512;
                config.maximum_trajectory_points = ToSize(options->maximum_trajectory_points);
                config.point_size_pixels = options->point_size_pixels;
                config.trajectory_step_m = options->trajectory_step_m;
                config.camera_axis_m = options->camera_axis_m;
                std::copy_n(options->clear_rgba, 4, config.clear_color.begin());
                config.frustum_culling = options->frustum_culling != 0;
                config.colored_cubes = options->colored_cells != 0;
                config.wait_for_display = options->wait_for_display != 0;
                config.secondary_camera_indicator = options->secondary_camera_indicator != 0;
                config.secondary_fov_degrees = options->secondary_fov_degrees;
                config.secondary_fov_range_m = options->secondary_fov_range_m;
                config.secondary_marker_m = options->secondary_marker_m;
                config.secondary_marker_pixels = options->secondary_marker_pixels;
                config.secondary_overlay_z_m = options->secondary_overlay_height_m;
                config.overlay_x = options->overlay_x;
                config.overlay_y = options->overlay_y;
                config.overlay_maximum_width = options->overlay_maximum_width;
                state->renderer = std::make_unique<native::rendering::Renderer>(config);
                *output = state.release();
            });
#else
        (void)options;
        return ReportUnsupportedRendering();
#endif
    }

    void spacemit_mapping_renderer_destroy(spacemit_mapping_renderer* renderer)
    {
        delete renderer;
    }

    spacemit_mapping_status spacemit_mapping_renderer_open(spacemit_mapping_renderer* renderer)
    {
#ifdef SPACEMIT_MAPPING_PRODUCT_RENDERING
        return RunWithStatus(
            [&]
            {
                RequireArgument(renderer && renderer->renderer, "The rendering handle is missing.");
                renderer->renderer->Open();
                renderer->renderer->SetView(renderer->split_view
                        ? native::rendering::ViewMode::kSurfaceAndDistance
                        : native::rendering::ViewMode::kSurfacePoints);
                renderer->renderer->Render();
            });
#else
        (void)renderer;
        return ReportUnsupportedRendering();
#endif
    }

    spacemit_mapping_status spacemit_mapping_renderer_close(spacemit_mapping_renderer* renderer)
    {
#ifdef SPACEMIT_MAPPING_PRODUCT_RENDERING
        return RunWithStatus(
            [&]
            {
                RequireArgument(renderer && renderer->renderer, "The rendering handle is missing.");
                renderer->renderer->Close();
                if (renderer->renderer->IsOpen())
                    throw std::logic_error(
                        "Close the renderer on its owning thread outside callbacks.");
                renderer->mirror.reset();
            });
#else
        (void)renderer;
        return ReportUnsupportedRendering();
#endif
    }

    spacemit_mapping_status spacemit_mapping_renderer_projection(
        spacemit_mapping_renderer* renderer, const float matrix[16], uint32_t layer)
    {
#ifdef SPACEMIT_MAPPING_PRODUCT_RENDERING
        return RunWithStatus(
            [&]
            {
                RequireOpenRenderer(renderer);
                RequireArgument(matrix && layer <= 1,
                    "A projection matrix and valid scene layer are required.");
                native::rendering::Matrix4 projection;
                for (std::size_t i = 0; i < projection.size(); ++i)
                {
                    RequireArgument(
                        std::isfinite(matrix[i]), "Projection matrix entries must be finite.");
                    projection[i] = matrix[i];
                }
                renderer->renderer->SetProjection(projection,
                    layer ? native::rendering::SceneLayer::kSecondary
                            : native::rendering::SceneLayer::kPrimary);
            });
#else
        (void)renderer;
        (void)matrix;
        (void)layer;
        return ReportUnsupportedRendering();
#endif
    }

    spacemit_mapping_status spacemit_mapping_renderer_camera(
        spacemit_mapping_renderer* renderer, const spacemit_mapping_pose* camera)
    {
#ifdef SPACEMIT_MAPPING_PRODUCT_RENDERING
        return RunWithStatus(
            [&]
            {
                RequireOpenRenderer(renderer);
                RequireArgument(camera, "The camera pose is missing.");
                renderer->renderer->SetCamera(ToNativePose(*camera));
            });
#else
        (void)renderer;
        (void)camera;
        return ReportUnsupportedRendering();
#endif
    }

    spacemit_mapping_status spacemit_mapping_renderer_trajectory(
        spacemit_mapping_renderer* renderer, const spacemit_mapping_vec3* points, uint64_t count)
    {
#ifdef SPACEMIT_MAPPING_PRODUCT_RENDERING
        return RunWithStatus(
            [&]
            {
                RequireOpenRenderer(renderer);
                ValidateArray(points, count);
                std::vector<native::Vector3f> trajectory;
                trajectory.reserve(ToSize(count));
                for (std::uint64_t i = 0; i < count; ++i)
                {
                    RequireArgument(std::isfinite(points[i].x) && std::isfinite(points[i].y) &&
                            std::isfinite(points[i].z),
                        "Trajectory points must be finite.");
                    trajectory.push_back(ToNativeVector(points[i]));
                }
                renderer->renderer->ReplaceTrajectory(trajectory);
            });
#else
        (void)renderer;
        (void)points;
        (void)count;
        return ReportUnsupportedRendering();
#endif
    }

    spacemit_mapping_status spacemit_mapping_renderer_overlay(
        spacemit_mapping_renderer* renderer, const spacemit_mapping_nv12_overlay* frame)
    {
#ifdef SPACEMIT_MAPPING_PRODUCT_RENDERING
        return RunWithStatus(
            [&]
            {
                RequireOpenRenderer(renderer);
                RequireArgument(frame, "The image overlay descriptor is missing.");
                RequireArgument(
                    frame->width <= static_cast<std::uint32_t>(std::numeric_limits<int>::max()) &&
                        frame->height <=
                            static_cast<std::uint32_t>(std::numeric_limits<int>::max()) &&
                        frame->stride_bytes <=
                            static_cast<std::uint32_t>(std::numeric_limits<int>::max()),
                    "The overlay dimensions or stride exceed the supported range.");
                renderer->renderer->SetOverlay(
                    native::rendering::Nv12Buffer{frame->dma_fd, static_cast<int>(frame->width),
                        static_cast<int>(frame->height), static_cast<int>(frame->stride_bytes)});
            });
#else
        (void)renderer;
        (void)frame;
        return ReportUnsupportedRendering();
#endif
    }

    spacemit_mapping_status spacemit_mapping_renderer_surface(spacemit_mapping_renderer* renderer,
        const spacemit_mapping_change* changes, uint64_t count,
        const spacemit_mapping_surface_options* options)
    {
#ifdef SPACEMIT_MAPPING_PRODUCT_RENDERING
        return RunWithStatus(
            [&]
            {
                RequireOpenRenderer(renderer);
                ValidateSurfaceOptions(options);
                ValidateArray(changes, count);
                if (!count)
                    return;
                ValidateChange(changes[0], spacemit_mapping_snapshot::Kind::kSurfaceSource);
                const float resolution = changes[0].snapshot->resolution_m;

                if (!renderer->mirror)
                    renderer->mirror = std::make_unique<native::TsdfLayer>(resolution);
                RequireArgument(renderer->mirror->GetVoxelSize() == resolution,
                    "Surface resolution changed within the rendering session.");
                const auto begin = std::chrono::steady_clock::now();
                const auto changed = ApplyChanges(*renderer->mirror, changes, count);
                const auto applied = std::chrono::steady_clock::now();
                native::rendering::GridOptions settings;
                settings.minimum_weight = options->minimum_confidence;
                settings.surface_band_m = options->surface_band_m;
                settings.minimum_z_m = options->minimum_height_m;
                settings.maximum_z_m = options->maximum_height_m;
                const auto generator = options->interpolate_surface
                    ? native::rendering::Generator::kSurfacePoints
                    : native::rendering::Generator::kSurfaceBand;
                auto geometry =
                    native::rendering::TsdfGrid(*renderer->mirror, changed, generator, settings);
                const auto prepared = std::chrono::steady_clock::now();
                renderer->renderer->Update(geometry);
                const auto submitted = std::chrono::steady_clock::now();
                renderer->apply_ms =
                    std::chrono::duration<double, std::milli>(applied - begin).count();
                renderer->geometry_ms =
                    std::chrono::duration<double, std::milli>(prepared - applied).count();
                renderer->submit_ms =
                    std::chrono::duration<double, std::milli>(submitted - prepared).count();
                renderer->input_chunks = ToSize(count);
                renderer->output_chunks = geometry.size();
            });
#else
        (void)renderer;
        (void)changes;
        (void)count;
        (void)options;
        return ReportUnsupportedRendering();
#endif
    }

    spacemit_mapping_status spacemit_mapping_renderer_geometry(spacemit_mapping_renderer* renderer,
        const spacemit_mapping_change* changes, uint64_t count, uint32_t layer)
    {
#ifdef SPACEMIT_MAPPING_PRODUCT_RENDERING
        return RunWithStatus(
            [&]
            {
                RequireOpenRenderer(renderer);
                ValidateArray(changes, count);
                RequireArgument(layer <= 1, "The scene layer is outside the supported range.");
                std::vector<native::rendering::GeometryBlock> geometry;
                geometry.reserve(ToSize(count));
                for (std::uint64_t i = 0; i < count; ++i)
                {
                    ValidateChange(changes[i], spacemit_mapping_snapshot::Kind::kGeometry);
                    geometry.push_back(*changes[i].snapshot->geometry[ToSize(changes[i].item)]);
                }
                renderer->renderer->Update(geometry,
                    layer ? native::rendering::SceneLayer::kSecondary
                            : native::rendering::SceneLayer::kPrimary);
            });
#else
        (void)renderer;
        (void)changes;
        (void)count;
        (void)layer;
        return ReportUnsupportedRendering();
#endif
    }

    spacemit_mapping_status spacemit_mapping_renderer_render(spacemit_mapping_renderer* renderer,
        spacemit_mapping_overlay_callback overlay, void* user, spacemit_mapping_render_frame* frame)
    {
        if (frame)
        {
            *frame = {};
            frame->dma_fd = -1;
        }
#ifdef SPACEMIT_MAPPING_PRODUCT_RENDERING
        return RunWithStatus(
            [&]
            {
                RequireOpenRenderer(renderer);
                const auto output = renderer->renderer->Render(
                    [&](int width, int height)
                    {
                        if (overlay)
                            overlay(user, static_cast<std::uint32_t>(width),
                                static_cast<std::uint32_t>(height));
                    });
                WriteRenderFrame(output, frame);
            });
#else
        (void)renderer;
        (void)overlay;
        (void)user;
        return ReportUnsupportedRendering();
#endif
    }

    spacemit_mapping_status spacemit_mapping_renderer_frame(
        const spacemit_mapping_renderer* renderer, spacemit_mapping_render_frame* frame)
    {
        if (frame)
        {
            *frame = {};
            frame->dma_fd = -1;
        }
#ifdef SPACEMIT_MAPPING_PRODUCT_RENDERING
        return RunWithStatus(
            [&]
            {
                RequireArgument(renderer && renderer->renderer && frame,
                    "The renderer or frame output is missing.");
                if (!renderer->renderer->IsOpen())
                    throw std::logic_error("The rendering context is not open.");
                WriteRenderFrame(renderer->renderer->GetCurrentFrame(), frame);
            });
#else
        (void)renderer;
        return ReportUnsupportedRendering();
#endif
    }

    spacemit_mapping_status spacemit_mapping_renderer_statistics(
        const spacemit_mapping_renderer* renderer, spacemit_mapping_render_stats* stats)
    {
        if (stats)
            *stats = {};
#ifdef SPACEMIT_MAPPING_PRODUCT_RENDERING
        return RunWithStatus(
            [&]
            {
                RequireArgument(renderer && renderer->renderer && stats,
                    "The renderer or statistics output is missing.");
                const auto& input = renderer->renderer->GetStats();
                *stats = {input.frames, input.updates, input.removals, input.evictions,
                    input.uploaded_bytes, input.compute_dispatches, input.resident_blocks,
                    input.visible_blocks, input.resident_vertices, input.gpu_capacity_bytes,
                    input.indexed_multi_draw ? 1U : 0U, 0, input.prepare_ms, input.draw_ms,
                    input.fence_ms, input.page_flip_ms, renderer->apply_ms, renderer->geometry_ms,
                    renderer->submit_ms, renderer->input_chunks, renderer->output_chunks};
            });
#else
        (void)renderer;
        return ReportUnsupportedRendering();
#endif
    }
}  // extern "C"
