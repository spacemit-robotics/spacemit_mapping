// SPDX-License-Identifier: Apache-2.0
/**
 * @file session.cpp
 * @brief Coordinate frame integration, map updates and incremental consumers.
 */

#include "spacemit_mapping/mapping/session.h"
#include "spacemit_mapping/mapping/state.h"
#include "input_checks.h"
#include "spacemit_mapping/map_storage/grid.h"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <set>
#include <variant>

namespace spacemit_mapping
{
namespace
{
constexpr ConsumerId kDistanceConsumer = 0, kMeshConsumer = 1, kHistoryConsumer = 2;

template <class T> T& Required(const std::unique_ptr<T>& object, const char* message)
{
    if (!object)
        throw std::logic_error(message);
    return *object;
}

template <class Pixel> std::vector<Pixel> CopyImage(ImageView<Pixel> image)
{
    std::vector<Pixel> result(image.GetWidth() * image.GetHeight());
    for (std::size_t y = 0; y < image.GetHeight(); ++y)
        std::copy_n(image.Row(y), image.GetWidth(), result.data() + y * image.GetWidth());
    return result;
}

MapFrameUpdate Owned(TsdfFrameResult result)
{
    MapFrameUpdate output;
    output.tsdf = result.stats;
    output.view_blocks = std::move(result.view_blocks);
    output.updated_blocks = std::move(result.updated_blocks);
    output.color_blocks = std::move(result.color_blocks);
    return output;
}

MapFrameUpdate Owned(OccupancyFrameResult result)
{
    MapFrameUpdate output;
    output.occupancy = result.stats;
    output.view_blocks = result.updated_blocks;
    output.updated_blocks = std::move(result.updated_blocks);
    return output;
}

void ExternalConsumer(ConsumerId id)
{
    if (id < kFirstExternalMapConsumer)
        throw std::invalid_argument("Map consumer IDs below 16 are reserved");
}

std::vector<Index3D> GetMeshOwners(const TsdfLayer& source, const std::vector<Index3D>& blocks)
{
    std::set<Index3D> owners;
    for (auto index : blocks)
        for (int dx = 0; dx <= 1; ++dx)
            for (int dy = 0; dy <= 1; ++dy)
                for (int dz = 0; dz <= 1; ++dz)
                {
                    const auto x = std::int64_t(index.x) - dx, y = std::int64_t(index.y) - dy,
                                z = std::int64_t(index.z) - dz;
                    const auto minimum = std::numeric_limits<std::int32_t>::min();
                    if (x < minimum || y < minimum || z < minimum)
                        continue;
                    const Index3D owner{static_cast<std::int32_t>(x), static_cast<std::int32_t>(y),
                        static_cast<std::int32_t>(z)};
                    if (source.Contains(owner))
                        owners.insert(owner);
                }
    return {owners.begin(), owners.end()};
}

void ValidateSphere(BoundingSphere sphere)
{
    if (!(sphere.radius > 0) || !std::isfinite(sphere.radius) || !std::isfinite(sphere.center.x) ||
        !std::isfinite(sphere.center.y) || !std::isfinite(sphere.center.z))
        throw std::invalid_argument("Map sphere requires finite center and positive finite radius");
}

void ValidateObservationPose(const RigidTransform& pose)
{
    for (float value : pose.rotation)
        if (!std::isfinite(value))
            throw std::invalid_argument("Saved observation rotation must be finite");
    if (!std::isfinite(pose.translation.x) || !std::isfinite(pose.translation.y) ||
        !std::isfinite(pose.translation.z))
        throw std::invalid_argument("Saved observation translation must be finite");
}

float ExteriorSquared(Index3D index, float size, Vector3f center, bool upper_from_origin)
{
    const float minimum[3] = {index.x * size, index.y * size, index.z * size};
    const float maximum[3] = {upper_from_origin
            ? minimum[0] + size
            : static_cast<float>(std::int64_t(index.x) + 1) * size,
        upper_from_origin ? minimum[1] + size
                            : static_cast<float>(std::int64_t(index.y) + 1) * size,
        upper_from_origin ? minimum[2] + size
                            : static_cast<float>(std::int64_t(index.z) + 1) * size};
    const float coordinate[3] = {center.x, center.y, center.z};
    float squared = 0;
    for (int axis = 0; axis < 3; ++axis)
    {
        const float delta = coordinate[axis] < minimum[axis] ? minimum[axis] - coordinate[axis]
            : coordinate[axis] > maximum[axis]               ? coordinate[axis] - maximum[axis]
                                                            : 0;
        squared += delta * delta;
    }
    return squared;
}

template <class Layer> auto OwnedBlocks(const Layer& layer)
{
    auto indices = layer.GetIndices();
    std::sort(indices.begin(), indices.end());
    return layer.CopyUpdates(indices);
}

template <class Layer>
void RestoreBlocks(Layer& layer, const std::vector<BlockUpdate<typename Layer::BlockType>>& blocks)
{
    std::set<Index3D> unique;
    for (const auto& item : blocks)
        if (item.removed || !unique.insert(item.index).second)
            throw std::invalid_argument("Full map state requires unique resident blocks");
    layer.ApplyUpdates(blocks);
}
}  // namespace

struct MapSession::State
{
    struct CameraCache
    {
        std::vector<float> pixels;
        PinholeCamera camera;
        RigidTransform pose;
    };

    struct LidarCache
    {
        std::vector<float> pixels;
        Lidar lidar;
        RigidTransform pose;
    };

    State(float size, MapKind selected, std::size_t capacity)
        : voxel(size), kind(selected), tracker(capacity), pending_capacity(capacity)
    {
        TsdfLayer check_resolution(size);
        switch (kind)
        {
        case MapKind::kNone:
            break;
        case MapKind::kTsdf:
        case MapKind::kOccupancy:
        case MapKind::kTsdfWithHistory:
            break;
        default:
            throw std::invalid_argument("Unsupported map kind");
        }
        settings.tsdf.kernel.truncation_m = 4 * voxel;
        if (kind == MapKind::kTsdf || kind == MapKind::kTsdfWithHistory)
        {
            tsdf = std::make_unique<TsdfLayer>(voxel);
            colors = std::make_unique<ColorLayer>(voxel);
            mesh = std::make_unique<MeshLayer>(voxel);
            tsdf_fusion = std::make_unique<TsdfFusion>(settings.tsdf);
            color_fusion = std::make_unique<ColorFusion>(settings.appearance);
            mesh_extractor = std::make_unique<MeshExtractor>(settings.mesh);
        }
        if (kind == MapKind::kOccupancy)
        {
            occupancy = std::make_unique<OccupancyLayer>(voxel);
            occupancy_fusion = std::make_unique<OccupancyFusion>(settings.occupancy);
        }
        if (kind != MapKind::kNone)
            distance = std::make_unique<DistanceField>(voxel, settings.distance);
        if (kind == MapKind::kTsdfWithHistory)
        {
            freespace = std::make_unique<FreespaceLayer>(voxel);
            history = std::make_unique<FreespaceUpdater>(settings.freespace);
        }
        InitializeConsumers();
    }

    void InitializeConsumers()
    {
        if (distance)
            (void)tracker.Snapshot(kDistanceConsumer);
        if (mesh)
            (void)tracker.Snapshot(kMeshConsumer);
        if (history)
            (void)tracker.Snapshot(kHistoryConsumer);
    }

    std::vector<Index3D> Sources() const
    {
        if (tsdf)
            return tsdf->GetIndices();
        if (occupancy)
            return occupancy->GetIndices();
        return {};
    }

    std::vector<Index3D> Selected(const UpdateBatch& batch, bool full) const
    {
        return full || batch.FullUpdate() ? Sources() : batch.GetBlocks();
    }

    void Notify(const std::vector<Index3D>& blocks, std::initializer_list<ConsumerId> internal = {})
    {
        if (blocks.empty())
            return;
        std::vector<ConsumerId> targets(internal);
        targets.insert(targets.end(), external.begin(), external.end());
        if (!targets.empty())
            tracker.MarkChanged(blocks, targets);
    }

    void RemoveBlocks(const std::vector<Index3D>& blocks)
    {
        if (blocks.empty())
            return;
        if (!external.empty())
            tracker.MarkAll(std::vector<ConsumerId>(external.begin(), external.end()));
        tracker.MarkChanged(blocks);
        std::optional<UpdateBatch> distance_batch;
        if (distance)
            distance_batch = tracker.Snapshot(kDistanceConsumer);
        const bool had_mesh = mesh && mesh->Size() != 0;
        try
        {
            for (auto index : blocks)
            {
                if (tsdf)
                    tsdf->Erase(index);
                if (occupancy)
                    occupancy->Erase(index);
                if (colors)
                    colors->Erase(index);
                if (freespace)
                    freespace->Erase(index);
                if (mesh)
                    mesh->Erase(index);
            }
            if (had_mesh)
            {
                const auto owners = GetMeshOwners(*tsdf, blocks);
                mesh_extractor->Update(*tsdf, owners, *mesh);
                UpdateMeshColors(*colors, owners, *mesh);
            }
            if (distance && (distance->GetLayer().Size() || distance->GetSliceLayer().Size()))
            {
                DistanceField replacement(voxel, settings.distance);
                if (mode == DistanceMode::kVolume)
                {
                    if (tsdf)
                        replacement.UpdateAll(*tsdf, freespace.get());
                    else
                        replacement.UpdateAll(*occupancy);
                }
                else if (mode == DistanceMode::kSlice && last_band)
                    std::visit(
                        [&](const auto& band)
                        {
                            if (tsdf)
                                replacement.UpdateSliceAll(*tsdf, band, freespace.get());
                            else
                                replacement.UpdateSliceAll(*occupancy, band);
                        },
                        *last_band);
                *distance = std::move(replacement);
                tracker.Acknowledge(*distance_batch);
            }
        }
        catch (...)
        {
            tracker.MarkAll();
            throw;
        }
    }

    DecayResult ApplyDecay(
        const BlockExclusions& exclusions, const CameraMapView* camera, const LidarMapView* lidar)
    {
        if (!tsdf && !occupancy)
            throw std::logic_error("This map has no projective layer to decay");
        try
        {
            DecayResult result;
            if (tsdf)
            {
                if (camera)
                    result = DecayLayer(*tsdf, settings.tsdf_decay, exclusions, *camera);
                else if (lidar)
                    result = DecayLayer(*tsdf, settings.tsdf_decay, exclusions, *lidar);
                else
                    result = DecayLayer(*tsdf, settings.tsdf_decay, exclusions);
            }
            else
            {
                if (camera)
                    result = DecayLayer(*occupancy, settings.occupancy_decay, exclusions, *camera);
                else if (lidar)
                    result = DecayLayer(*occupancy, settings.occupancy_decay, exclusions, *lidar);
                else
                    result = DecayLayer(*occupancy, settings.occupancy_decay, exclusions);
            }
            tracker.MarkChanged(result.updated_blocks);
            RemoveBlocks(result.removed_blocks);
            return result;
        }
        catch (...)
        {
            tracker.MarkAll();
            throw;
        }
    }

    std::vector<Index3D> UpdateHistory(
        TimestampMs time, bool full, const CameraMapView* camera, const LidarMapView* lidar)
    {
        auto& updater = Required(history, "This map has no freespace history");
        auto batch = tracker.Snapshot(kHistoryConsumer);
        auto blocks = Selected(batch, full);
        blocks.erase(std::remove_if(blocks.begin(), blocks.end(),
                        [&](Index3D i) { return !tsdf->Contains(i); }),
            blocks.end());
        try
        {
            std::vector<Index3D> processed;
            if (camera)
                processed = updater.Update(*tsdf, blocks, time, *freespace, *camera);
            else if (lidar)
                processed = updater.Update(*tsdf, blocks, time, *freespace, *lidar);
            else
                processed = updater.Update(*tsdf, blocks, time, *freespace);
            Notify(processed, {kDistanceConsumer});
            tracker.Acknowledge(batch);
            return processed;
        }
        catch (...)
        {
            tracker.MarkAll();
            throw;
        }
    }

    float voxel;
    MapKind kind;
    MapSessionParams settings;
    DistanceMode mode = DistanceMode::kUnset;
    ChangeTracker tracker;
    std::size_t pending_capacity;
    std::set<ConsumerId> external;
    std::unique_ptr<TsdfLayer> tsdf;
    std::unique_ptr<OccupancyLayer> occupancy;
    std::unique_ptr<ColorLayer> colors;
    std::unique_ptr<FreespaceLayer> freespace;
    std::unique_ptr<MeshLayer> mesh;
    std::unique_ptr<TsdfFusion> tsdf_fusion;
    std::unique_ptr<OccupancyFusion> occupancy_fusion;
    std::unique_ptr<ColorFusion> color_fusion;
    std::unique_ptr<FreespaceUpdater> history;
    std::unique_ptr<DistanceField> distance;
    std::unique_ptr<MeshExtractor> mesh_extractor;
    std::optional<CameraCache> last_camera;
    std::optional<LidarCache> last_lidar;
    std::vector<Index3D> last_view;
    std::optional<std::variant<HeightBand, PlaneBand>> last_band;
};

MapSession::MapSession(float size, MapKind kind, std::size_t capacity)
    : state_(std::make_unique<State>(size, kind, capacity))
{
}

MapSession::~MapSession() = default;
MapSession::MapSession(MapSession&&) noexcept = default;
MapSession& MapSession::operator=(MapSession&&) noexcept = default;

float MapSession::GetVoxelSize() const noexcept
{
    return state_->voxel;
}

std::size_t MapSession::GetPendingCapacity() const noexcept
{
    return state_->pending_capacity;
}

MapKind MapSession::GetKind() const noexcept
{
    return state_->kind;
}

DistanceMode MapSession::GetDistanceMode() const noexcept
{
    return state_->mode;
}

const MapSessionParams& MapSession::GetParams() const noexcept
{
    return state_->settings;
}

void MapSession::SetParams(const MapSessionParams& params)
{
    auto& s = *state_;
    if (s.tsdf_fusion)
    {
        TsdfFusion check(params.tsdf);
        ColorFusion color(params.appearance);
        MeshExtractor mesh(params.mesh);
    }
    if (s.occupancy_fusion)
    {
        OccupancyFusion check(params.occupancy);
    }
    if (s.distance)
    {
        DistanceField check(s.voxel, params.distance);
    }
    if (s.history)
    {
        FreespaceUpdater check(params.freespace);
    }
    s.tracker.MarkAll();
    if (s.tsdf_fusion)
        s.tsdf_fusion->SetParams(params.tsdf);
    if (s.occupancy_fusion)
        s.occupancy_fusion->SetParams(params.occupancy);
    if (s.color_fusion)
        s.color_fusion->SetParams(params.appearance);
    if (s.mesh_extractor)
        s.mesh_extractor->SetParams(params.mesh);
    if (s.distance)
        s.distance->SetParams(params.distance);
    if (s.history)
        s.history->SetParams(params.freespace);
    s.settings = params;
}

MapFrameUpdate MapSession::IntegrateCamera(ImageView<float> depth, const PinholeCamera& camera,
    const RigidTransform& pose, ImageView<Rgb8> rgb, ImageView<std::uint8_t> mask)
{
    auto& s = *state_;
    if (s.kind == MapKind::kNone)
        return {};
    mapping_detail::CheckImage(depth, camera.GetWidth(), camera.GetHeight());
    State::CameraCache cache{CopyImage(depth), camera, pose};
    try
    {
        auto result = s.tsdf_fusion
            ? Owned(s.tsdf_fusion->IntegrateCamera(*s.tsdf, depth, camera, pose, rgb, mask))
            : Owned(s.occupancy_fusion->IntegrateCamera(*s.occupancy, depth, camera, pose, mask));
        s.last_view = result.view_blocks;
        s.last_camera = std::move(cache);
        s.tracker.MarkChanged(result.updated_blocks);
        s.Notify(result.color_blocks, {kMeshConsumer});
        return result;
    }
    catch (...)
    {
        s.tracker.MarkAll();
        throw;
    }
}

MapFrameUpdate MapSession::IntegrateCameraInBlocks(ImageView<float> depth,
    const PinholeCamera& camera, const RigidTransform& pose, const std::vector<Index3D>& indices,
    ImageView<std::uint8_t> mask)
{
    auto& s = *state_;
    if (!s.occupancy_fusion)
        return {};
    mapping_detail::CheckImage(depth, camera.GetWidth(), camera.GetHeight());
    State::CameraCache cache{CopyImage(depth), camera, pose};
    try
    {
        auto result = Owned(s.occupancy_fusion->IntegrateCameraInBlocks(
            *s.occupancy, depth, camera, pose, indices, mask));
        s.last_view = result.view_blocks;
        s.last_camera = std::move(cache);
        s.tracker.MarkChanged(result.updated_blocks);
        return result;
    }
    catch (...)
    {
        s.tracker.MarkAll();
        throw;
    }
}

MapFrameUpdate MapSession::IntegrateLidar(ImageView<float> ranges, const Lidar& lidar,
    const RigidTransform& pose, ImageView<std::uint8_t> mask)
{
    auto& s = *state_;
    if (s.kind == MapKind::kNone)
        return {};
    mapping_detail::CheckImage(ranges, lidar.GetWidth(), lidar.GetHeight());
    State::LidarCache cache{CopyImage(ranges), lidar, pose};
    try
    {
        auto result = s.tsdf_fusion
            ? Owned(s.tsdf_fusion->IntegrateLidar(*s.tsdf, ranges, lidar, pose, mask))
            : Owned(s.occupancy_fusion->IntegrateLidar(*s.occupancy, ranges, lidar, pose, mask));
        s.last_view = result.view_blocks;
        s.last_lidar = std::move(cache);
        s.tracker.MarkChanged(result.updated_blocks);
        return result;
    }
    catch (...)
    {
        s.tracker.MarkAll();
        throw;
    }
}

MapFrameUpdate MapSession::IntegratePointcloud(const Pointcloud& points, const Lidar& lidar,
    const RigidTransform& pose, const std::optional<ScanMotion>& motion)
{
    if (GetKind() == MapKind::kNone)
        return {};
    const auto ranges = RangeImageFromPointcloud(points, pose, lidar, motion);
    return IntegrateLidar({ranges.data(), ranges.size(), std::size_t(lidar.GetWidth()),
                                std::size_t(lidar.GetHeight())},
        lidar, pose);
}

AppearanceResult MapSession::IntegrateColor(ImageView<Rgb8> rgb, const PinholeCamera& camera,
    const RigidTransform& pose, ImageView<std::uint8_t> mask)
{
    auto& s = *state_;
    if (!s.color_fusion)
        return {};
    try
    {
        auto result = s.color_fusion->IntegrateRgb(*s.tsdf, *s.colors, rgb, camera, pose, mask);
        s.Notify(result.updated_blocks, {kMeshConsumer});
        return result;
    }
    catch (...)
    {
        s.tracker.MarkAll();
        throw;
    }
}

AppearanceResult MapSession::IntegrateColor(ImageView<Rgb8> rgb, ImageView<float> depth,
    const PinholeCamera& camera, const RigidTransform& pose, ImageView<std::uint8_t> mask)
{
    auto& s = *state_;
    if (!s.color_fusion)
        return {};
    try
    {
        auto result =
            s.color_fusion->IntegrateRgbd(*s.tsdf, *s.colors, rgb, depth, camera, pose, mask);
        s.Notify(result.updated_blocks, {kMeshConsumer});
        return result;
    }
    catch (...)
    {
        s.tracker.MarkAll();
        throw;
    }
}

std::vector<Index3D> MapSession::UpdateFreespace(TimestampMs time, bool full)
{
    return state_->UpdateHistory(time, full, nullptr, nullptr);
}

std::vector<Index3D> MapSession::UpdateFreespace(TimestampMs time, ImageView<float> depth,
    const PinholeCamera& camera, const RigidTransform& pose, bool full)
{
    const auto& p = state_->settings.tsdf;
    const CameraMapView view{depth, camera, pose, p.maximum_distance_m, 2 * p.kernel.truncation_m};
    return state_->UpdateHistory(time, full, &view, nullptr);
}

std::vector<Index3D> MapSession::UpdateFreespace(TimestampMs time, ImageView<float> ranges,
    const Lidar& lidar, const RigidTransform& pose, bool full)
{
    const auto& p = state_->settings.tsdf;
    const LidarMapView view{ranges, lidar, pose, p.maximum_distance_m, 2 * p.kernel.truncation_m};
    return state_->UpdateHistory(time, full, nullptr, &view);
}

DistanceUpdate MapSession::UpdateDistance(bool full)
{
    auto& s = *state_;
    auto& field = Required(s.distance, "This map has no distance field");
    if (s.mode == DistanceMode::kSlice)
        throw std::logic_error("A map session cannot mix volume and slice distance modes");
    s.mode = DistanceMode::kVolume;
    auto batch = s.tracker.Snapshot(kDistanceConsumer);
    const auto blocks = s.Selected(batch, full);
    try
    {
        auto result = s.tsdf ? field.Update(*s.tsdf, blocks, s.freespace.get())
                            : field.Update(*s.occupancy, blocks);
        s.Notify(result.updated_blocks);
        s.tracker.Acknowledge(batch);
        return result;
    }
    catch (...)
    {
        s.tracker.MarkAll();
        throw;
    }
}

DistanceUpdate MapSession::UpdateSlice(HeightBand band, bool full)
{
    auto& s = *state_;
    auto& field = Required(s.distance, "This map has no distance field");
    if (s.mode == DistanceMode::kVolume)
        throw std::logic_error("A map session cannot mix volume and slice distance modes");
    s.mode = DistanceMode::kSlice;
    auto batch = s.tracker.Snapshot(kDistanceConsumer);
    const auto blocks = s.Selected(batch, full);
    try
    {
        auto result = s.tsdf ? field.UpdateSlice(*s.tsdf, blocks, band, s.freespace.get())
                            : field.UpdateSlice(*s.occupancy, blocks, band);
        s.last_band = band;
        s.Notify(result.updated_blocks);
        s.tracker.Acknowledge(batch);
        return result;
    }
    catch (...)
    {
        s.tracker.MarkAll();
        throw;
    }
}

DistanceUpdate MapSession::UpdateSlice(bool full, const std::optional<Plane>& ground)
{
    const auto& p = state_->settings;
    if (ground)
        return UpdateSlice(
            PlaneBand{*ground, p.slice_above_plane_m, p.slice_thickness_m, p.slice.output_m}, full);
    return UpdateSlice(p.slice, full);
}

DistanceUpdate MapSession::UpdateSlice(const PlaneBand& band, bool full)
{
    auto& s = *state_;
    auto& field = Required(s.distance, "This map has no distance field");
    if (s.mode == DistanceMode::kVolume)
        throw std::logic_error("A map session cannot mix volume and slice distance modes");
    s.mode = DistanceMode::kSlice;
    auto batch = s.tracker.Snapshot(kDistanceConsumer);
    const auto blocks = s.Selected(batch, full);
    try
    {
        auto result = s.tsdf ? field.UpdateSlice(*s.tsdf, blocks, band, s.freespace.get())
                            : field.UpdateSlice(*s.occupancy, blocks, band);
        s.last_band = band;
        s.Notify(result.updated_blocks);
        s.tracker.Acknowledge(batch);
        return result;
    }
    catch (...)
    {
        s.tracker.MarkAll();
        throw;
    }
}

MeshUpdate MapSession::UpdateMesh(bool full)
{
    auto& s = *state_;
    if (!s.mesh_extractor)
        return {};
    auto batch = s.tracker.Snapshot(kMeshConsumer);
    auto blocks = s.Selected(batch, full);
    if (!(full || batch.FullUpdate()))
        blocks = GetMeshOwners(*s.tsdf, blocks);
    else
        std::sort(blocks.begin(), blocks.end());
    try
    {
        auto result = s.mesh_extractor->Update(*s.tsdf, blocks, *s.mesh);
        UpdateMeshColors(*s.colors, blocks, *s.mesh);
        s.Notify(result.processed_blocks);
        s.tracker.Acknowledge(batch);
        return result;
    }
    catch (...)
    {
        s.tracker.MarkAll();
        throw;
    }
}

DecayResult MapSession::Decay(const BlockExclusions& exclusions)
{
    return state_->ApplyDecay(exclusions, nullptr, nullptr);
}

DecayResult MapSession::DecayExcludingLastView(
    ObservationSource source, const BlockExclusions& exclusions)
{
    auto& s = *state_;
    const float maximum =
        s.tsdf ? s.settings.tsdf.maximum_distance_m : s.settings.occupancy.maximum_distance_m;
    const float truncation = s.tsdf ? s.settings.tsdf.kernel.truncation_m
                                    : s.settings.occupancy.truncation_vox * s.voxel;
    if (source == ObservationSource::kCamera)
    {
        if (!s.last_camera)
            return Decay(exclusions);
        const auto& cache = *s.last_camera;
        const CameraMapView view{
            {cache.pixels.data(), cache.pixels.size(), std::size_t(cache.camera.GetWidth()),
                std::size_t(cache.camera.GetHeight())},
            cache.camera, cache.pose, maximum, truncation};
        return s.ApplyDecay(exclusions, &view, nullptr);
    }
    if (source == ObservationSource::kLidar)
    {
        if (!s.last_lidar)
            return Decay(exclusions);
        const auto& cache = *s.last_lidar;
        const LidarMapView view{
            {cache.pixels.data(), cache.pixels.size(), std::size_t(cache.lidar.GetWidth()),
                std::size_t(cache.lidar.GetHeight())},
            cache.lidar, cache.pose, maximum, truncation};
        return s.ApplyDecay(exclusions, nullptr, &view);
    }
    throw std::invalid_argument("Unknown observation source for map decay");
}

std::vector<Index3D> MapSession::EraseBlocks(const std::vector<Index3D>& indices)
{
    std::set<Index3D> unique(indices.begin(), indices.end());
    std::vector<Index3D> result(unique.begin(), unique.end());
    state_->RemoveBlocks(result);
    return result;
}

std::vector<Index3D> MapSession::EraseOutsideSphere(BoundingSphere sphere)
{
    ValidateSphere(sphere);
    auto& s = *state_;
    std::vector<Index3D> removed;
    for (auto index : s.Sources())
        if (std::sqrt(ExteriorSquared(index, s.voxel * kVoxelsPerSide, sphere.center, false)) >
            sphere.radius)
            removed.push_back(index);
    return EraseBlocks(removed);
}

std::vector<Index3D> MapSession::ClearInsideShapes(const std::vector<BoundingShape>& shapes)
{
    auto& s = *state_;
    auto& layer = Required(s.tsdf, "This map has no TSDF layer to clear");
    const float size = s.voxel * kVoxelsPerSide;
    std::vector<Index3D> touched;
    for (const auto& entry : layer.GetBlocks())
        if (std::any_of(shapes.begin(), shapes.end(),
                [&](const auto& shape) { return shape.TouchesBlock(entry.first, size); }))
            touched.push_back(entry.first);
    s.tracker.MarkChanged(touched);
    for (auto index : touched)
    {
        auto& block = *layer.Find(index);
        for (int i = 0; i < kVoxelsPerBlock; ++i)
        {
            const Vector3f center{index.x * size + (i / 64 + 0.5F) * s.voxel,
                index.y * size + (i / 8 % 8 + 0.5F) * s.voxel,
                index.z * size + (i % 8 + 0.5F) * s.voxel};
            if (std::any_of(shapes.begin(), shapes.end(),
                    [&](const auto& shape) { return shape.Contains(center); }))
            {
                block.distance_m[i] = 0;
                block.weight[i] = 0;
            }
        }
    }
    return touched;
}

std::vector<Index3D> MapSession::MarkUnobservedFree(BoundingSphere sphere)
{
    auto& s = *state_;
    auto& layer = Required(s.tsdf, "This map has no TSDF layer to mark free");
    ValidateSphere(sphere);
    const auto c = sphere.center;
    const float r = sphere.radius;
    const auto minimum = BlockIndexFromPosition({c.x - r, c.y - r, c.z - r}, s.voxel);
    const auto maximum = BlockIndexFromPosition({c.x + r, c.y + r, c.z + r}, s.voxel);
    std::vector<Index3D> touched;
    for (std::int64_t x = minimum.x; x <= maximum.x; ++x)
        for (std::int64_t y = minimum.y; y <= maximum.y; ++y)
            for (std::int64_t z = minimum.z; z <= maximum.z; ++z)
            {
                const Index3D index{static_cast<std::int32_t>(x), static_cast<std::int32_t>(y),
                    static_cast<std::int32_t>(z)};
                if (ExteriorSquared(index, s.voxel * kVoxelsPerSide, c, true) < r * r)
                    touched.push_back(index);
            }
    s.tracker.MarkChanged(touched);
    try
    {
        for (auto index : touched)
        {
            auto& block = layer.Allocate(index);
            for (int i = 0; i < kVoxelsPerBlock; ++i)
                if (block.weight[i] < 0.001F)
                {
                    block.distance_m[i] = s.settings.tsdf.kernel.truncation_m;
                    block.weight[i] = 0.1F;
                }
        }
    }
    catch (...)
    {
        s.tracker.MarkAll();
        throw;
    }
    return touched;
}

void MapSession::MarkChanged(const std::vector<Index3D>& indices)
{
    state_->tracker.MarkChanged(indices);
}

void MapSession::MarkAll()
{
    state_->tracker.MarkAll();
}

UpdateBatch MapSession::GetPendingUpdates(ConsumerId consumer)
{
    ExternalConsumer(consumer);
    state_->external.insert(consumer);
    return state_->tracker.Snapshot(consumer);
}

void MapSession::Acknowledge(const UpdateBatch& batch)
{
    ExternalConsumer(batch.Consumer());
    state_->tracker.Acknowledge(batch);
}

std::vector<Index3D> MapSession::AllBlockIndices() const
{
    const auto& s = *state_;
    std::set<Index3D> unique;
    const auto add = [&](const auto& layer)
    {
        for (auto index : layer.GetIndices())
            unique.insert(index);
    };
    if (s.tsdf)
        add(*s.tsdf);
    if (s.occupancy)
        add(*s.occupancy);
    if (s.colors)
        add(*s.colors);
    if (s.freespace)
        add(*s.freespace);
    if (s.mesh)
        add(*s.mesh);
    if (s.distance)
    {
        add(s.distance->GetLayer());
        add(s.distance->GetSliceLayer());
    }
    return {unique.begin(), unique.end()};
}

const std::vector<Index3D>& MapSession::GetLastViewBlocks() const noexcept
{
    return state_->last_view;
}

TimestampMs MapSession::GetHistoryTime() const
{
    return Required(state_->history, "This map has no freespace history").GetLastUpdateTime();
}

MapState MapSession::Snapshot() const
{
    const auto& s = *state_;
    MapState result;
    result.voxel_size_m = s.voxel;
    result.kind = s.kind;
    result.pending_capacity = s.pending_capacity;
    result.params = s.settings;
    result.distance_mode = s.mode;
    result.history_time_ms = s.history ? s.history->GetLastUpdateTime() : 0;
    result.slice_band = s.last_band;
    result.last_view_blocks = s.last_view;
    if (s.history)
    {
        const auto history = state_->tracker.Snapshot(kHistoryConsumer);
        result.history_full_update = history.FullUpdate();
        if (!history.FullUpdate())
            result.history_pending = history.GetBlocks();
    }
    if (s.tsdf)
        result.tsdf = OwnedBlocks(*s.tsdf);
    if (s.occupancy)
        result.occupancy = OwnedBlocks(*s.occupancy);
    if (s.colors)
        result.colors = OwnedBlocks(*s.colors);
    if (s.freespace)
        result.history = OwnedBlocks(*s.freespace);
    if (s.mesh)
        result.mesh = OwnedBlocks(*s.mesh);
    if (s.distance)
        result.distance = s.distance->Snapshot();
    if (s.last_camera)
        result.camera =
            CameraObservation{s.last_camera->pixels, s.last_camera->camera, s.last_camera->pose};
    if (s.last_lidar)
        result.lidar =
            LidarObservation{s.last_lidar->pixels, s.last_lidar->lidar, s.last_lidar->pose};
    return result;
}

void MapSession::Restore(const MapState& data)
{
    if (data.voxel_size_m != GetVoxelSize() || data.kind != GetKind())
        throw std::invalid_argument("Map state kind or resolution differs from its destination");
    if (data.pending_capacity == 0)
        throw std::invalid_argument("Saved pending capacity must be positive");
    MapSession replacement(GetVoxelSize(), GetKind(), state_->pending_capacity);
    replacement.SetParams(data.params);
    auto& s = *replacement.state_;
    if (data.distance_mode != DistanceMode::kUnset && data.distance_mode != DistanceMode::kVolume &&
        data.distance_mode != DistanceMode::kSlice)
        throw std::invalid_argument("Invalid restored distance mode");
    if ((!s.tsdf && (!data.tsdf.empty() || !data.colors.empty() || !data.mesh.empty())) ||
        (!s.occupancy && !data.occupancy.empty()) ||
        (!s.freespace &&
            (!data.history.empty() || data.history_time_ms != 0 || data.history_full_update ||
                !data.history_pending.empty())) ||
        (bool(s.distance) != data.distance.has_value()))
        throw std::invalid_argument("Map state has layers incompatible with its kind");
    if (s.kind == MapKind::kNone &&
        (data.camera || data.lidar || !data.last_view_blocks.empty() ||
            data.distance_mode != DistanceMode::kUnset))
        throw std::invalid_argument(
            "Inactive map state cannot contain observations or active distance mode");
    if (data.slice_band && data.distance_mode != DistanceMode::kSlice)
        throw std::invalid_argument("A saved slice band requires slice mode");
    if (data.slice_band)
    {
        DistanceField check(s.voxel, data.distance->params);
        std::visit(
            [&](const auto& band)
            {
                if (s.tsdf)
                {
                    TsdfLayer empty(s.voxel);
                    check.UpdateSliceAll(empty, band);
                }
                else
                {
                    OccupancyLayer empty(s.voxel);
                    check.UpdateSliceAll(empty, band);
                }
            },
            *data.slice_band);
    }
    for (const auto& item : data.mesh)
    {
        const auto& b = item.block;
        if ((!b.normals.empty() && b.normals.size() != b.vertices.size()) ||
            (!b.colors.empty() && b.colors.size() != b.vertices.size()) ||
            b.triangles.size() % 3 != 0)
            throw std::invalid_argument("Restored mesh attribute or triangle shape is invalid");
        for (auto i : b.triangles)
            if (i < 0 || static_cast<std::size_t>(i) >= b.vertices.size())
                throw std::invalid_argument("Restored mesh triangle references an absent vertex");
    }
    if (data.camera)
    {
        const auto& c = *data.camera;
        if (c.depth.size() != std::size_t(c.camera.GetWidth()) * c.camera.GetHeight())
            throw std::invalid_argument("Restored camera observation must be tightly packed");
        ValidateObservationPose(c.pose);
        s.last_camera = State::CameraCache{c.depth, c.camera, c.pose};
    }
    if (data.lidar)
    {
        const auto& c = *data.lidar;
        if (c.ranges.size() != c.lidar.Size())
            throw std::invalid_argument("Restored LiDAR observation has wrong size");
        ValidateObservationPose(c.pose);
        s.last_lidar = State::LidarCache{c.ranges, c.lidar, c.pose};
    }
    if (s.tsdf)
        RestoreBlocks(*s.tsdf, data.tsdf);
    if (s.occupancy)
        RestoreBlocks(*s.occupancy, data.occupancy);
    if (s.colors)
        RestoreBlocks(*s.colors, data.colors);
    if (s.freespace)
        RestoreBlocks(*s.freespace, data.history);
    if (s.mesh)
        RestoreBlocks(*s.mesh, data.mesh);
    if (s.history)
    {
        s.history->RestoreClock(data.history_time_ms);
        if (data.history_full_update && !data.history_pending.empty())
            throw std::invalid_argument("Full history update cannot also specify a partial domain");
        std::set<Index3D> unique(data.history_pending.begin(), data.history_pending.end());
        if (unique.size() != data.history_pending.size())
            throw std::invalid_argument("Saved history update domain has duplicate keys");
        s.tracker.Acknowledge(s.tracker.Snapshot(kHistoryConsumer));
        if (data.history_full_update)
            s.tracker.MarkAll({kHistoryConsumer});
        else
            s.tracker.MarkChanged(data.history_pending, {kHistoryConsumer});
    }
    if (s.distance)
        s.distance->Restore(*data.distance);
    s.mode = data.distance_mode;
    s.last_band = data.slice_band;
    s.last_view = data.last_view_blocks;
    state_.swap(replacement.state_);
}

void MapSession::Clear()
{
    auto& s = *state_;
    s.tracker.Reset();
    s.external.clear();
    if (s.tsdf)
        s.tsdf->Clear();
    if (s.occupancy)
        s.occupancy->Clear();
    if (s.colors)
        s.colors->Clear();
    if (s.freespace)
        s.freespace->Clear();
    if (s.mesh)
        s.mesh->Clear();
    if (s.distance)
        s.distance->Clear();
    if (s.history)
        s.history->ResetClock();
    s.last_camera.reset();
    s.last_lidar.reset();
    s.last_band.reset();
    s.last_view.clear();
    s.mode = DistanceMode::kUnset;
    s.InitializeConsumers();
}

TsdfLayer& MapSession::GetTsdf()
{
    return Required(state_->tsdf, "This map has no TSDF layer");
}

const TsdfLayer& MapSession::GetTsdf() const
{
    return Required(state_->tsdf, "This map has no TSDF layer");
}

OccupancyLayer& MapSession::GetOccupancy()
{
    return Required(state_->occupancy, "This map has no occupancy layer");
}

const OccupancyLayer& MapSession::GetOccupancy() const
{
    return Required(state_->occupancy, "This map has no occupancy layer");
}

ColorLayer& MapSession::GetColors()
{
    return Required(state_->colors, "This map has no separate color layer");
}

const ColorLayer& MapSession::GetColors() const
{
    return Required(state_->colors, "This map has no separate color layer");
}

FreespaceLayer& MapSession::GetFreespace()
{
    return Required(state_->freespace, "This map has no freespace layer");
}

const FreespaceLayer& MapSession::GetFreespace() const
{
    return Required(state_->freespace, "This map has no freespace layer");
}

MeshLayer& MapSession::GetMesh()
{
    return Required(state_->mesh, "This map has no surface mesh");
}

const MeshLayer& MapSession::GetMesh() const
{
    return Required(state_->mesh, "This map has no surface mesh");
}

DistanceField& MapSession::GetDistanceField()
{
    return Required(state_->distance, "This map has no distance field");
}

const DistanceField& MapSession::GetDistanceField() const
{
    return Required(state_->distance, "This map has no distance field");
}

}  // namespace spacemit_mapping
