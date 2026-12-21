// SPDX-License-Identifier: Apache-2.0
/**
 * @file session.h
 * @brief Coordinate frame integration, map updates and incremental consumers.
 */

#ifndef SESSION_H
#define SESSION_H

#include "spacemit_mapping/distance_field/field.h"
#include "spacemit_mapping/fusion/appearance.h"
#include "spacemit_mapping/fusion/frames.h"
#include "spacemit_mapping/map_storage/change_tracker.h"
#include "spacemit_mapping/mapping/decay.h"
#include "spacemit_mapping/mapping/freespace.h"
#include "spacemit_mapping/surface/mesh.h"

#include <memory>

namespace spacemit_mapping
{

enum class MapKind
{
    kNone,
    kTsdf,
    kOccupancy,
    kTsdfWithHistory
};
enum class DistanceMode
{
    kUnset,
    kVolume,
    kSlice
};
enum class ObservationSource
{
    kCamera,
    kLidar
};
inline constexpr ConsumerId kFirstExternalMapConsumer = 16;

struct MapSessionParams
{
    TsdfFrameParams tsdf;
    OccupancyFrameParams occupancy;
    AppearanceParams appearance;
    FreespaceParams freespace;
    DistanceFieldParams distance;
    MeshParams mesh;
    TsdfDecayOptions tsdf_decay;
    OccupancyDecayOptions occupancy_decay;
    HeightBand slice;
    float slice_above_plane_m = 0;
    float slice_thickness_m = 0.1F;
};

struct MapFrameUpdate
{
    TsdfFrameStats tsdf;
    OccupancyFrameStats occupancy;
    std::vector<Index3D> view_blocks, updated_blocks, color_blocks;
};

struct MapState;  // Include mapping/state.h when using the owning state API.

// Owns all map state; borrowed layer references require caller synchronization.
class MapSession
{
public:
    // Fix the map kind and resolution at construction. A consumer exceeding the pending block
    // limit must process a full update.
    explicit MapSession(float voxel_size_m, MapKind kind = MapKind::kTsdf,
        std::size_t maximum_pending_blocks = 100000);
    ~MapSession();
    MapSession(MapSession&&) noexcept;
    MapSession& operator=(MapSession&&) noexcept;
    MapSession(const MapSession&) = delete;
    MapSession& operator=(const MapSession&) = delete;
    float GetVoxelSize() const noexcept;
    std::size_t GetPendingCapacity() const noexcept;
    MapKind GetKind() const noexcept;
    DistanceMode GetDistanceMode() const noexcept;
    const MapSessionParams& GetParams() const noexcept;
    void SetParams(const MapSessionParams& params);
    void Clear();
    // Copy map state for later restoration. Include mapping/state.h to use the returned value.
    MapState Snapshot() const;
    // Fixed kind/resolution must match; success invalidates old borrows/tickets.
    void Restore(const MapState& state);

    // Fuse camera Z depths in metres using a layer-from-camera pose. Return independent lists of
    // observed and modified blocks.
    MapFrameUpdate IntegrateCamera(ImageView<float> depth, const PinholeCamera& camera,
        const RigidTransform& pose, ImageView<Rgb8> aligned_rgb = {},
        ImageView<std::uint8_t> mask = {});
    MapFrameUpdate IntegrateCameraInBlocks(ImageView<float> depth, const PinholeCamera& camera,
        const RigidTransform& pose, const std::vector<Index3D>& indices,
        ImageView<std::uint8_t> mask = {});
    // Fuse radial ranges in metres using the lidar pose in map coordinates.
    MapFrameUpdate IntegrateLidar(ImageView<float> ranges, const Lidar& lidar,
        const RigidTransform& pose, ImageView<std::uint8_t> mask = {});
    // Project points to lidar ranges before fusion. Optional scan motion compensates for per-
    // point timing.
    MapFrameUpdate IntegratePointcloud(const Pointcloud& points, const Lidar& lidar,
        const RigidTransform& start_pose, const std::optional<ScanMotion>& motion = std::nullopt);
    // Integrate RGB measurements using the supplied camera calibration and pose.
    AppearanceResult IntegrateColor(ImageView<Rgb8> rgb, const PinholeCamera& camera,
        const RigidTransform& pose, ImageView<std::uint8_t> mask = {});
    AppearanceResult IntegrateColor(ImageView<Rgb8> rgb, ImageView<float> depth,
        const PinholeCamera& camera, const RigidTransform& pose, ImageView<std::uint8_t> mask = {});

    // Update occupancy history at the given observation time in milliseconds. Return changed
    // history blocks.
    std::vector<Index3D> UpdateFreespace(TimestampMs time_ms, bool full = false);
    std::vector<Index3D> UpdateFreespace(TimestampMs time_ms, ImageView<float> depth,
        const PinholeCamera& camera, const RigidTransform& pose, bool full = false);
    std::vector<Index3D> UpdateFreespace(TimestampMs time_ms, ImageView<float> ranges,
        const Lidar& lidar, const RigidTransform& pose, bool full = false);
    // Consume pending geometry changes or request full recomputation with full set to true.
    DistanceUpdate UpdateDistance(bool full = false);
    DistanceUpdate UpdateSlice(
        bool full = false, const std::optional<Plane>& ground = std::nullopt);
    DistanceUpdate UpdateSlice(HeightBand band, bool full = false);
    DistanceUpdate UpdateSlice(const PlaneBand& band, bool full = false);
    // Rebuild affected mesh blocks and return the update for downstream consumers.
    MeshUpdate UpdateMesh(bool full = false);

    DecayResult Decay(const BlockExclusions& exclusions = {});
    DecayResult DecayExcludingLastView(
        ObservationSource source, const BlockExclusions& exclusions = {});
    std::vector<Index3D> EraseBlocks(const std::vector<Index3D>& indices);
    std::vector<Index3D> EraseOutsideSphere(BoundingSphere sphere);
    std::vector<Index3D> ClearInsideShapes(const std::vector<BoundingShape>& shapes);
    std::vector<Index3D> MarkUnobservedFree(BoundingSphere sphere);

    // Register changes after mutating borrowed layer data directly.
    void MarkChanged(const std::vector<Index3D>& indices);
    void MarkAll();
    // Capture a consumer-specific ticket. Acknowledge only after applying its updates.
    UpdateBatch GetPendingUpdates(ConsumerId consumer);
    // Retire changes up to the ticket revision while preserving later updates.
    void Acknowledge(const UpdateBatch& batch);
    std::vector<Index3D> AllBlockIndices() const;
    const std::vector<Index3D>& GetLastViewBlocks() const noexcept;
    TimestampMs GetHistoryTime() const;

    // Layer getters return borrowed references. Request only layers enabled by this session kind.
    TsdfLayer& GetTsdf();
    const TsdfLayer& GetTsdf() const;
    OccupancyLayer& GetOccupancy();
    const OccupancyLayer& GetOccupancy() const;
    ColorLayer& GetColors();
    const ColorLayer& GetColors() const;
    FreespaceLayer& GetFreespace();
    const FreespaceLayer& GetFreespace() const;
    MeshLayer& GetMesh();
    const MeshLayer& GetMesh() const;
    DistanceField& GetDistanceField();
    const DistanceField& GetDistanceField() const;

private:
    struct State;
    std::unique_ptr<State> state_;
};

}  // namespace spacemit_mapping

#endif  // SESSION_H
