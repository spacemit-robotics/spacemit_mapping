// SPDX-License-Identifier: Apache-2.0
/**
 * @file multi_session.h
 * @brief Coordinate foreground and background maps for masked observations.
 */

#ifndef MULTI_SESSION_H
#define MULTI_SESSION_H

#include "spacemit_mapping/mapping/dynamics.h"
#include "spacemit_mapping/mapping/masks.h"
#include "spacemit_mapping/mapping/session.h"

namespace spacemit_mapping
{

enum class MappingMode
{
    kStaticTsdf,
    kStaticOccupancy,
    kDynamic,
    kHumanTsdf,
    kHumanOccupancy
};

struct MultiMapParams
{
    int minimum_mask_area = 2000;
    bool clean_small_components = true;
    float box_proximity_m = 0.2F;
};

struct MultiMapFrame
{
    MapFrameUpdate background, foreground;
};

struct MultiMapDistance
{
    DistanceUpdate background, foreground;
};

struct MultiMapState;  // Include mapping/state.h for the owning state API.

// Owns two maps and all results; caller coordinates access to borrowed getters.
class MultiMapSession
{
public:
    MultiMapSession(float voxel_size_m, MappingMode mode,
        DistanceMode distance = DistanceMode::kVolume, std::size_t maximum_pending_blocks = 100000);
    MultiMapSession(MultiMapSession&&) noexcept = default;
    MultiMapSession& operator=(MultiMapSession&&) noexcept = default;
    MultiMapSession(const MultiMapSession&) = delete;
    MultiMapSession& operator=(const MultiMapSession&) = delete;
    MappingMode GetMode() const noexcept;
    DistanceMode GetDistancePreference() const noexcept;
    const MultiMapParams& GetParams() const noexcept;
    void SetParams(const MultiMapParams& params);
    // Configure the background map and optional foreground map independently.
    void SetMapParams(const MapSessionParams& background,
        const std::optional<MapSessionParams>& foreground = std::nullopt);
    void Clear();
    // Copy both map sessions and parameters for a later restore.
    MultiMapState Snapshot() const;
    void Restore(const MultiMapState& state);

    MultiMapFrame IntegrateCamera(ImageView<float> depth, const PinholeCamera& camera,
        const RigidTransform& pose, std::optional<TimestampMs> time_ms = std::nullopt);
    MultiMapFrame IntegrateLidar(ImageView<float> ranges, const Lidar& lidar,
        const RigidTransform& pose, std::optional<TimestampMs> time_ms = std::nullopt);
    MultiMapFrame IntegratePointcloud(const Pointcloud& points, const Lidar& lidar,
        const RigidTransform& start_pose, const std::optional<ScanMotion>& motion = std::nullopt,
        std::optional<TimestampMs> time_ms = std::nullopt);
    // Use a foreground mask to route depth measurements between maps. Supply calibration for both
    // cameras when their pixels are not aligned.
    MultiMapFrame IntegrateMaskedCamera(ImageView<float> depth, const PinholeCamera& camera,
        const RigidTransform& pose, ImageView<std::uint8_t> foreground_mask);
    MultiMapFrame IntegrateMaskedCamera(ImageView<float> depth, const PinholeCamera& depth_camera,
        const RigidTransform& pose, ImageView<std::uint8_t> foreground_mask,
        const PinholeCamera& mask_camera, const RigidTransform& mask_from_depth);
    // Derive the foreground mask from the supplied image rectangles before integration.
    MultiMapFrame IntegrateCameraBoxes(ImageView<float> depth, const PinholeCamera& camera,
        const RigidTransform& pose, const std::vector<ImageBox>& boxes);
    AppearanceResult IntegrateColor(
        ImageView<Rgb8> image, const PinholeCamera& camera, const RigidTransform& pose);
    AppearanceResult IntegrateColor(ImageView<Rgb8> image, const PinholeCamera& camera,
        const RigidTransform& pose, ImageView<std::uint8_t> foreground_mask);
    // Preserved behavior: color boxes are ignored; this integrates the full frame.
    AppearanceResult IntegrateColor(ImageView<Rgb8> image, const PinholeCamera& camera,
        const RigidTransform& pose, const std::vector<ImageBox>& boxes);
    MultiMapDistance UpdateDistance(const std::optional<Plane>& ground = std::nullopt);
    MeshUpdate UpdateMesh();

    MapSession& GetBackground() noexcept;
    const MapSession& GetBackground() const noexcept;
    MapSession& GetForeground() noexcept;
    const MapSession& GetForeground() const noexcept;
    const DynamicsFrame& GetLastDynamics() const noexcept;
    const std::vector<std::uint8_t>& GetLastCleanedMask() const noexcept;
    const DepthSplit& GetLastDepthSplit() const noexcept;
    const MultiMapFrame& GetLastFrame() const noexcept;
    const MultiMapDistance& GetLastDistance() const noexcept;

private:
    bool Human() const noexcept;
    std::vector<std::uint8_t> PrepareMask(ImageView<std::uint8_t> image) const;
    MappingMode mode_;
    DistanceMode distance_;
    MultiMapParams settings_;
    MapSession background_, foreground_;
    DynamicsFrame dynamics_;
    std::vector<std::uint8_t> mask_;
    DepthSplit split_;
    MultiMapFrame frame_;
    MultiMapDistance distance_result_;
};

}  // namespace spacemit_mapping

#endif  // MULTI_SESSION_H
