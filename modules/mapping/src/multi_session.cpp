// SPDX-License-Identifier: Apache-2.0
/**
 * @file multi_session.cpp
 * @brief Coordinate foreground and background maps for masked observations.
 */

#include "spacemit_mapping/mapping/multi_session.h"
#include "spacemit_mapping/mapping/state.h"
#include "input_checks.h"

#include <algorithm>
#include <cmath>

namespace spacemit_mapping
{
namespace
{
MapKind BackgroundKind(MappingMode mode)
{
    switch (mode)
    {
    case MappingMode::kStaticTsdf:
    case MappingMode::kHumanTsdf:
        return MapKind::kTsdf;
    case MappingMode::kStaticOccupancy:
    case MappingMode::kHumanOccupancy:
        return MapKind::kOccupancy;
    case MappingMode::kDynamic:
        return MapKind::kTsdfWithHistory;
    }
    throw std::invalid_argument("Unsupported mapping mode");
}

MapKind ForegroundKind(MappingMode mode)
{
    switch (mode)
    {
    case MappingMode::kStaticTsdf:
    case MappingMode::kStaticOccupancy:
        return MapKind::kNone;
    case MappingMode::kDynamic:
    case MappingMode::kHumanTsdf:
    case MappingMode::kHumanOccupancy:
        return MapKind::kOccupancy;
    }
    throw std::invalid_argument("Unsupported mapping mode");
}

DistanceMode CheckedDistance(DistanceMode mode)
{
    if (mode != DistanceMode::kUnset && mode != DistanceMode::kVolume &&
        mode != DistanceMode::kSlice)
        throw std::invalid_argument("Unsupported multi-map distance preference");
    return mode;
}

template <class Pixel>
ImageView<Pixel> Image(const std::vector<Pixel>& data, std::size_t width, std::size_t height)
{
    return {data.data(), data.size(), width, height};
}
}  // namespace

MultiMapSession::MultiMapSession(
    float size, MappingMode mode, DistanceMode distance, std::size_t capacity)
    : mode_(mode), distance_(CheckedDistance(distance)),
        background_(size, BackgroundKind(mode), capacity),
        foreground_(size, ForegroundKind(mode), capacity)
{
}

bool MultiMapSession::Human() const noexcept
{
    return mode_ == MappingMode::kHumanTsdf || mode_ == MappingMode::kHumanOccupancy;
}

void MultiMapSession::SetParams(const MultiMapParams& params)
{
    if (!std::isfinite(params.box_proximity_m) || params.box_proximity_m < 0)
        throw std::invalid_argument("Detection proximity must be finite and nonnegative");
    settings_ = params;
}

void MultiMapSession::SetMapParams(
    const MapSessionParams& background, const std::optional<MapSessionParams>& foreground)
{
    background_.SetParams(background);
    if (foreground)
        foreground_.SetParams(*foreground);
}

std::vector<std::uint8_t> MultiMapSession::PrepareMask(ImageView<std::uint8_t> input) const
{
    if (settings_.clean_small_components)
        return CleanMask(input, settings_.minimum_mask_area);
    std::vector<std::uint8_t> output(input.GetWidth() * input.GetHeight());
    for (std::size_t y = 0; y < input.GetHeight(); ++y)
        std::copy_n(input.Row(y), input.GetWidth(), output.data() + y * input.GetWidth());
    return output;
}

MultiMapFrame MultiMapSession::IntegrateCamera(ImageView<float> depth, const PinholeCamera& camera,
    const RigidTransform& pose, std::optional<TimestampMs> time)
{
    if (mode_ != MappingMode::kDynamic)
    {
        frame_.background = background_.IntegrateCamera(depth, camera, pose);
        frame_.foreground = {};
        return frame_;
    }
    if (!time)
        throw std::invalid_argument("Dynamic mapping requires an update timestamp");
    dynamics_ = DetectDynamics(depth, camera, pose, background_.GetFreespace());
    frame_.background = background_.IntegrateCamera(depth, camera, pose);
    mask_ = PrepareMask(Image(dynamics_.mask, dynamics_.width, dynamics_.height));
    frame_.foreground = foreground_.IntegrateCamera(
        depth, camera, pose, {}, Image(mask_, depth.GetWidth(), depth.GetHeight()));
    background_.UpdateFreespace(*time, depth, camera, pose);
    return frame_;
}

MultiMapFrame MultiMapSession::IntegrateLidar(ImageView<float> ranges, const Lidar& lidar,
    const RigidTransform& pose, std::optional<TimestampMs> time)
{
    if (mode_ != MappingMode::kDynamic)
    {
        frame_.background = background_.IntegrateLidar(ranges, lidar, pose);
        frame_.foreground = {};
        return frame_;
    }
    if (!time)
        throw std::invalid_argument("Dynamic mapping requires an update timestamp");
    dynamics_ = DetectDynamics(ranges, lidar, pose, background_.GetFreespace());
    frame_.background = background_.IntegrateLidar(ranges, lidar, pose);
    mask_ = PrepareMask(Image(dynamics_.mask, dynamics_.width, dynamics_.height));
    frame_.foreground = foreground_.IntegrateLidar(
        ranges, lidar, pose, Image(mask_, ranges.GetWidth(), ranges.GetHeight()));
    background_.UpdateFreespace(*time, ranges, lidar, pose);
    return frame_;
}

MultiMapFrame MultiMapSession::IntegratePointcloud(const Pointcloud& points, const Lidar& lidar,
    const RigidTransform& pose, const std::optional<ScanMotion>& motion,
    std::optional<TimestampMs> time)
{
    const auto ranges = RangeImageFromPointcloud(points, pose, lidar, motion);
    return IntegrateLidar(Image(ranges, lidar.GetWidth(), lidar.GetHeight()), lidar, pose, time);
}

MultiMapFrame MultiMapSession::IntegrateMaskedCamera(ImageView<float> depth,
    const PinholeCamera& camera, const RigidTransform& pose, ImageView<std::uint8_t> mask)
{
    return IntegrateMaskedCamera(depth, camera, pose, mask, camera, {});
}

MultiMapFrame MultiMapSession::IntegrateMaskedCamera(ImageView<float> depth,
    const PinholeCamera& camera, const RigidTransform& pose, ImageView<std::uint8_t> mask,
    const PinholeCamera& mask_camera, const RigidTransform& mask_from_depth)
{
    if (!Human())
        throw std::logic_error("Explicit foreground depth masks require a human mapping mode");
    mapping_detail::CheckImage(mask, mask_camera.GetWidth(), mask_camera.GetHeight());
    mask_ = PrepareMask(mask);
    split_ = SplitDepth(depth, camera, Image(mask_, mask.GetWidth(), mask.GetHeight()), mask_camera,
        mask_from_depth);
    frame_.background = background_.IntegrateCamera(
        Image(split_.background, split_.width, split_.height), camera, pose);
    frame_.foreground =
        foreground_.IntegrateCameraInBlocks(Image(split_.foreground, split_.width, split_.height),
            camera, pose, background_.GetLastViewBlocks());
    return frame_;
}

MultiMapFrame MultiMapSession::IntegrateCameraBoxes(ImageView<float> depth,
    const PinholeCamera& camera, const RigidTransform& pose, const std::vector<ImageBox>& boxes)
{
    if (!Human())
        throw std::logic_error("Depth detection boxes require a human mapping mode");
    const auto mask = MaskFromBoxes(depth, boxes, settings_.box_proximity_m);
    return IntegrateMaskedCamera(
        depth, camera, pose, Image(mask, depth.GetWidth(), depth.GetHeight()));
}

AppearanceResult MultiMapSession::IntegrateColor(
    ImageView<Rgb8> rgb, const PinholeCamera& camera, const RigidTransform& pose)
{
    return background_.IntegrateColor(rgb, camera, pose);
}

AppearanceResult MultiMapSession::IntegrateColor(ImageView<Rgb8> rgb, const PinholeCamera& camera,
    const RigidTransform& pose, ImageView<std::uint8_t> mask)
{
    if (!Human())
        throw std::logic_error("Explicit foreground color masks require a human mapping mode");
    if (mode_ == MappingMode::kHumanOccupancy)
        return {};
    mapping_detail::CheckImage(mask, camera.GetWidth(), camera.GetHeight());
    mask_ = PrepareMask(mask);
    std::vector<std::uint8_t> inverse(mask_.size());
    std::transform(mask_.begin(), mask_.end(), inverse.begin(),
        [](std::uint8_t v) { return v == 0 ? 255 : 0; });
    auto result = background_.IntegrateColor(
        rgb, camera, pose, Image(inverse, mask.GetWidth(), mask.GetHeight()));
    foreground_.IntegrateColor(rgb, camera, pose, Image(mask_, mask.GetWidth(), mask.GetHeight()));
    return result;
}

AppearanceResult MultiMapSession::IntegrateColor(ImageView<Rgb8> rgb, const PinholeCamera& camera,
    const RigidTransform& pose, const std::vector<ImageBox>&)
{
    return IntegrateColor(rgb, camera, pose);
}

MultiMapDistance MultiMapSession::UpdateDistance(const std::optional<Plane>& ground)
{
    const auto update = [&](MapSession& map) -> DistanceUpdate
    {
        if (map.GetKind() == MapKind::kNone || distance_ == DistanceMode::kUnset)
            return {};
        return distance_ == DistanceMode::kVolume ? map.UpdateDistance()
                                                    : map.UpdateSlice(false, ground);
    };
    distance_result_.background = update(background_);
    distance_result_.foreground = update(foreground_);
    return distance_result_;
}

MeshUpdate MultiMapSession::UpdateMesh()
{
    return background_.UpdateMesh();
}

void MultiMapSession::Clear()
{
    background_.Clear();
    foreground_.Clear();
    dynamics_ = {};
    mask_.clear();
    split_ = {};
    frame_ = {};
    distance_result_ = {};
}

MultiMapState MultiMapSession::Snapshot() const
{
    return {mode_, distance_, settings_, background_.Snapshot(), foreground_.Snapshot()};
}

void MultiMapSession::Restore(const MultiMapState& data)
{
    if (data.mode != mode_ || data.distance != distance_)
        throw std::invalid_argument("Multi-map state mode or distance preference differs");
    MultiMapSession replacement(
        background_.GetVoxelSize(), mode_, distance_, background_.GetPendingCapacity());
    if (foreground_.GetPendingCapacity() != background_.GetPendingCapacity())
        replacement.foreground_ = MapSession(
            background_.GetVoxelSize(), ForegroundKind(mode_), foreground_.GetPendingCapacity());
    replacement.SetParams(data.params);
    replacement.background_.Restore(data.background);
    replacement.foreground_.Restore(data.foreground);
    *this = std::move(replacement);
}

MappingMode MultiMapSession::GetMode() const noexcept
{
    return mode_;
}

DistanceMode MultiMapSession::GetDistancePreference() const noexcept
{
    return distance_;
}

const MultiMapParams& MultiMapSession::GetParams() const noexcept
{
    return settings_;
}

MapSession& MultiMapSession::GetBackground() noexcept
{
    return background_;
}

const MapSession& MultiMapSession::GetBackground() const noexcept
{
    return background_;
}

MapSession& MultiMapSession::GetForeground() noexcept
{
    return foreground_;
}

const MapSession& MultiMapSession::GetForeground() const noexcept
{
    return foreground_;
}

const DynamicsFrame& MultiMapSession::GetLastDynamics() const noexcept
{
    return dynamics_;
}

const std::vector<std::uint8_t>& MultiMapSession::GetLastCleanedMask() const noexcept
{
    return mask_;
}

const DepthSplit& MultiMapSession::GetLastDepthSplit() const noexcept
{
    return split_;
}

const MultiMapFrame& MultiMapSession::GetLastFrame() const noexcept
{
    return frame_;
}

const MultiMapDistance& MultiMapSession::GetLastDistance() const noexcept
{
    return distance_result_;
}

}  // namespace spacemit_mapping
