// SPDX-License-Identifier: Apache-2.0
/**
 * @file frame_workspace.h
 * @brief Reuse per-frame projection buffers and ray traversal state.
 */

#ifndef FRAME_WORKSPACE_H
#define FRAME_WORKSPACE_H

#include "spacemit_mapping/fusion/frames.h"
#include "spacemit_mapping/map_storage/grid.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <unordered_set>

namespace spacemit_mapping::detail
{

using BlockSet = std::unordered_set<Index3D, Index3DHash>;

void ValidatePose(const RigidTransform& pose);
void ValidateFrame(std::size_t width, std::size_t height, ImageView<float> depth,
    const RigidTransform& pose, ImageView<std::uint8_t> mask);
void ValidateSampling(float maximum, std::uint32_t subsampling);
bool OutsideCamera(Index3D index, float block_size, const RigidTransform& sensor_from_layer,
    const PinholeCamera& camera, float maximum);
Index3D ScaledBlockIndex(Vector3f position, float inverse_block_size);

// Stable first-encounter order is independent of hash table placement.
class OrderedBlockKeys
{
public:
    void Reset();
    bool Add(Index3D index);  // false only outside the signed 21-bit fast range

    const std::vector<Index3D>& GetIndices() const noexcept { return indices_; }

private:
    void Grow();
    static std::uint64_t Key(Index3D index);
    static std::size_t Hash(std::uint64_t key);
    std::vector<std::uint64_t> table_;
    std::vector<Index3D> indices_;
};

class CameraRays
{
public:
    void Prepare(const PinholeCamera& camera);

    float GetRayX(int u) const { return x_[u]; }

    float GetRayY(int v) const { return y_[v]; }

private:
    std::optional<PinholeCamera> camera_;
    std::vector<float> x_, y_;
};

template <class Visit>
void TraverseBlocks(Vector3f origin, Vector3f endpoint, float size, Visit&& visit)
{
    const float starts[] = {origin.x / size, origin.y / size, origin.z / size};
    const float ends[] = {endpoint.x / size, endpoint.y / size, endpoint.z / size};
    std::array<std::int32_t, 3> current{}, target{}, direction{};
    std::array<float, 3> next{}, step{};
    std::int64_t length = 0;
    for (int axis = 0; axis < 3; ++axis)
    {
        const auto checked = [](float value)
        {
            const double floor = std::floor(static_cast<double>(value));
            if (!std::isfinite(floor) || floor < std::numeric_limits<std::int32_t>::min() ||
                floor > std::numeric_limits<std::int32_t>::max())
                throw std::out_of_range("Ray endpoint lies outside the block grid");
            return static_cast<std::int32_t>(floor);
        };
        current[axis] = checked(starts[axis]);
        target[axis] = checked(ends[axis]);
        const float delta = ends[axis] - starts[axis];
        direction[axis] = delta > 0 ? 1 : (delta < 0 ? -1 : 0);
        if (direction[axis])
        {
            next[axis] = (static_cast<float>(std::max(direction[axis], 0)) -
                            (starts[axis] - static_cast<float>(current[axis]))) /
                delta;
            step[axis] = static_cast<float>(direction[axis]) / delta;
        }
        else
            next[axis] = step[axis] = std::numeric_limits<float>::infinity();
        length += std::abs(static_cast<std::int64_t>(target[axis]) - current[axis]);
    }
    for (std::int64_t i = 0; i <= length; ++i)
    {
        visit(Index3D{current[0], current[1], current[2]});
        if (i == length)
            break;
        int axis = 0;
        if (next[1] < next[axis])
            axis = 1;
        if (next[2] < next[axis])
            axis = 2;
        const auto advanced = static_cast<std::int64_t>(current[axis]) + direction[axis];
        if (advanced < std::numeric_limits<std::int32_t>::min() ||
            advanced > std::numeric_limits<std::int32_t>::max())
            throw std::out_of_range("Ray traversal overflows the block grid");
        current[axis] = static_cast<std::int32_t>(advanced);
        next[axis] += step[axis];
    }
}

template <class Visit>
void CameraBlocks(ImageView<float> depth, const PinholeCamera& camera, const RigidTransform& pose,
    const CameraRays& rays, float extension, float maximum, std::uint32_t subsampling,
    float block_size, Visit&& visit)
{
    const auto rows = static_cast<std::int64_t>(std::ceil(
        static_cast<float>(static_cast<std::int64_t>(camera.GetHeight()) + 1) / subsampling));
    const auto cols = static_cast<std::int64_t>(std::ceil(
        static_cast<float>(static_cast<std::int64_t>(camera.GetWidth()) + 1) / subsampling));
    for (std::int64_t row = 0; row < rows; ++row)
    {
        const int v = static_cast<int>(
            std::min(row * subsampling, static_cast<std::int64_t>(camera.GetHeight() - 1)));
        const float y = rays.GetRayY(v);
        for (std::int64_t col = 0; col < cols; ++col)
        {
            const int u = static_cast<int>(
                std::min(col * subsampling, static_cast<std::int64_t>(camera.GetWidth() - 1)));
            const float value = depth.At(u, v);
            if (!std::isfinite(value) || value <= 0)
                continue;
            const float x = rays.GetRayX(u);
            float z = value + extension;
            z = std::min(z, maximum / std::sqrt(x * x + y * y + 1.0F));
            const auto endpoint = TransformPoint(pose, {x * z, y * z, z});
            TraverseBlocks(pose.translation, endpoint, block_size, visit);
        }
    }
}

struct FrameScratch
{
    alignas(128) std::array<float, kVoxelsPerBlock> surface{}, voxel{}, sdf{};
    alignas(128) std::array<std::uint32_t, kVoxelsPerBlock> projected{}, active{};
    std::array<Pixel2i, kVoxelsPerBlock> pixels{};
    std::size_t ProjectCameraBlock(Index3D block, float size, ImageView<float> depth,
        const PinholeCamera& camera, const RigidTransform& sensor_from_layer, float maximum,
        ImageView<std::uint8_t> mask, bool require_measurement);
    std::size_t ProjectLidarBlock(Index3D block, float size, ImageView<float> ranges,
        const Lidar& lidar, const RigidTransform& sensor_from_layer, float maximum,
        ImageView<std::uint8_t> mask, bool occupancy_centers);
};

}  // namespace spacemit_mapping::detail

#endif  // FRAME_WORKSPACE_H
