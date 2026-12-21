// SPDX-License-Identifier: Apache-2.0
/**
 * @file frame_workspace.cpp
 * @brief Reuse per-frame projection buffers and ray traversal state.
 */

// Camera and LiDAR projection workspaces shared by the volumetric integrators.
#include "frame_workspace.h"

namespace spacemit_mapping::detail
{
namespace
{

constexpr auto kEmptyKey = std::numeric_limits<std::uint64_t>::max();

bool FastCoordinate(std::int32_t value)
{
    return value >= -1048576 && value < 1048576;
}

}  // namespace

void ValidateFrame(std::size_t width, std::size_t height, ImageView<float> depth,
    const RigidTransform& pose, ImageView<std::uint8_t> mask)
{
    if (depth.GetWidth() != width || depth.GetHeight() != height ||
        (!mask.IsEmpty() && (mask.GetWidth() != width || mask.GetHeight() != height)))
        throw std::invalid_argument("Sensor, depth and active-mask dimensions must agree");
    ValidatePose(pose);
}

void ValidatePose(const RigidTransform& pose)
{
    for (float value : pose.rotation)
        if (!std::isfinite(value))
            throw std::invalid_argument("Frame rotation must be finite");
    if (!std::isfinite(pose.translation.x) || !std::isfinite(pose.translation.y) ||
        !std::isfinite(pose.translation.z))
        throw std::invalid_argument("Frame translation must be finite");
}

void ValidateSampling(float maximum, std::uint32_t subsampling)
{
    if (!(maximum > 0) || !std::isfinite(maximum) || !subsampling ||
        subsampling > std::numeric_limits<int>::max())
        throw std::invalid_argument("Invalid integration distance or ray subsampling");
}

std::uint64_t OrderedBlockKeys::Key(Index3D index)
{
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(index.x) & 0x1fffffU)) |
        (static_cast<std::uint64_t>(static_cast<std::uint32_t>(index.y) & 0x1fffffU) << 21U) |
        (static_cast<std::uint64_t>(static_cast<std::uint32_t>(index.z) & 0x1fffffU) << 42U);
}

std::size_t OrderedBlockKeys::Hash(std::uint64_t value)
{
    value ^= value >> 30U;
    value *= 0xbf58476d1ce4e5b9ULL;
    value ^= value >> 27U;
    value *= 0x94d049bb133111ebULL;
    return static_cast<std::size_t>(value ^ (value >> 31U));
}

void OrderedBlockKeys::Reset()
{
    if (table_.empty())
        table_.resize(256);
    std::fill(table_.begin(), table_.end(), kEmptyKey);
    indices_.clear();
}

void OrderedBlockKeys::Grow()
{
    if (table_.size() > table_.max_size() / 2)
        throw std::length_error("Candidate table exhausted");
    table_.assign(table_.size() * 2, kEmptyKey);
    for (Index3D index : indices_)
    {
        const auto value = Key(index);
        auto slot = Hash(value) & (table_.size() - 1);
        while (table_[slot] != kEmptyKey)
            slot = (slot + 1) & (table_.size() - 1);
        table_[slot] = value;
    }
}

bool OrderedBlockKeys::Add(Index3D index)
{
    if (!FastCoordinate(index.x) || !FastCoordinate(index.y) || !FastCoordinate(index.z))
        return false;
    if ((indices_.size() + 1) * 2 > table_.size())
        Grow();
    const auto value = Key(index);
    auto slot = Hash(value) & (table_.size() - 1);
    while (table_[slot] != kEmptyKey && table_[slot] != value)
        slot = (slot + 1) & (table_.size() - 1);
    if (table_[slot] == kEmptyKey)
    {
        indices_.push_back(index);
        table_[slot] = value;
    }
    return true;
}

void CameraRays::Prepare(const PinholeCamera& camera)
{
    if (camera_ && camera_->GetWidth() == camera.GetWidth() &&
        camera_->GetHeight() == camera.GetHeight() && camera_->GetFx() == camera.GetFx() &&
        camera_->GetFy() == camera.GetFy() && camera_->GetCx() == camera.GetCx() &&
        camera_->GetCy() == camera.GetCy())
        return;
    x_.resize(camera.GetWidth());
    y_.resize(camera.GetHeight());
    const float inverse_x = 1.0F / camera.GetFx(), inverse_y = 1.0F / camera.GetFy();
    for (int u = 0; u < camera.GetWidth(); ++u)
        x_[u] = (static_cast<float>(u) + 0.5F - camera.GetCx()) * inverse_x;
    for (int v = 0; v < camera.GetHeight(); ++v)
        y_[v] = (static_cast<float>(v) + 0.5F - camera.GetCy()) * inverse_y;
    camera_ = camera;
}

bool OutsideCamera(Index3D index, float block_size, const RigidTransform& transform,
    const PinholeCamera& camera, float maximum)
{
    bool behind = true, far = true, left = true, right = true, above = true, below = true;
    const Vector3f base{index.x * block_size, index.y * block_size, index.z * block_size};
    for (int corner = 0; corner < 8; ++corner)
    {
        const auto p = TransformPoint(transform,
            {base.x + (corner & 1 ? block_size : 0), base.y + (corner & 2 ? block_size : 0),
                base.z + (corner & 4 ? block_size : 0)});
        behind &= p.z <= 0;
        far &= p.z > maximum;
        left &= camera.GetFx() * p.x + (camera.GetCx() + 1) * p.z < 0;
        right &= camera.GetFx() * p.x + (camera.GetCx() - camera.GetWidth()) * p.z > 0;
        above &= camera.GetFy() * p.y + (camera.GetCy() + 1) * p.z < 0;
        below &= camera.GetFy() * p.y + (camera.GetCy() - camera.GetHeight()) * p.z > 0;
    }
    return behind || far || left || right || above || below;
}

Index3D ScaledBlockIndex(Vector3f position, float inverse_size)
{
    const auto coordinate = [inverse_size](float value)
    {
        const double floor = std::floor(static_cast<double>(value * inverse_size));
        if (!std::isfinite(floor) || floor < std::numeric_limits<std::int32_t>::min() ||
            floor > std::numeric_limits<std::int32_t>::max())
            throw std::out_of_range("Sample lies outside the block grid");
        return static_cast<std::int32_t>(floor);
    };
    return {coordinate(position.x), coordinate(position.y), coordinate(position.z)};
}

std::size_t FrameScratch::ProjectCameraBlock(Index3D block, float size, ImageView<float> depth,
    const PinholeCamera& camera_model, const RigidTransform& transform, float maximum,
    ImageView<std::uint8_t> mask, bool require_measurement)
{
    projected.fill(0);
    active.fill(0);
    surface.fill(0);
    std::size_t candidates = 0;
    // Each axis has only eight distinct voxel centers. Keep the reference rounding
    // and projection order: inverse-square weights depend on the exact camera Z.
    std::array<Vector3f, kVoxelsPerSide> centers;
    for (int i = 0; i < kVoxelsPerSide; ++i)
        centers[i] = VoxelCenter(block, {i, i, i}, size);
    const auto& rotation = transform.rotation;
    const auto& translation = transform.translation;
    for (int i = 0; i < kVoxelsPerBlock; ++i)
    {
        const float x = centers[i / (kVoxelsPerSide * kVoxelsPerSide)].x;
        const float y = centers[i / kVoxelsPerSide % kVoxelsPerSide].y;
        const float z = centers[i % kVoxelsPerSide].z;
        const float camera_z = rotation[6] * x + rotation[7] * y + rotation[8] * z + translation.z;
        if (!(camera_z > 0 && camera_z <= maximum))
            continue;
        const float camera_x = rotation[0] * x + rotation[1] * y + rotation[2] * z + translation.x;
        const float camera_y = rotation[3] * x + rotation[4] * y + rotation[5] * z + translation.y;
        const float u = camera_model.GetFx() * camera_x / camera_z + camera_model.GetCx();
        const float v = camera_model.GetFy() * camera_y / camera_z + camera_model.GetCy();
        // The bounded projection rejects non-finite values and negative subpixels
        // before conversion. Truncation then agrees with floor for every valid pixel.
        if (!(u >= 0 && u < camera_model.GetWidth() && v >= 0 && v < camera_model.GetHeight()))
            continue;
        const int column = static_cast<int>(u);
        const int row = static_cast<int>(v);
        const bool enabled = mask.IsEmpty() || mask.GetData()[row * mask.GetRowStride() + column];
#ifdef SPACEMIT_MAPPING_PRODUCT_API_BUILD
        if (!enabled)
            continue;
#endif
        const float value = depth.GetData()[row * depth.GetRowStride() + column];
        const bool valid = std::isfinite(value) && value > 0;
        if (require_measurement && !valid)
            continue;
        pixels[i] = {column, row};
        surface[i] = valid ? value : 0;
        voxel[i] = camera_z;
        sdf[i] = valid ? value - camera_z : 0;
        projected[i] = 1;
        active[i] = enabled ? 1 : 0;
        ++candidates;
    }
    return candidates;
}

std::size_t FrameScratch::ProjectLidarBlock(Index3D block, float size, ImageView<float> ranges,
    const Lidar& lidar_model, const RigidTransform& transform, float maximum,
    ImageView<std::uint8_t> mask, bool occupancy_centers)
{
    projected.fill(0);
    active.fill(0);
    surface.fill(0);
    voxel.fill(0);
    std::size_t candidates = 0;
    const float block_size = size * 8;
    for (int i = 0; i < kVoxelsPerBlock; ++i)
    {
        const int x = i >> 6, y = (i >> 3) & 7, z = i & 7;
        Vector3f center;
        if (occupancy_centers)
        {
            const auto global = GlobalVoxelIndex(block, {x, y, z});
            center = {(global.x + 0.5F) * size, (global.y + 0.5F) * size, (global.z + 0.5F) * size};
        }
        else
            center = {block.x * block_size + (x + 0.5F) * size,
                block.y * block_size + (y + 0.5F) * size, block.z * block_size + (z + 0.5F) * size};
        const auto p = TransformPoint(transform, center);
        const float distance = lidar_model.Range(p);
        Pixel2f pixel;
        if (!(distance > 0) || distance > maximum || !lidar_model.Project(p, &pixel))
            continue;
        float measured = 0;
        if (!lidar_model.SampleRange(ranges, pixel, p, size, &measured, &pixels[i]))
            continue;
        surface[i] = measured;
        voxel[i] = distance;
        projected[i] = 1;
        active[i] = mask.IsEmpty() || mask.At(pixels[i].u, pixels[i].v) ? 1 : 0;
        ++candidates;
    }
    return candidates;
}

}  // namespace spacemit_mapping::detail
