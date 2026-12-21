// SPDX-License-Identifier: Apache-2.0
/**
 * @file pointcloud.cpp
 * @brief Convert depth and range images to and from point clouds.
 */

#include "spacemit_mapping/geometry/pointcloud.h"

#include <cmath>
#include <stdexcept>

namespace spacemit_mapping
{

Pointcloud::Pointcloud(std::size_t size, bool with_timestamps) : points_(size)
{
    if (with_timestamps)
        timestamps_.emplace(size);
}

void Pointcloud::Reserve(std::size_t capacity)
{
    points_.reserve(capacity);
    if (timestamps_)
        timestamps_->reserve(capacity);
}

void Pointcloud::Resize(std::size_t size)
{
    // Reserve both allocations before changing either size.
    Reserve(size);
    points_.resize(size);
    if (timestamps_)
        timestamps_->resize(size);
}

void Pointcloud::Append(Vector3f point)
{
    if (timestamps_)
        throw std::logic_error("Append requires a pointcloud without timestamps");
    points_.push_back(point);
}

void Pointcloud::AssignPoints(const std::vector<Vector3f>& points)
{
    Reserve(points.size());
    points_ = points;
    if (timestamps_)
        timestamps_->resize(points.size());
}

void Pointcloud::SetTimestamps(const std::vector<TimestampMs>& timestamps)
{
    if (timestamps.size() != Size())
        throw std::invalid_argument("Point and timestamp counts must agree");
    timestamps_ = timestamps;
}

Pointcloud TransformPointcloud(const RigidTransform& transform, const Pointcloud& input)
{
    Pointcloud result(input.Size());
    for (std::size_t i = 0; i < input.Size(); ++i)
        result.Point(i) = TransformPoint(transform, input.Point(i));
    return result;
}

Pointcloud PointcloudFromDepth(ImageView<float> depth, const PinholeCamera& camera, float maximum)
{
    if (depth.GetWidth() != static_cast<std::size_t>(camera.GetWidth()) ||
        depth.GetHeight() != static_cast<std::size_t>(camera.GetHeight()) || !(maximum > 0))
        throw std::invalid_argument("Depth dimensions and positive maximum must match the camera");
    Pointcloud result;
    for (int v = 0; v < camera.GetHeight(); ++v)
        for (int u = 0; u < camera.GetWidth(); ++u)
        {
            const float value = depth.At(u, v);
            if (std::isfinite(value) && value > 0 && value <= maximum)
                result.Append(camera.Unproject(Pixel2i{u, v}, value));
        }
    return result;
}

std::size_t Pointcloud::Size() const noexcept
{
    return points_.size();
}

bool Pointcloud::IsEmpty() const noexcept
{
    return points_.empty();
}

Vector3f& Pointcloud::Point(std::size_t i)
{
    return points_.at(i);
}

const Vector3f& Pointcloud::Point(std::size_t i) const
{
    return points_.at(i);
}

const std::vector<Vector3f>& Pointcloud::GetPoints() const noexcept
{
    return points_;
}

const std::optional<std::vector<TimestampMs>>& Pointcloud::Timestamps() const noexcept
{
    return timestamps_;
}

void Pointcloud::ClearTimestamps() noexcept
{
    timestamps_.reset();
}

}  // namespace spacemit_mapping
