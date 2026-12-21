// SPDX-License-Identifier: Apache-2.0
/**
 * @file pointcloud.h
 * @brief Convert depth and range images to and from point clouds.
 */

#ifndef POINTCLOUD_H
#define POINTCLOUD_H

#include "spacemit_mapping/core/image_view.h"
#include "spacemit_mapping/geometry/camera.h"
#include "spacemit_mapping/geometry/rigid_transform.h"

#include <limits>
#include <optional>
#include <vector>

namespace spacemit_mapping
{

// Owning, contiguous points with optional one-to-one scan-relative timestamps.
// Copies own their data; resizing keeps timestamps aligned. Mutable point access
// cannot resize the arrays. File adapters belong to map_io.
class Pointcloud
{
public:
    explicit Pointcloud(std::size_t size = 0, bool with_timestamps = false);
    std::size_t Size() const noexcept;
    bool IsEmpty() const noexcept;
    Vector3f& Point(std::size_t i);
    const Vector3f& Point(std::size_t i) const;
    const std::vector<Vector3f>& GetPoints() const noexcept;
    const std::optional<std::vector<TimestampMs>>& Timestamps() const noexcept;
    void Resize(std::size_t size);
    void Reserve(std::size_t capacity);
    void Append(Vector3f point);
    void AssignPoints(const std::vector<Vector3f>& points);
    void SetTimestamps(const std::vector<TimestampMs>& timestamps);
    void ClearTimestamps() noexcept;

private:
    std::vector<Vector3f> points_;
    std::optional<std::vector<TimestampMs>> timestamps_;
};

// Deliberately returns points only; timestamps describe the input scan frame.
Pointcloud TransformPointcloud(const RigidTransform& transform, const Pointcloud& input);
// Row-major compact output; skip nonfinite/nonpositive depths and depths > maximum.
Pointcloud PointcloudFromDepth(ImageView<float> depth, const PinholeCamera& camera,
    float maximum_depth_m = std::numeric_limits<float>::infinity());

}  // namespace spacemit_mapping

#endif  // POINTCLOUD_H
