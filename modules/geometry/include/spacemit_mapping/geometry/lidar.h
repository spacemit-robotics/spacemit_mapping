// SPDX-License-Identifier: Apache-2.0
/**
 * @file lidar.h
 * @brief Convert between lidar range samples, rays and angular image coordinates.
 */

#ifndef LIDAR_H
#define LIDAR_H

#include "spacemit_mapping/geometry/pointcloud.h"

namespace spacemit_mapping
{

// Keep trivial accessors inline for use inside per-voxel projection loops.
class Lidar
{
public:
    Lidar(int azimuth_divisions, int elevation_divisions, float minimum_range_m,
        float vertical_fov_rad);
    Lidar(int azimuth_divisions, int elevation_divisions, float minimum_range_m,
        float angle_below_zero_rad, float angle_above_zero_rad);

    int GetWidth() const noexcept { return width_; }

    int GetHeight() const noexcept { return height_; }

    std::size_t Size() const noexcept;

    float GetMinimumRange() const noexcept { return minimum_range_; }

    float GetVerticalFov() const noexcept { return vertical_fov_; }

    float GetStartPolarAngle() const noexcept { return start_polar_; }

    float AngleBelowZero() const noexcept { return below_; }

    float AngleAboveZero() const noexcept { return above_; }

    bool IsValidRange(Vector3f point) const;
    float Range(Vector3f point) const;
    bool Project(Vector3f point, Pixel2f* pixel, bool check_viewport = true) const;
    bool Project(Vector3f point, Pixel2i* pixel, bool check_viewport = true) const;
    Vector3f Ray(Pixel2f pixel) const;
    Vector3f Ray(Pixel2i pixel) const;
    Vector3f Unproject(Pixel2f pixel, float range_m) const;
    Vector3f Unproject(Pixel2i pixel, float range_m) const;

    float LinearMaxDifferenceVox() const noexcept { return linear_limit_; }

    float NearestMaxOffRayVox() const noexcept { return nearest_limit_; }

    void SetLinearMaxDifferenceVox(float value);
    void SetNearestMaxOffRayVox(float value);
    // Bilinear then closest-pixel fallback. A successful fallback can yield NaN/0.
    // Failure leaves both outputs unchanged; malformed input throws.
    bool SampleRange(ImageView<float> image, Pixel2f pixel, Vector3f voxel_center,
        float voxel_size_m, float* depth, Pixel2i* closest = nullptr) const;

private:
    int width_, height_;
    float minimum_range_, minimum_range_squared_, below_, above_, vertical_fov_;
    float elevation_step_, azimuth_step_, elevation_scale_, azimuth_scale_;
    float start_polar_, start_azimuth_;
    float linear_limit_ = 2;
    float nearest_limit_ = 0.5F;
};

struct ScanMotion
{
    RigidTransform end_pose;
    TimestampMs duration_ms = 0;
};

// Ranges are in the scan-start frame. Nearest return wins; empty cells are zero.
// Motion compensation requires per-point timestamps in [0,duration_ms].
std::vector<float> RangeImageFromPointcloud(const Pointcloud& input,
    const RigidTransform& start_pose, const Lidar& lidar,
    const std::optional<ScanMotion>& motion = std::nullopt);

}  // namespace spacemit_mapping

#endif  // LIDAR_H
