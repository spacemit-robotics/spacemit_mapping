// SPDX-License-Identifier: Apache-2.0
/**
 * @file lidar.cpp
 * @brief Convert between lidar range samples, rays and angular image coordinates.
 */

#include "spacemit_mapping/geometry/lidar.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace spacemit_mapping
{
namespace
{

constexpr float kPi = 3.14159265358979323846F;

bool IsFinite(Vector3f point)
{
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

void ValidateLimit(float value)
{
    if (!(value >= 0) || !std::isfinite(value))
        throw std::invalid_argument("Interpolation limit must be finite and nonnegative");
}

}  // namespace

Lidar::Lidar(int width, int height, float minimum, float fov)
    : Lidar(width, height, minimum, fov / 2.0F, fov / 2.0F)
{
}

Lidar::Lidar(int width, int height, float minimum, float below, float above)
    : width_(width), height_(height), minimum_range_(minimum),
        minimum_range_squared_(minimum * minimum), below_(below > 0 ? -below : below), above_(above)
{
    if (width <= 0 || width % 2 != 0 || height < 2 || !(minimum > 0) || !std::isfinite(minimum) ||
        !(below_ < 0) || !std::isfinite(below_) || !(above > 0) || !std::isfinite(above) ||
        !std::isfinite(above - below_) ||
        static_cast<std::size_t>(height) >
            std::numeric_limits<std::size_t>::max() / static_cast<std::size_t>(width))
        throw std::invalid_argument("Invalid LiDAR dimensions, range or vertical angles");
    vertical_fov_ = above_ - below_;
    elevation_step_ = vertical_fov_ / static_cast<float>(height - 1);
    azimuth_step_ = 2.0F * kPi / static_cast<float>(width);
    elevation_scale_ = 1.0F / elevation_step_;
    azimuth_scale_ = 1.0F / azimuth_step_;
    start_polar_ = kPi / 2.0F - (above_ + elevation_step_ / 2.0F);
    start_azimuth_ = -kPi - azimuth_step_ / 2.0F;
}

std::size_t Lidar::Size() const noexcept
{
    return static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_);
}

bool Lidar::IsValidRange(Vector3f point) const
{
    return IsFinite(point) &&
        point.x * point.x + point.y * point.y + point.z * point.z >= minimum_range_squared_;
}

float Lidar::Range(Vector3f point) const
{
    return std::sqrt(point.x * point.x + point.y * point.y + point.z * point.z);
}

bool Lidar::Project(Vector3f point, Pixel2f* pixel, bool check_viewport) const
{
    if (!pixel || !IsValidRange(point))
        return false;
    const float depth = Range(point);
    const float polar = std::acos(point.z / depth);
    const float azimuth = std::atan2(point.y, point.x);
    Pixel2f result{
        (azimuth - start_azimuth_) * azimuth_scale_, (polar - start_polar_) * elevation_scale_};
    if (result.u >= width_)
        result.u -= static_cast<float>(width_);
    if (!std::isfinite(depth) || !std::isfinite(result.u) || !std::isfinite(result.v) ||
        (check_viewport && (result.v < 0 || result.v >= height_)))
        return false;
    *pixel = result;
    return true;
}

bool Lidar::Project(Vector3f point, Pixel2i* pixel, bool check_viewport) const
{
    Pixel2f result;
    if (!pixel || !Project(point, &result, check_viewport))
        return false;
    try
    {
        *pixel = PixelIndex(result);
    }
    catch (const std::invalid_argument&)
    {
        return false;
    }
    return true;
}

Vector3f Lidar::Ray(Pixel2f pixel) const
{
    const float polar = pixel.v * elevation_step_ + start_polar_;
    const float azimuth = pixel.u * azimuth_step_ + start_azimuth_;
    return {
        std::cos(azimuth) * std::sin(polar), std::sin(azimuth) * std::sin(polar), std::cos(polar)};
}

Vector3f Lidar::Ray(Pixel2i pixel) const
{
    return Ray(PixelCenter(pixel));
}

Vector3f Lidar::Unproject(Pixel2f pixel, float depth) const
{
    const Vector3f direction = Ray(pixel);
    return {direction.x * depth, direction.y * depth, direction.z * depth};
}

Vector3f Lidar::Unproject(Pixel2i pixel, float depth) const
{
    return Unproject(PixelCenter(pixel), depth);
}

void Lidar::SetLinearMaxDifferenceVox(float value)
{
    ValidateLimit(value);
    linear_limit_ = value;
}

void Lidar::SetNearestMaxOffRayVox(float value)
{
    ValidateLimit(value);
    nearest_limit_ = value;
}

bool Lidar::SampleRange(ImageView<float> image, Pixel2f pixel, Vector3f center, float size,
    float* depth, Pixel2i* closest) const
{
    if (image.GetWidth() != static_cast<std::size_t>(width_) ||
        image.GetHeight() != static_cast<std::size_t>(height_) || !depth || !(size > 0) ||
        !std::isfinite(size) || !IsFinite(center))
        throw std::invalid_argument("Invalid LiDAR image, output or voxel geometry");
    if (!std::isfinite(pixel.u) || !std::isfinite(pixel.v) || pixel.u < 0 || pixel.v < 0 ||
        pixel.u >= width_ || pixel.v >= height_)
        return false;
    const Pixel2i nearest = PixelIndex(pixel);
    const Pixel2f shifted{pixel.u - 0.5F, pixel.v - 0.5F};
    const Pixel2i low = PixelIndex(shifted);
    bool bilinear = low.u >= 0 && low.v >= 0 && low.u < width_ - 1 && low.v < height_ - 1;
    float value = 0;
    if (bilinear)
    {
        const float samples[] = {image.At(low.u, low.v), image.At(low.u, low.v + 1),
            image.At(low.u + 1, low.v), image.At(low.u + 1, low.v + 1)};
        for (float sample : samples)
            bilinear &= std::isfinite(sample) && sample > 1.0e-6F;
        if (bilinear)
        {
            const float x = shifted.u - static_cast<float>(low.u);
            const float y = shifted.v - static_cast<float>(low.v);
            const float dx = samples[2] - samples[0];
            value = samples[0] + x * dx + y * (samples[1] - samples[0]) +
                x * y * (samples[3] - samples[1] - dx);
            for (float sample : samples)
                if (std::abs(sample - value) > linear_limit_ * size)
                    bilinear = false;
        }
    }
    if (!bilinear)
    {
        value = image.At(nearest.u, nearest.v);
        const auto direction = Ray(nearest);
        const float along =
            center.x * direction.x + center.y * direction.y + center.z * direction.z;
        const float x = center.x - along * direction.x;
        const float y = center.y - along * direction.y;
        const float z = center.z - along * direction.z;
        const float limit = nearest_limit_ * size;
        if (x * x + y * y + z * z > limit * limit)
            return false;
    }
    *depth = value;
    if (closest)
        *closest = nearest;
    return true;
}

std::vector<float> RangeImageFromPointcloud(const Pointcloud& input, const RigidTransform& start,
    const Lidar& lidar, const std::optional<ScanMotion>& motion)
{
    if (motion && (!input.Timestamps() || motion->duration_ms <= 0))
        throw std::invalid_argument(
            "Motion compensation requires timestamps and positive duration");
    std::vector<float> result(lidar.Size(), std::numeric_limits<float>::max());
    for (std::size_t i = 0; i < input.Size(); ++i)
    {
        Vector3f point = input.Point(i);
        if (motion)
        {
            const auto timestamp = input.Timestamps()->at(i);
            if (timestamp < 0 || timestamp > motion->duration_ms)
                throw std::invalid_argument("Point timestamp is outside scan duration");
            const float alpha =
                static_cast<float>(timestamp) / static_cast<float>(motion->duration_ms);
            const auto pose = InterpolateTransform(start, motion->end_pose, alpha);
            point = InverseTransformPoint(start, TransformPoint(pose, point));
        }
        Pixel2i pixel;
        if (!lidar.Project(point, &pixel) || pixel.u < 0 || pixel.u >= lidar.GetWidth() ||
            pixel.v < 0 || pixel.v >= lidar.GetHeight())
            continue;
        auto& cell = result[static_cast<std::size_t>(pixel.v) * lidar.GetWidth() + pixel.u];
        cell = std::min(cell, lidar.Range(point));
    }
    for (float& cell : result)
        if (cell == std::numeric_limits<float>::max())
            cell = 0;
    return result;
}

}  // namespace spacemit_mapping
