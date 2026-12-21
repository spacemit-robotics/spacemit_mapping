// SPDX-License-Identifier: Apache-2.0
/**
 * @file camera.cpp
 * @brief Project and unproject pixels using pinhole camera intrinsics.
 */

#include "spacemit_mapping/geometry/camera.h"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace spacemit_mapping
{

Pixel2f PixelCenter(Pixel2i pixel)
{
    return {static_cast<float>(pixel.u) + 0.5F, static_cast<float>(pixel.v) + 0.5F};
}

Pixel2i PixelIndex(Pixel2f pixel)
{
    const auto coordinate = [](float value)
    {
        const double floor = std::floor(static_cast<double>(value));
        if (!std::isfinite(floor) || floor < std::numeric_limits<int>::min() ||
            floor > std::numeric_limits<int>::max())
            throw std::invalid_argument("Pixel coordinate cannot be represented as an integer");
        return static_cast<int>(floor);
    };
    return {coordinate(pixel.u), coordinate(pixel.v)};
}

PinholeCamera::PinholeCamera(int width, int height, float fx, float fy, float cx, float cy)
    : width_(width), height_(height), fx_(fx), fy_(fy), cx_(cx), cy_(cy)
{
    if (width <= 0 || height <= 0 || !(fx > 0) || !(fy > 0) || !std::isfinite(fx) ||
        !std::isfinite(fy) || !std::isfinite(cx) || !std::isfinite(cy))
        throw std::invalid_argument(
            "Camera requires finite intrinsics and positive dimensions/focal lengths");
}

bool PinholeCamera::Project(
    const Vector3f& point, Pixel2f* pixel, bool check_viewport, float minimum_z) const
{
    if (!(minimum_z >= 0) || !std::isfinite(minimum_z))
        throw std::invalid_argument("Minimum camera depth must be finite and nonnegative");
    if (!pixel || !std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z) ||
        !(point.z > 0) || point.z < minimum_z)
        return false;
    const Pixel2f projected{fx_ * point.x / point.z + cx_, fy_ * point.y / point.z + cy_};
    if (!std::isfinite(projected.u) || !std::isfinite(projected.v))
        return false;
    if (check_viewport &&
        (projected.u < 0 || projected.v < 0 || projected.u >= width_ || projected.v >= height_))
        return false;
    *pixel = projected;
    return true;
}

bool PinholeCamera::Project(
    const Vector3f& point, Pixel2i* pixel, bool check_viewport, float minimum_z) const
{
    Pixel2f continuous;
    if (!pixel || !Project(point, &continuous, check_viewport, minimum_z))
        return false;
    // Unbounded projection can exceed integer coordinates while remaining finite.
    try
    {
        *pixel = PixelIndex(continuous);
    }
    catch (const std::invalid_argument&)
    {
        return false;
    }
    return true;
}

Vector3f PinholeCamera::Unproject(Pixel2f pixel, float depth) const
{
    return {(pixel.u - cx_) * (1.0F / fx_) * depth, (pixel.v - cy_) * (1.0F / fy_) * depth, depth};
}

Vector3f PinholeCamera::Unproject(Pixel2i pixel, float depth) const
{
    return Unproject(PixelCenter(pixel), depth);
}

}  // namespace spacemit_mapping
