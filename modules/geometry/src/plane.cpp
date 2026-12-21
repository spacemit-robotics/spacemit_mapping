// SPDX-License-Identifier: Apache-2.0
/**
 * @file plane.cpp
 * @brief Represent a normalized plane and evaluate signed distances and heights.
 */

#include "spacemit_mapping/geometry/plane.h"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace spacemit_mapping
{
namespace
{

Vector3f UnitNormal(Vector3f normal)
{
    const float length = std::sqrt(normal.x * normal.x + normal.y * normal.y + normal.z * normal.z);
    if (!(length > 0) || !std::isfinite(length))
        throw std::invalid_argument("Plane normal must be finite and nonzero");
    return {normal.x / length, normal.y / length, normal.z / length};
}

}  // namespace

Plane::Plane(Vector3f normal, float offset_m) : normal_(UnitNormal(normal)), offset_(offset_m)
{
    if (!std::isfinite(offset_m))
        throw std::invalid_argument("Plane offset must be finite");
}

Plane::Plane(Vector3f normal, Vector3f point_m) : normal_(UnitNormal(normal))
{
    if (!std::isfinite(point_m.x) || !std::isfinite(point_m.y) || !std::isfinite(point_m.z))
        throw std::invalid_argument("Plane point must be finite");
    offset_ = -(normal_.x * point_m.x + normal_.y * point_m.y + normal_.z * point_m.z);
}

Plane Plane::FromNormalized(Vector3f normal, float offset_m)
{
    const double squared =
        double(normal.x) * normal.x + double(normal.y) * normal.y + double(normal.z) * normal.z;
    if (!std::isfinite(squared) ||
        std::abs(squared - 1.0) > 8 * std::numeric_limits<float>::epsilon() ||
        !std::isfinite(offset_m))
        throw std::invalid_argument("Saved plane requires a finite unit normal and finite offset");
    Plane result;
    result.normal_ = normal;
    result.offset_ = offset_m;
    return result;
}

float Plane::SignedDistance(Vector3f point_m) const
{
    return normal_.x * point_m.x + normal_.y * point_m.y + normal_.z * point_m.z + offset_;
}

float Plane::HeightAtXy(float x_m, float y_m) const
{
    return -(normal_.x * x_m + normal_.y * y_m + offset_) / normal_.z;
}

}  // namespace spacemit_mapping
