// SPDX-License-Identifier: Apache-2.0
/**
 * @file bounding_shape.cpp
 * @brief Test points and voxel blocks against geometric bounds.
 */

#include "spacemit_mapping/geometry/bounding_shape.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace spacemit_mapping
{
namespace
{

bool IsFinite(Vector3f value)
{
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

float SquaredDistance(Vector3f a, Vector3f b)
{
    const float x = a.x - b.x, y = a.y - b.y, z = a.z - b.z;
    return x * x + y * y + z * z;
}

}  // namespace

BoundingShape::BoundingShape(BoundingSphere sphere) : shape_(sphere)
{
    if (!IsFinite(sphere.center) || !std::isfinite(sphere.radius) || sphere.radius < 0)
        throw std::invalid_argument("Sphere requires finite center and nonnegative finite radius");
}

BoundingShape::BoundingShape(AxisAlignedBox box) : shape_(box)
{
    if (!IsFinite(box.minimum) || !IsFinite(box.maximum) || box.minimum.x > box.maximum.x ||
        box.minimum.y > box.maximum.y || box.minimum.z > box.maximum.z)
        throw std::invalid_argument("Box requires ordered finite bounds");
}

bool BoundingShape::Contains(Vector3f point) const
{
    if (!IsFinite(point))
        return false;
    if (const auto* sphere = std::get_if<BoundingSphere>(&shape_))
        return SquaredDistance(point, sphere->center) <= sphere->radius * sphere->radius;
    const auto& box = std::get<AxisAlignedBox>(shape_);
    return point.x >= box.minimum.x && point.x <= box.maximum.x && point.y >= box.minimum.y &&
        point.y <= box.maximum.y && point.z >= box.minimum.z && point.z <= box.maximum.z;
}

bool BoundingShape::TouchesBlock(Index3D index, float size) const
{
    if (!(size > 0) || !std::isfinite(size))
        throw std::invalid_argument("Block size must be positive and finite");
    const Vector3f minimum{index.x * size, index.y * size, index.z * size};
    const Vector3f maximum{minimum.x + size, minimum.y + size, minimum.z + size};
    if (const auto* sphere = std::get_if<BoundingSphere>(&shape_))
    {
        const Vector3f closest{std::clamp(sphere->center.x, minimum.x, maximum.x),
            std::clamp(sphere->center.y, minimum.y, maximum.y),
            std::clamp(sphere->center.z, minimum.z, maximum.z)};
        return SquaredDistance(sphere->center, closest) <= sphere->radius * sphere->radius;
    }
    const auto& box = std::get<AxisAlignedBox>(shape_);
    return box.minimum.x <= maximum.x && box.maximum.x >= minimum.x && box.minimum.y <= maximum.y &&
        box.maximum.y >= minimum.y && box.minimum.z <= maximum.z && box.maximum.z >= minimum.z;
}

}  // namespace spacemit_mapping
