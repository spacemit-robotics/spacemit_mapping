// SPDX-License-Identifier: Apache-2.0
/**
 * @file bounding_shape.h
 * @brief Test points and voxel blocks against geometric bounds.
 */

#ifndef BOUNDING_SHAPE_H
#define BOUNDING_SHAPE_H

#include "spacemit_mapping/core/types.h"

#include <variant>

namespace spacemit_mapping
{

struct BoundingSphere
{
    Vector3f center;
    float radius = 0;
};

struct AxisAlignedBox
{
    Vector3f minimum;
    Vector3f maximum;
};

class BoundingShape
{
public:
    explicit BoundingShape(BoundingSphere sphere);
    explicit BoundingShape(AxisAlignedBox box);
    bool Contains(Vector3f point) const;
    // Inclusive contact with a block's closed bounds, including shared faces.
    bool TouchesBlock(Index3D index, float block_size_m) const;

private:
    std::variant<BoundingSphere, AxisAlignedBox> shape_;
};

}  // namespace spacemit_mapping

#endif  // BOUNDING_SHAPE_H
