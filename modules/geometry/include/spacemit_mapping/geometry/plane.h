// SPDX-License-Identifier: Apache-2.0
/**
 * @file plane.h
 * @brief Represent a normalized plane and evaluate signed distances and heights.
 */

#ifndef PLANE_H
#define PLANE_H

#include "spacemit_mapping/core/types.h"

namespace spacemit_mapping
{

// Keep trivial accessors inline for use inside per-voxel projection loops.
class Plane
{
public:
    Plane() = default;
    // Normalize the supplied normal; offset is already in metres and stays unchanged.
    Plane(Vector3f normal, float offset_m);
    Plane(Vector3f normal, Vector3f point_m);
    // Preserve saved coefficients; reject normals outside eight float epsilons of unit length.
    static Plane FromNormalized(Vector3f normal, float offset_m);

    const Vector3f& Normal() const noexcept { return normal_; }

    float Offset() const noexcept { return offset_; }

    float SignedDistance(Vector3f point_m) const;
    // A vertical plane has no unique height: IEEE division produces Inf/NaN.
    float HeightAtXy(float x_m, float y_m) const;

private:
    Vector3f normal_{1, 0, 0};
    float offset_ = 0;
};

}  // namespace spacemit_mapping

#endif  // PLANE_H
