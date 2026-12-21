// SPDX-License-Identifier: Apache-2.0
/**
 * @file rigid_transform.h
 * @brief Compose, invert and interpolate rigid poses.
 */

#ifndef RIGID_TRANSFORM_H
#define RIGID_TRANSFORM_H

#include "spacemit_mapping/core/types.h"

#include <array>

namespace spacemit_mapping
{

// p_out = rotation * p_in + translation. Rotation is row-major, orthonormal,
// and right-handed. Translation uses metres. Default construction is identity.
struct RigidTransform
{
    std::array<float, 9> rotation{1, 0, 0, 0, 1, 0, 0, 0, 1};
    Vector3f translation{};
};

Vector3f TransformPoint(const RigidTransform& transform, const Vector3f& point);
Vector3f InverseTransformPoint(const RigidTransform& transform, const Vector3f& point);
RigidTransform InverseRigid(const RigidTransform& transform);
RigidTransform Compose(const RigidTransform& out_from_mid, const RigidTransform& mid_from_in);
// Shortest quaternion arc and linear translation. Alpha must be finite in [0,1].
RigidTransform InterpolateTransform(
    const RigidTransform& begin, const RigidTransform& end, float alpha);

}  // namespace spacemit_mapping

#endif  // RIGID_TRANSFORM_H
