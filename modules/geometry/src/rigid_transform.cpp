// SPDX-License-Identifier: Apache-2.0
/**
 * @file rigid_transform.cpp
 * @brief Compose, invert and interpolate rigid poses.
 */

#include "spacemit_mapping/geometry/rigid_transform.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace spacemit_mapping
{
namespace
{

using Quaternion = std::array<float, 4>;  // w, x, y, z

Quaternion RotationToQuaternion(const std::array<float, 9>& matrix)
{
    const float trace = matrix[0] + matrix[4] + matrix[8];
    Quaternion result{};
    if (trace > 0)
    {
        const float scale = std::sqrt(trace + 1.0F) * 2.0F;
        result[0] = 0.25F * scale;
        for (int i = 0; i < 3; ++i)
        {
            const int j = (i + 1) % 3, k = (i + 2) % 3;
            result[i + 1] = (matrix[3 * k + j] - matrix[3 * j + k]) / scale;
        }
    }
    else
    {
        const int i =
            matrix[0] > matrix[4] && matrix[0] > matrix[8] ? 0 : (matrix[4] > matrix[8] ? 1 : 2);
        const int j = (i + 1) % 3, k = (i + 2) % 3;
        const int first_other = i == 0 ? 1 : 0;
        const int second_other = i == 2 ? 1 : 2;
        const float scale =
            std::sqrt(1.0F + matrix[3 * i + i] - matrix[3 * first_other + first_other] -
                matrix[3 * second_other + second_other]) *
            2.0F;
        result[0] = (matrix[3 * k + j] - matrix[3 * j + k]) / scale;
        result[i + 1] = 0.25F * scale;
        result[j + 1] = (matrix[3 * i + j] + matrix[3 * j + i]) / scale;
        result[k + 1] = (matrix[3 * i + k] + matrix[3 * k + i]) / scale;
    }
    return result;
}

}  // namespace

Vector3f TransformPoint(const RigidTransform& transform, const Vector3f& point)
{
    const auto& r = transform.rotation;
    const auto& t = transform.translation;
    return {r[0] * point.x + r[1] * point.y + r[2] * point.z + t.x,
        r[3] * point.x + r[4] * point.y + r[5] * point.z + t.y,
        r[6] * point.x + r[7] * point.y + r[8] * point.z + t.z};
}

Vector3f InverseTransformPoint(const RigidTransform& transform, const Vector3f& point)
{
    const auto& r = transform.rotation;
    const Vector3f delta{point.x - transform.translation.x, point.y - transform.translation.y,
        point.z - transform.translation.z};
    return {r[0] * delta.x + r[3] * delta.y + r[6] * delta.z,
        r[1] * delta.x + r[4] * delta.y + r[7] * delta.z,
        r[2] * delta.x + r[5] * delta.y + r[8] * delta.z};
}

RigidTransform InverseRigid(const RigidTransform& transform)
{
    RigidTransform result;
    for (int row = 0; row < 3; ++row)
        for (int col = 0; col < 3; ++col)
            result.rotation[3 * row + col] = transform.rotation[3 * col + row];
    const auto t = TransformPoint(result, transform.translation);
    result.translation = {-t.x, -t.y, -t.z};
    return result;
}

RigidTransform Compose(const RigidTransform& a, const RigidTransform& b)
{
    RigidTransform result;
    for (int row = 0; row < 3; ++row)
        for (int col = 0; col < 3; ++col)
            result.rotation[3 * row + col] = a.rotation[3 * row] * b.rotation[col] +
                a.rotation[3 * row + 1] * b.rotation[3 + col] +
                a.rotation[3 * row + 2] * b.rotation[6 + col];
    result.translation = TransformPoint(a, b.translation);
    return result;
}

RigidTransform InterpolateTransform(
    const RigidTransform& begin, const RigidTransform& end, float alpha)
{
    if (!(alpha >= 0 && alpha <= 1))
        throw std::invalid_argument("Pose interpolation requires alpha in [0,1]");
    const Quaternion a = RotationToQuaternion(begin.rotation);
    Quaternion b = RotationToQuaternion(end.rotation);
    float dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    if (dot < 0)
    {
        for (float& value : b)
            value = -value;
        dot = -dot;
    }
    float begin_weight = 1.0F - alpha, end_weight = alpha;
    if (dot < 0.9995F)
    {
        const float theta = std::acos(std::clamp(dot, -1.0F, 1.0F));
        const float inverse_sin = 1.0F / std::sin(theta);
        begin_weight = std::sin((1.0F - alpha) * theta) * inverse_sin;
        end_weight = std::sin(alpha * theta) * inverse_sin;
    }
    Quaternion q{};
    for (int i = 0; i < 4; ++i)
        q[i] = begin_weight * a[i] + end_weight * b[i];
    const float inverse_length =
        1.0F / std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    for (float& value : q)
        value *= inverse_length;
    const float w = q[0], x = q[1], y = q[2], z = q[3];
    RigidTransform result;
    result.rotation = {1.0F - 2.0F * (y * y + z * z), 2.0F * (x * y - z * w),
        2.0F * (x * z + y * w), 2.0F * (x * y + z * w), 1.0F - 2.0F * (x * x + z * z),
        2.0F * (y * z - x * w), 2.0F * (x * z - y * w), 2.0F * (y * z + x * w),
        1.0F - 2.0F * (x * x + y * y)};
    const auto& t0 = begin.translation;
    const auto& t1 = end.translation;
    result.translation = {(1.0F - alpha) * t0.x + alpha * t1.x,
        (1.0F - alpha) * t0.y + alpha * t1.y, (1.0F - alpha) * t0.z + alpha * t1.z};
    return result;
}

}  // namespace spacemit_mapping
