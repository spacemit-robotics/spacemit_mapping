// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_geometry.cpp
 * @brief Verify pose, camera, plane and bounding shape operations.
 */

#include "spacemit_mapping/geometry/bounding_shape.h"
#include "spacemit_mapping/geometry/camera.h"
#include "spacemit_mapping/geometry/plane.h"
#include "spacemit_mapping/geometry/rigid_transform.h"
#include "geometry_test_checks.h"

#include <iostream>
#include <limits>

namespace
{

using spacemit_mapping::AxisAlignedBox;
using spacemit_mapping::BoundingShape;
using spacemit_mapping::BoundingSphere;
using spacemit_mapping::Compose;
using spacemit_mapping::InterpolateTransform;
using spacemit_mapping::InverseRigid;
using spacemit_mapping::InverseTransformPoint;
using spacemit_mapping::PinholeCamera;
using spacemit_mapping::Pixel2f;
using spacemit_mapping::Pixel2i;
using spacemit_mapping::PixelIndex;
using spacemit_mapping::Plane;
using spacemit_mapping::RigidTransform;
using spacemit_mapping::TransformPoint;
using spacemit_mapping::Vector3f;
constexpr float kPi = 3.14159265358979323846F;

void NearPoint(Vector3f actual, Vector3f expected)
{
    Near(actual.x, expected.x);
    Near(actual.y, expected.y);
    Near(actual.z, expected.z);
}

RigidTransform RotationZ(float angle)
{
    RigidTransform transform;
    transform.rotation = {
        std::cos(angle), -std::sin(angle), 0, std::sin(angle), std::cos(angle), 0, 0, 0, 1};
    return transform;
}

void Transforms()
{
    RigidTransform a = RotationZ(kPi / 2);
    a.translation = {2, -3, 4};
    const Vector3f p{1, 2, -3};
    NearPoint(TransformPoint(a, p), {0, -2, 1});
    NearPoint(InverseTransformPoint(a, TransformPoint(a, p)), p);
    NearPoint(TransformPoint(InverseRigid(a), TransformPoint(a, p)), p);
    const auto b = RotationZ(0.3F);
    NearPoint(TransformPoint(Compose(a, b), p), TransformPoint(a, TransformPoint(b, p)));
    const auto half = InterpolateTransform({}, a, 0.5F);
    NearPoint(half.translation, {1, -1.5F, 2});
    const float h = std::sqrt(0.5F);
    NearPoint(TransformPoint(half, {1, 0, 0}), {1 + h, -1.5F + h, 2});
    const auto wrapped =
        InterpolateTransform(RotationZ(170 * kPi / 180), RotationZ(-170 * kPi / 180), 0.5F);
    NearPoint(TransformPoint(wrapped, {1, 0, 0}), {-1, 0, 0});
    const auto small = InterpolateTransform({}, RotationZ(0.0004F), 0.5F);
    NearPoint(TransformPoint(small, {1, 0, 0}), {1, 0.0002F, 0});
    // Exercise all three largest-diagonal quaternion branches at half turns.
    for (int axis = 0; axis < 3; ++axis)
    {
        RigidTransform end;
        end.rotation = {-1, 0, 0, 0, -1, 0, 0, 0, -1};
        end.rotation[axis * 3 + axis] = 1;
        const auto mid = InterpolateTransform({}, end, 0.5F);
        const auto restored = Compose(mid, mid);
        for (int i = 0; i < 9; ++i)
            Near(restored.rotation[i], end.rotation[i]);
        for (float alpha : {0.0F, 1.0F})
        {
            const auto endpoint = InterpolateTransform({}, end, alpha);
            for (int i = 0; i < 9; ++i)
                Near(endpoint.rotation[i],
                    alpha == 0 ? RigidTransform{}.rotation[i] : end.rotation[i]);
        }
    }
    Throws([&] { InterpolateTransform({}, a, -0.01F); });
    Throws([&] { InterpolateTransform({}, a, 1.01F); });
    Throws([&] { InterpolateTransform({}, a, std::numeric_limits<float>::quiet_NaN()); });
}

void Cameras()
{
    const PinholeCamera camera(20, 10, 7.3F, 8.1F, 9.4F, 4.1F);
    for (int v : {0, 3, 9})
        for (int u : {0, 8, 19})
            for (float depth : {0.01F, 1.0F, 20.0F})
            {
                const auto point = camera.Unproject(Pixel2i{u, v}, depth);
                Pixel2f pixel;
                Require(camera.Project(point, &pixel), "Camera ray must project inside viewport");
                Near(pixel.u, u + 0.5F);
                Near(pixel.v, v + 0.5F);
                Near(point.z, depth);
                Pixel2i index;
                Require(camera.Project(point, &index) && index.u == u && index.v == v,
                    "Camera pixel centers round trip");
            }
    Require(PixelIndex({-0.001F, -1.001F}).u == -1 && PixelIndex({-0.001F, -1.001F}).v == -2,
        "Negative pixels use mathematical floor");
    Pixel2f sentinel{123, 456};
    for (Vector3f point : {Vector3f{0, 0, 0}, {0, 0, -1}, {1000, 0, 1},
            {std::numeric_limits<float>::quiet_NaN(), 0, 1}})
    {
        Require(!camera.Project(point, &sentinel), "Invalid camera projection must fail");
        Require(sentinel.u == 123 && sentinel.v == 456, "Failed projection preserves output");
    }
    const auto boundary = camera.Unproject(Pixel2f{20, 2}, 1);
    Require(!camera.Project(boundary, &sentinel), "Right viewport edge is exclusive");
    Require(camera.Project(boundary, &sentinel, false), "Unbounded camera projection is available");
    const PinholeCamera centered(2, 2, 1, 1, 1, 1);
    Require(centered.Project({0, 0, 0.0001F}, &sentinel, true, 0.0001F), "Near limit is inclusive");
    Require(!centered.Project({0, 0, 0.00009F}, &sentinel, true, 0.0001F), "Near clipping");
    Throws([] { PinholeCamera(0, 2, 1, 1, 0, 0); });
    Throws([] { PinholeCamera(2, 2, -1, 1, 0, 0); });
    Throws([] { PixelIndex({std::numeric_limits<float>::infinity(), 0}); });
    Throws([] { PixelIndex({2147483648.0F, 0}); });
}

void PlanesAndBounds()
{
    const Plane plane({0, 0, 2}, -3.0F);
    Near(plane.HeightAtXy(1, 2), 3);  // Offset is not divided by the original normal length.
    Near(plane.SignedDistance({1, 2, 4}), 1);
    const Plane tilted({-1, 0, 1}, Vector3f{0, 0, 2});
    Near(tilted.HeightAtXy(3, 5), 5);
    Near(tilted.SignedDistance({3, 0, 5}), 0);
    Require(!std::isfinite(Plane().HeightAtXy(1, 0)), "Vertical plane has no unique finite height");
    Throws([] { Plane({0, 0, 0}, 1); });
    Throws([] { Plane({0, 0, 1}, std::numeric_limits<float>::infinity()); });
    const BoundingShape sphere(BoundingSphere{{-1, 0, 0}, 1});
    Require(sphere.Contains({0, 0, 0}) && !sphere.Contains({0.001F, 0, 0}),
        "Inclusive sphere boundary");
    Require(sphere.TouchesBlock({0, 0, 0}, 1), "Sphere can touch a block face");
    Require(!sphere.TouchesBlock({1, 0, 0}, 1), "Separated sphere and block");
    const BoundingShape box(AxisAlignedBox{{-2, -1, -1}, {-1, 1, 1}});
    Require(box.Contains({-1, 1, 1}) && box.TouchesBlock({-1, 0, 0}, 1),
        "Box includes shared boundary");
    Require(!box.TouchesBlock({0, 0, 0}, 1), "Separated box and block");
    Throws([] { BoundingShape(BoundingSphere{{}, -1}); });
    Throws([] { BoundingShape(AxisAlignedBox{{1, 0, 0}, {0, 0, 0}}); });
    Throws([&] { sphere.TouchesBlock({}, 0); });
}

}  // namespace

int main()
{
    try
    {
        Transforms();
        Cameras();
        PlanesAndBounds();
        std::cout << "PASS transform, camera, plane and inclusive bounds contracts\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
