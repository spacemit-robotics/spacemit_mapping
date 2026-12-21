// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_lidar_pointcloud.cpp
 * @brief Verify lidar projections and point cloud conversions.
 */

#include "spacemit_mapping/geometry/lidar.h"
#include "geometry_test_checks.h"

#include <iostream>
#include <limits>

namespace
{

using spacemit_mapping::ImageView;
using spacemit_mapping::Lidar;
using spacemit_mapping::PinholeCamera;
using spacemit_mapping::Pixel2f;
using spacemit_mapping::Pixel2i;
using spacemit_mapping::Pointcloud;
using spacemit_mapping::PointcloudFromDepth;
using spacemit_mapping::RangeImageFromPointcloud;
using spacemit_mapping::ScanMotion;
using spacemit_mapping::TransformPointcloud;

void PointsAndDepth()
{
    Pointcloud cloud;
    cloud.AssignPoints({{5, 0, -1}, {5, 0, 1}});
    cloud.SetTimestamps({0, 10});
    auto copy = cloud;
    cloud.Point(0).x = -10;
    Near(copy.Point(0).x, 5);
    Require(copy.Timestamps()->at(1) == 10, "Pointcloud copy owns timestamps");
    Throws<std::logic_error>([&] { copy.Append({}); });
    Throws([&] { copy.SetTimestamps({1}); });
    Require(copy.Timestamps()->size() == copy.Size(), "Rejected timestamps leave state intact");
    copy.Resize(3);
    Require(copy.Timestamps()->size() == 3 && copy.Timestamps()->at(2) == 0,
        "Resize aligns timestamps");
    copy.AssignPoints({{1, 2, 3}});
    Require(copy.Timestamps()->size() == 1, "Point assignment aligns timestamps");
    const auto transformed = TransformPointcloud({}, copy);
    Require(!transformed.Timestamps() && transformed.Size() == copy.Size(),
        "Transform intentionally drops timestamps");
    copy.ClearTimestamps();
    copy.Append({});
    Require(copy.Size() == 2, "Timestamp-free append");
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float depth[] = {1, 0, 999, 999, nan, 2, 999, 999, -1, 5};
    const PinholeCamera camera(2, 3, 2, 2, 1, 1);
    const auto points = PointcloudFromDepth(ImageView<float>(depth, 10, 2, 3, 4), camera, 3);
    Require(points.Size() == 2, "Depth conversion skips invalid/far pixels and padding");
    Near(points.Point(0).x, -0.25F);
    Near(points.Point(0).y, -0.25F);
    Near(points.Point(1).x, 0.5F);
    Near(points.Point(1).y, 0.5F);
    Near(points.Point(1).z, 2);
    Throws([&] { PointcloudFromDepth({}, camera); });
    Throws([&] { PointcloudFromDepth(ImageView<float>(depth, 10, 2, 3, 4), camera, nan); });
}

void LidarGeometry()
{
    for (bool asymmetric : {false, true})
    {
        const Lidar lidar =
            asymmetric ? Lidar(360, 32, 0.1F, -0.3F, 0.1F) : Lidar(360, 32, 0.1F, 0.5F);
        for (int v : {0, 7, 15, 31})
            for (int u : {0, 1, 91, 180, 358, 359})
            {
                const auto point = lidar.Unproject(Pixel2i{u, v}, 4);
                Pixel2i pixel;
                Require(lidar.Project(point, &pixel) && pixel.u == u && pixel.v == v,
                    "LiDAR pixel centers round trip, including azimuth seam");
                Near(lidar.Range(point), 4);
            }
        Pixel2f untouched{123, 456};
        Require(!lidar.Project({0, 0, 0}, &untouched), "LiDAR rejects points below minimum range");
        Require(
            untouched.u == 123 && untouched.v == 456, "Rejected projection leaves output intact");
        Require(!lidar.Project({0, 0, 1}, &untouched), "LiDAR elevation viewport");
        Require(lidar.Project({0, 0, 1}, &untouched, false), "Unbounded LiDAR projection");
        Require(lidar.IsValidRange({0.1F, 0, 0}), "Minimum LiDAR range is inclusive");
    }
    Throws([] { Lidar(3, 2, 0.1F, 1); });
    Throws([] { Lidar(4, 1, 0.1F, 1); });
    Throws([] { Lidar(4, 2, 0.1F, std::numeric_limits<float>::infinity()); });
}

void Sampling()
{
    Lidar lidar(2, 2, 0.1F, 0.5F);
    lidar.SetLinearMaxDifferenceVox(100);
    float image[] = {2, 4, -999, 6, 8};
    const ImageView<float> view(image, 5, 2, 2, 3);
    const auto center = lidar.Unproject(Pixel2i{0, 0}, 5);
    float depth = -100;
    Pixel2i closest{-100, -100};
    Require(
        lidar.SampleRange(view, {1, 1}, center, 0.05F, &depth, &closest), "Bilinear range sample");
    Near(depth, 5);
    Require(closest.u == 1 && closest.v == 1, "Closest pixel follows floor image coordinates");
    image[1] = std::numeric_limits<float>::quiet_NaN();
    Require(lidar.SampleRange(view, {1, 1}, center, 0.05F, &depth),
        "Invalid bilinear neighbor falls back");
    Near(depth, 8);
    image[4] = 0;
    Require(lidar.SampleRange(view, {1, 1}, center, 0.05F, &depth), "Closest sample accepts zero");
    Near(depth, 0);
    image[4] = std::numeric_limits<float>::quiet_NaN();
    Require(lidar.SampleRange(view, {1, 1}, center, 0.05F, &depth) && std::isnan(depth),
        "Closest sample preserves NaN for downstream validity policy");
    depth = -100;
    closest = {-100, -100};
    Require(!lidar.SampleRange(view, {1, 1}, {1, 2, 3}, 0.001F, &depth, &closest),
        "Off-ray fallback rejected");
    Require(depth == -100 && closest.u == -100 && closest.v == -100,
        "Rejected sample leaves outputs intact");
    Require(!lidar.SampleRange(view, {-1, 0}, center, 0.05F, &depth), "Outside viewport rejected");
    Throws([&] { lidar.SampleRange({}, {1, 1}, center, 1, &depth); });
    Throws([&] { lidar.SetNearestMaxOffRayVox(-1); });
    // A depth discontinuity rejects bilinear and selects the nearest return.
    image[1] = 4;
    image[4] = 8;
    lidar.SetLinearMaxDifferenceVox(0);
    Require(lidar.SampleRange(view, {1, 1}, center, 0.05F, &depth), "Discontinuity fallback");
    Near(depth, 8);
}

void Motion()
{
    const Lidar lidar(360, 32, 0.1F, 0.5F);
    Pointcloud cloud;
    cloud.AssignPoints(
        {lidar.Unproject(Pixel2i{180, 15}, 4), lidar.Unproject(Pixel2i{180, 15}, 2)});
    const auto image = RangeImageFromPointcloud(cloud, {}, lidar);
    Near(image[15 * 360 + 180], 2);
    ScanMotion motion;
    motion.duration_ms = 10;
    motion.end_pose.translation = {0, 1, 0};
    Throws([&] { RangeImageFromPointcloud(cloud, {}, lidar, motion); });
    cloud.SetTimestamps({0, 10});
    const auto corrected = RangeImageFromPointcloud(cloud, {}, lidar, motion);
    std::size_t count = 0;
    for (float value : corrected)
        count += value > 0;
    Require(count == 2, "Scan-end translation separates two input returns");
    cloud.SetTimestamps({-1, 10});
    Throws([&] { RangeImageFromPointcloud(cloud, {}, lidar, motion); });
    cloud.SetTimestamps({0, 11});
    Throws([&] { RangeImageFromPointcloud(cloud, {}, lidar, motion); });
    motion.duration_ms = 0;
    Throws([&] { RangeImageFromPointcloud(cloud, {}, lidar, motion); });
    const auto empty = RangeImageFromPointcloud(Pointcloud{}, {}, lidar);
    for (float value : empty)
        Require(value == 0, "Empty scan yields zero range cells");
}

}  // namespace

int main()
{
    try
    {
        PointsAndDepth();
        LidarGeometry();
        Sampling();
        Motion();
        std::cout << "PASS LiDAR geometry, interpolation, point ownership and motion contracts\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
