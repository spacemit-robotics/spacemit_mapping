// SPDX-License-Identifier: Apache-2.0
/**
 * @file geometry_consumer.cpp
 * @brief Demonstrate camera projection and plane geometry.
 */

#include "spacemit_mapping/geometry/lidar.h"
#include "spacemit_mapping/geometry/plane.h"

#include <algorithm>
#include <cmath>
#include <iostream>

int main()
{
    using spacemit_mapping::ImageView;
    using spacemit_mapping::Lidar;
    using spacemit_mapping::PinholeCamera;
    using spacemit_mapping::Plane;
    using spacemit_mapping::PointcloudFromDepth;
    using spacemit_mapping::RangeImageFromPointcloud;
    const PinholeCamera camera(2, 2, 2, 2, 1, 1);
    const float image[] = {1, 1, 1, 1};
    const auto cloud = PointcloudFromDepth(ImageView<float>(image, 4, 2, 2), camera);
    const Plane plane({0, 0, 2}, -1);
    const Lidar lidar(32, 4, 0.1F, 3.0F);
    const auto ranges = RangeImageFromPointcloud(cloud, {}, lidar);
    const bool valid = cloud.Size() == 4 &&
        std::abs(plane.SignedDistance(cloud.Point(0))) < 1.0e-6F && ranges.size() == 128 &&
        std::count_if(ranges.begin(), ranges.end(), [](float value) { return value > 0; }) > 0;
    std::cout << "spacemit_mapping geometry: points=" << cloud.Size()
                << " range_cells=" << ranges.size() << '\n';
    return valid ? 0 : 1;
}
