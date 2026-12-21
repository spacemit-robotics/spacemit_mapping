// SPDX-License-Identifier: Apache-2.0
/**
 * @file views.h
 * @brief Carry camera and lidar observations used for visibility and decay.
 */

#ifndef VIEWS_H
#define VIEWS_H

#include "spacemit_mapping/geometry/lidar.h"

#include <optional>

namespace spacemit_mapping
{

// Calibration/pose values are owned; image storage is borrowed for the call.
struct CameraMapView
{
    ImageView<float> depth;
    PinholeCamera camera;
    RigidTransform layer_from_camera;
    std::optional<float> maximum_distance_m;
    std::optional<float> truncation_m;
};

struct LidarMapView
{
    ImageView<float> ranges;
    Lidar lidar;
    RigidTransform layer_from_sensor;
    std::optional<float> maximum_distance_m;
    std::optional<float> truncation_m;
};

}  // namespace spacemit_mapping

#endif  // VIEWS_H
