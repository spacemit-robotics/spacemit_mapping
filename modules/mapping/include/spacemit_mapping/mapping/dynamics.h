// SPDX-License-Identifier: Apache-2.0
/**
 * @file dynamics.h
 * @brief Classify dynamic depth observations against free-space history.
 */

#ifndef DYNAMICS_H
#define DYNAMICS_H

#include "spacemit_mapping/geometry/lidar.h"
#include "spacemit_mapping/map_storage/layer.h"

namespace spacemit_mapping
{

struct DynamicsFrame
{
    std::size_t width = 0, height = 0;
    std::vector<std::uint8_t> mask;
    std::vector<Rgb8> overlay;
    std::vector<Vector3f> points;
};

// Owns every result; input image and history are read only during this call.
DynamicsFrame DetectDynamics(ImageView<float> depth, const PinholeCamera& camera,
    const RigidTransform& layer_from_camera, const FreespaceLayer& history);
DynamicsFrame DetectDynamics(ImageView<float> ranges, const Lidar& lidar,
    const RigidTransform& layer_from_sensor, const FreespaceLayer& history);

}  // namespace spacemit_mapping

#endif  // DYNAMICS_H
