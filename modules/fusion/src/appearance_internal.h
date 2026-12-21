// SPDX-License-Identifier: Apache-2.0
/**
 * @file appearance_internal.h
 * @brief Share visibility tests and candidate selection for color fusion.
 */

#ifndef APPEARANCE_INTERNAL_H
#define APPEARANCE_INTERNAL_H

#include "spacemit_mapping/fusion/appearance.h"

namespace spacemit_mapping::detail
{

TracedDepth TraceSurface(const TsdfLayer& geometry, const PinholeCamera& camera,
    const RigidTransform& pose, const AppearanceParams& params);
std::vector<Index3D> AppearanceCandidates(const TsdfLayer& geometry, ImageView<float> depth,
    const PinholeCamera& camera, const RigidTransform& pose, const AppearanceParams& params,
    int depth_factor, bool select_by_projection);

}  // namespace spacemit_mapping::detail

#endif  // APPEARANCE_INTERNAL_H
