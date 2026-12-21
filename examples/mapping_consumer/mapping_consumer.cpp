// SPDX-License-Identifier: Apache-2.0
/**
 * @file mapping_consumer.cpp
 * @brief Demonstrate map sessions, histories and frame integration.
 */

#include "spacemit_mapping/mapping/dynamics.h"
#include "spacemit_mapping/mapping/decay.h"
#include "spacemit_mapping/mapping/freespace.h"
#include "spacemit_mapping/mapping/masks.h"
#include "spacemit_mapping/mapping/session.h"
#include "spacemit_mapping/mapping/multi_session.h"
#include "spacemit_mapping/mapping/state.h"

#include <iostream>
#include <vector>

int main()
{
    using spacemit_mapping::CleanMask;
    using spacemit_mapping::DecayLayer;
    using spacemit_mapping::DetectDynamics;
    using spacemit_mapping::FreespaceLayer;
    using spacemit_mapping::FreespaceUpdater;
    using spacemit_mapping::MapKind;
    using spacemit_mapping::MappingMode;
    using spacemit_mapping::MapSession;
    using spacemit_mapping::MultiMapSession;
    using spacemit_mapping::PinholeCamera;
    using spacemit_mapping::TsdfLayer;
    TsdfLayer input(0.1F);
    auto& source = input.Allocate({0, 0, 1});
    source.weight.fill(1);
    source.distance_m.fill(1);
    FreespaceLayer history(0.1F);
    FreespaceUpdater update;
    update.Update(input, {{0, 0, 1}}, 1, history);
    update.Update(input, {{0, 0, 1}}, 1001, history);
    PinholeCamera camera(2, 2, 4, 4, 0, 0);
    const std::vector<float> depth(4, 1);
    const auto frame = DetectDynamics({depth.data(), depth.size(), 2, 2}, camera, {}, history);
    const auto mask = CleanMask({frame.mask.data(), frame.mask.size(), 2, 2}, 4);
    const auto decay = DecayLayer(input);
    MapSession session(0.1F, MapKind::kTsdfWithHistory);
    session.IntegrateCamera({depth.data(), depth.size(), 2, 2}, camera, {});
    session.UpdateFreespace(1001);
    const auto field = session.UpdateDistance();
    session.UpdateMesh();
    const auto mesh_blocks = session.GetMesh().Size();
    const auto session_decay = session.Decay();
    const auto erased = session.EraseBlocks(session.AllBlockIndices());
    MultiMapSession combined(0.1F, MappingMode::kStaticTsdf);
    const auto combined_frame =
        combined.IntegrateCamera({depth.data(), depth.size(), 2, 2}, camera, {});
    const auto saved = combined.Snapshot();
    combined.Clear();
    combined.Restore(saved);
    std::cout << "dynamic_points=" << frame.points.size() << " cleaned_pixels=" << mask.size()
                << " history_time_ms=" << update.GetLastUpdateTime()
                << " decay_candidates=" << decay.candidate_blocks.size() << '\n';
    return frame.points.size() == 4 && mask[0] == 255 && decay.candidate_blocks.size() == 1 &&
            field.stats.sites > 0 && mesh_blocks > 0 && !session_decay.candidate_blocks.empty() &&
            !erased.empty() && session.GetTsdf().Size() == 0 &&
            session.GetDistanceField().GetLayer().Size() == 0 &&
            !combined_frame.background.updated_blocks.empty() &&
            combined.GetBackground().GetTsdf().Size() > 0
        ? 0
        : 1;
}
