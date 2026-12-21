// SPDX-License-Identifier: Apache-2.0
/**
 * @file freespace.h
 * @brief Track cell occupancy history to identify persistent free space.
 */

#ifndef FREESPACE_H
#define FREESPACE_H

#include "spacemit_mapping/mapping/views.h"
#include "spacemit_mapping/map_storage/layer.h"

namespace spacemit_mapping
{

struct FreespaceParams
{
    float occupancy_distance_m = 0.15F;
    TimestampMs maximum_unobserved_interval_ms = 200;
    TimestampMs minimum_free_interval_ms = 1000;
    TimestampMs minimum_occupied_reset_ms = 2000;
    bool check_neighborhood = true;
    bool initialize_free = false;
};

using VoxelUpdateMask = std::array<std::uint8_t, kVoxelsPerBlock>;

// The output block is written only after a complete successful state step.
void UpdateFreespaceBlock(const TsdfBlock& input, TimestampMs previous_update_ms,
    TimestampMs current_update_ms, const FreespaceParams& params, FreespaceBlock& output,
    const VoxelUpdateMask* mask = nullptr);

class FreespaceUpdater
{
public:
    explicit FreespaceUpdater(FreespaceParams params = {});
    const FreespaceParams& GetParams() const noexcept;
    void SetParams(FreespaceParams params);
    TimestampMs GetLastUpdateTime() const noexcept;
    void ResetClock() noexcept;
    void RestoreClock(TimestampMs time_ms);
    std::vector<Index3D> Update(const TsdfLayer& input, const std::vector<Index3D>& indices,
        TimestampMs time_ms, FreespaceLayer& output);
    std::vector<Index3D> Update(const TsdfLayer& input, const std::vector<Index3D>& indices,
        TimestampMs time_ms, FreespaceLayer& output, const CameraMapView& view);
    std::vector<Index3D> Update(const TsdfLayer& input, const std::vector<Index3D>& indices,
        TimestampMs time_ms, FreespaceLayer& output, const LidarMapView& view);

private:
    std::vector<Index3D> Apply(const TsdfLayer&, const std::vector<Index3D>&, TimestampMs,
        FreespaceLayer&, const CameraMapView*, const LidarMapView*);
    FreespaceParams params_;
    TimestampMs last_update_ms_ = 0;
};

}  // namespace spacemit_mapping

#endif  // FREESPACE_H
