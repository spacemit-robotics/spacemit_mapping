// SPDX-License-Identifier: Apache-2.0
/**
 * @file field.h
 * @brief Maintain volumetric and horizontal Euclidean distance fields.
 */

#ifndef FIELD_H
#define FIELD_H

#include "spacemit_mapping/geometry/plane.h"
#include "spacemit_mapping/map_storage/layer.h"

#include <optional>

namespace spacemit_mapping
{

enum class UnknownSpace
{
    kUnknown,
    kFree,
    kOccupied
};

struct DistanceFieldParams
{
    float maximum_distance_m = 2;
    float minimum_tsdf_weight = 1.0e-4F;
    float maximum_site_distance_vox = 1;
    float truncation_vox = 4;
    float occupied_probability = 0.5F;
    bool negative_band_sites = false;
    UnknownSpace unknown = UnknownSpace::kUnknown;
    Backend backend = Backend::kAuto;
};

struct HeightBand
{
    float minimum_m = 0, maximum_m = 1, output_m = 1;
};

struct PlaneBand
{
    Plane ground;
    float height_above_m = 0, thickness_m = 0.1F, output_m = 1;
};

struct DistanceFieldStats
{
    std::size_t input_blocks = 0, allocated_blocks = 0, site_blocks = 0, sites = 0;
    std::size_t cleared_voxels = 0, propagated_blocks = 0;
    std::size_t clearing_seed_blocks = 0, clearing_candidate_blocks = 0;
    std::size_t invalidated_site_voxels = 0, propagation_seed_blocks = 0;
};

struct DistanceUpdate
{
    DistanceFieldStats stats;
    std::vector<Index3D> updated_blocks;  // owning, first notification order
};

struct DistanceFieldState
{
    float voxel_size_m = 0;
    DistanceFieldParams params;
    std::optional<float> slice_output_m;
    std::vector<BlockUpdate<EsdfBlock>> volume, slice;
};

// Report whether this build includes the vector distance kernels.
bool IsDistanceFieldRvvCompiled() noexcept;

// Owns its 3D and slice layers. Sources are borrowed only during the call.
// Calls and direct layer mutation require caller synchronization.
class DistanceField
{
public:
    // Create empty volume and slice layers. Use the same positive voxel resolution as the source.
    explicit DistanceField(float voxel_size_m, DistanceFieldParams params = {});
    const DistanceFieldParams& GetParams() const noexcept;
    void SetParams(const DistanceFieldParams& params);
    float GetVoxelSize() const noexcept;
    EsdfLayer& GetLayer() noexcept;
    const EsdfLayer& GetLayer() const noexcept;
    EsdfLayer& GetSliceLayer() noexcept;
    const EsdfLayer& GetSliceLayer() const noexcept;
    void Clear() noexcept;
    DistanceFieldState Snapshot() const;
    // Validates into temporary owned layers; failure leaves this field intact.
    void Restore(const DistanceFieldState& state);

    // Recompute the affected volume and return changed block indices with work counters. Include
    // removed indices so that dependent distances can be cleared.
    DistanceUpdate Update(const TsdfLayer& input, const std::vector<Index3D>& indices,
        const FreespaceLayer* freespace = nullptr);
    DistanceUpdate Update(const OccupancyLayer& input, const std::vector<Index3D>& indices);
    // Use every resident source block as input. Supply deletion indices through Update.
    DistanceUpdate UpdateAll(const TsdfLayer& input, const FreespaceLayer* freespace = nullptr);
    DistanceUpdate UpdateAll(const OccupancyLayer& input);
    // Project the selected height or ground-relative band onto the output plane. Return changes
    // to the slice layer.
    DistanceUpdate UpdateSlice(const TsdfLayer& input, const std::vector<Index3D>& indices,
        HeightBand band, const FreespaceLayer* freespace = nullptr);
    DistanceUpdate UpdateSlice(const TsdfLayer& input, const std::vector<Index3D>& indices,
        const PlaneBand& band, const FreespaceLayer* freespace = nullptr);
    DistanceUpdate UpdateSlice(
        const OccupancyLayer& input, const std::vector<Index3D>& indices, HeightBand band);
    DistanceUpdate UpdateSlice(
        const OccupancyLayer& input, const std::vector<Index3D>& indices, const PlaneBand& band);
    // Update the slice using all resident source blocks.
    DistanceUpdate UpdateSliceAll(
        const TsdfLayer& input, HeightBand band, const FreespaceLayer* freespace = nullptr);
    DistanceUpdate UpdateSliceAll(
        const TsdfLayer& input, const PlaneBand& band, const FreespaceLayer* freespace = nullptr);
    DistanceUpdate UpdateSliceAll(const OccupancyLayer& input, HeightBand band);
    DistanceUpdate UpdateSliceAll(const OccupancyLayer& input, const PlaneBand& band);

    // Query the containing voxel, without interpolation. False leaves output intact.
    bool DistanceAt(Vector3f position_m, float* signed_distance_m) const;
    bool SliceDistanceAt(float x_m, float y_m, float* signed_distance_m) const;

private:
    EsdfLayer layer_, slice_;
    DistanceFieldParams params_;
    float maximum_squared_vox_ = 0;
    std::optional<float> slice_output_m_;
};

}  // namespace spacemit_mapping

#endif  // FIELD_H
