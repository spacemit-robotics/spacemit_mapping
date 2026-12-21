// SPDX-License-Identifier: Apache-2.0
/**
 * @file field.cpp
 * @brief Maintain volumetric and horizontal Euclidean distance fields.
 */

#include "field_internal.h"

#include <algorithm>
#include <set>

namespace spacemit_mapping
{

bool IsDistanceFieldRvvCompiled() noexcept
{
    return SPACEMIT_MAPPING_DISTANCE_RVV != 0;
}

namespace detail
{

float ValidateParams(float size, const DistanceFieldParams& p)
{
    for (float value : {size, p.maximum_distance_m, p.minimum_tsdf_weight,
            p.maximum_site_distance_vox, p.truncation_vox, p.occupied_probability})
        if (!std::isfinite(value))
            throw std::invalid_argument("Distance field parameters must be finite");
    if (!(size > 0) || !(p.maximum_distance_m > 0) || p.minimum_tsdf_weight < 0 ||
        p.maximum_site_distance_vox < 0 || !(p.truncation_vox > p.maximum_site_distance_vox) ||
        p.occupied_probability < 0 || p.occupied_probability > 1)
        throw std::invalid_argument("Invalid distance field parameters");
    if (p.unknown != UnknownSpace::kUnknown && p.unknown != UnknownSpace::kFree &&
        p.unknown != UnknownSpace::kOccupied)
        throw std::invalid_argument("Unknown space policy is invalid");
    if (p.negative_band_sites && p.unknown != UnknownSpace::kFree)
        throw std::invalid_argument("Negative band sites require free unknown space");
    const float radius = p.maximum_distance_m / size;
    if (!std::isfinite(radius) || radius > std::numeric_limits<std::int16_t>::max())
        throw std::invalid_argument("Distance field exceeds exact parent range");
    (void)ResolveBackend(p.backend, IsDistanceFieldRvvCompiled());
    return radius * radius;
}

void ValidateResolution(const LayerBase& input, const LayerBase& output)
{
    if (std::abs(input.GetVoxelSize() - output.GetVoxelSize()) > 1.0e-7F)
        throw std::invalid_argument("Distance source and output resolutions differ");
}

void ValidateSlice(SliceRequest r, float size)
{
    if (!std::isfinite(r.lower_m) || !std::isfinite(r.upper_m) || !std::isfinite(r.output_m) ||
        (r.plane ? !(r.lower_m >= 0 && r.upper_m > 0) : !(r.upper_m >= r.lower_m)))
        throw std::invalid_argument("Invalid distance slice band");
    for (float height : {r.lower_m, r.upper_m, r.output_m})
        (void)VoxelIndexFromPosition({0, 0, height}, size);
}

}  // namespace detail

DistanceField::DistanceField(float size, DistanceFieldParams params)
    : layer_(size), slice_(size), params_(params),
        maximum_squared_vox_(detail::ValidateParams(size, params))
{
}

void DistanceField::SetParams(const DistanceFieldParams& params)
{
    (void)detail::ValidateParams(GetVoxelSize(), params);
    const float maximum = std::pow(params.maximum_distance_m / GetVoxelSize(), 2.0F);
    params_ = params;
    maximum_squared_vox_ = maximum;
}

void DistanceField::Clear() noexcept
{
    layer_.Clear();
    slice_.Clear();
    slice_output_m_.reset();
}

DistanceFieldState DistanceField::Snapshot() const
{
    auto volume = layer_.GetIndices(), slice = slice_.GetIndices();
    std::sort(volume.begin(), volume.end());
    std::sort(slice.begin(), slice.end());
    return {GetVoxelSize(), params_, slice_output_m_, layer_.CopyUpdates(volume),
        slice_.CopyUpdates(slice)};
}

void DistanceField::Restore(const DistanceFieldState& state)
{
    if (state.voxel_size_m != GetVoxelSize())
        throw std::invalid_argument("Distance state resolution differs");
    DistanceField replacement(GetVoxelSize(), state.params);
    if (state.slice_output_m)
    {
        if (!std::isfinite(*state.slice_output_m))
            throw std::invalid_argument("Distance state output height must be finite");
        (void)VoxelIndexFromPosition({0, 0, *state.slice_output_m}, GetVoxelSize());
    }
    const auto restore = [](EsdfLayer& layer, const auto& blocks)
    {
        std::set<Index3D> unique;
        for (const auto& item : blocks)
            if (item.removed || !unique.insert(item.index).second)
                throw std::invalid_argument("Full distance state requires unique resident blocks");
        layer.ApplyUpdates(blocks);
    };
    restore(replacement.layer_, state.volume);
    restore(replacement.slice_, state.slice);
    replacement.slice_output_m_ = state.slice_output_m;
    *this = std::move(replacement);
}

DistanceUpdate DistanceField::Update(
    const TsdfLayer& input, const std::vector<Index3D>& indices, const FreespaceLayer* freespace)
{
    detail::ValidateResolution(input, layer_);
    if (freespace)
        detail::ValidateResolution(*freespace, layer_);
    return detail::UpdateField(input, layer_, indices, freespace, params_, maximum_squared_vox_);
}

DistanceUpdate DistanceField::Update(
    const OccupancyLayer& input, const std::vector<Index3D>& indices)
{
    detail::ValidateResolution(input, layer_);
    return detail::UpdateField(input, layer_, indices, params_, maximum_squared_vox_);
}

DistanceUpdate DistanceField::UpdateSlice(const TsdfLayer& input,
    const std::vector<Index3D>& indices, HeightBand band, const FreespaceLayer* freespace)
{
    detail::ValidateResolution(input, slice_);
    if (freespace)
        detail::ValidateResolution(*freespace, slice_);
    const detail::SliceRequest request{band.minimum_m, band.maximum_m, band.output_m};
    detail::ValidateSlice(request, GetVoxelSize());
    slice_output_m_ = band.output_m;
    return detail::UpdateField(
        input, slice_, indices, freespace, params_, maximum_squared_vox_, &request);
}

DistanceUpdate DistanceField::UpdateSlice(const TsdfLayer& input,
    const std::vector<Index3D>& indices, const PlaneBand& band, const FreespaceLayer* freespace)
{
    detail::ValidateResolution(input, slice_);
    if (freespace)
        detail::ValidateResolution(*freespace, slice_);
    const detail::SliceRequest request{
        band.height_above_m, band.thickness_m, band.output_m, &band.ground};
    detail::ValidateSlice(request, GetVoxelSize());
    slice_output_m_ = band.output_m;
    return detail::UpdateField(
        input, slice_, indices, freespace, params_, maximum_squared_vox_, &request);
}

DistanceUpdate DistanceField::UpdateSlice(
    const OccupancyLayer& input, const std::vector<Index3D>& indices, HeightBand band)
{
    detail::ValidateResolution(input, slice_);
    const detail::SliceRequest request{band.minimum_m, band.maximum_m, band.output_m};
    detail::ValidateSlice(request, GetVoxelSize());
    slice_output_m_ = band.output_m;
    return detail::UpdateField(input, slice_, indices, params_, maximum_squared_vox_, &request);
}

DistanceUpdate DistanceField::UpdateSlice(
    const OccupancyLayer& input, const std::vector<Index3D>& indices, const PlaneBand& band)
{
    detail::ValidateResolution(input, slice_);
    const detail::SliceRequest request{
        band.height_above_m, band.thickness_m, band.output_m, &band.ground};
    detail::ValidateSlice(request, GetVoxelSize());
    slice_output_m_ = band.output_m;
    return detail::UpdateField(input, slice_, indices, params_, maximum_squared_vox_, &request);
}

namespace
{

bool Query(const EsdfLayer& layer, Vector3f p, float* output)
{
    if (!output || !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
        return false;
    Index3D global;
    try
    {
        global = VoxelIndexFromPosition(p, layer.GetVoxelSize());
    }
    catch (const std::out_of_range&)
    {
        return false;
    }
    const auto* block = layer.Find(BlockIndexFromVoxel(global));
    const int i = LinearIndex(LocalIndexFromVoxel(global));
    if (!block || !block->observed[i])
        return false;
    const float distance = std::sqrt(block->squared_distance_vox[i]) * layer.GetVoxelSize();
    *output = block->inside[i] ? -distance : distance;
    return true;
}

}  // namespace

bool DistanceField::DistanceAt(Vector3f p, float* output) const
{
    return Query(layer_, p, output);
}

bool DistanceField::SliceDistanceAt(float x, float y, float* output) const
{
    return slice_output_m_ && Query(slice_, {x, y, *slice_output_m_}, output);
}

const DistanceFieldParams& DistanceField::GetParams() const noexcept
{
    return params_;
}

float DistanceField::GetVoxelSize() const noexcept
{
    return layer_.GetVoxelSize();
}

EsdfLayer& DistanceField::GetLayer() noexcept
{
    return layer_;
}

const EsdfLayer& DistanceField::GetLayer() const noexcept
{
    return layer_;
}

EsdfLayer& DistanceField::GetSliceLayer() noexcept
{
    return slice_;
}

const EsdfLayer& DistanceField::GetSliceLayer() const noexcept
{
    return slice_;
}

DistanceUpdate DistanceField::UpdateAll(const TsdfLayer& input, const FreespaceLayer* freespace)
{
    return Update(input, input.GetIndices(), freespace);
}

DistanceUpdate DistanceField::UpdateAll(const OccupancyLayer& input)
{
    return Update(input, input.GetIndices());
}

DistanceUpdate DistanceField::UpdateSliceAll(
    const TsdfLayer& input, HeightBand band, const FreespaceLayer* freespace)
{
    return UpdateSlice(input, input.GetIndices(), band, freespace);
}

DistanceUpdate DistanceField::UpdateSliceAll(
    const TsdfLayer& input, const PlaneBand& band, const FreespaceLayer* freespace)
{
    return UpdateSlice(input, input.GetIndices(), band, freespace);
}

DistanceUpdate DistanceField::UpdateSliceAll(const OccupancyLayer& input, HeightBand band)
{
    return UpdateSlice(input, input.GetIndices(), band);
}

DistanceUpdate DistanceField::UpdateSliceAll(const OccupancyLayer& input, const PlaneBand& band)
{
    return UpdateSlice(input, input.GetIndices(), band);
}

}  // namespace spacemit_mapping
