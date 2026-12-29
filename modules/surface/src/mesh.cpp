// SPDX-License-Identifier: Apache-2.0
/**
 * @file mesh.cpp
 * @brief Extract and update triangle meshes from TSDF blocks.
 */

#include "spacemit_mapping/surface/mesh.h"
#include "spacemit_mapping/map_storage/grid.h"
#include "cube_cases.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace spacemit_mapping
{
namespace
{

constexpr int kCorners[8][3] = {
    {0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};
// Adjacent cubes must interpolate a shared edge in the same positive axis direction.
constexpr int kEdges[12][2] = {
    {0, 1}, {1, 2}, {3, 2}, {0, 3}, {4, 5}, {5, 6}, {7, 6}, {4, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};

Vector3f Interpolate(Vector3f a, Vector3f b, float da, float db)
{
    const float difference = da - db;
    if (std::abs(difference) < 1.0e-4F)
        return {(a.x + b.x) * 0.5F, (a.y + b.y) * 0.5F, (a.z + b.z) * 0.5F};
    const float fraction = da / difference;
    return {
        a.x + fraction * (b.x - a.x), a.y + fraction * (b.y - a.y), a.z + fraction * (b.z - a.z)};
}

Vector3f Normal(Vector3f a, Vector3f b, Vector3f c)
{
    const Vector3f u{b.x - a.x, b.y - a.y, b.z - a.z};
    const Vector3f v{c.x - a.x, c.y - a.y, c.z - a.z};
    const Vector3f cross{u.y * v.z - u.z * v.y, u.z * v.x - u.x * v.z, u.x * v.y - u.y * v.x};
    const float length = std::sqrt(cross.x * cross.x + cross.y * cross.y + cross.z * cross.z);
    if (!(length > 0))
        return {};
    return {cross.x / length, cross.y / length, cross.z / length};
}

bool SampleVoxel(const TsdfLayer& input, Index3D owner, int x, int y, int z, float minimum_weight,
    float& value, Vector3f& position)
{
    const std::int64_t bx = std::int64_t(owner.x) + x / 8;
    const std::int64_t by = std::int64_t(owner.y) + y / 8;
    const std::int64_t bz = std::int64_t(owner.z) + z / 8;
    const auto maximum = std::numeric_limits<std::int32_t>::max();
    if (bx > maximum || by > maximum || bz > maximum)
        return false;
    const Index3D index{static_cast<std::int32_t>(bx), static_cast<std::int32_t>(by),
        static_cast<std::int32_t>(bz)};
    const auto* block = input.Find(index);
    if (!block)
        return false;
    const Index3D local{x % kVoxelsPerSide, y % kVoxelsPerSide, z % kVoxelsPerSide};
    const int i = local.x * 64 + local.y * 8 + local.z;
    if (block->weight[i] < minimum_weight)
        return false;
    value = block->distance_m[i];
    // Use the sample's actual block so both sides of a seam round to the same centre.
    const float size = input.GetBlockSize(), voxel = input.GetVoxelSize();
    position = {VoxelCenterCoordinate(index.x, local.x, size, voxel),
        VoxelCenterCoordinate(index.y, local.y, size, voxel),
        VoxelCenterCoordinate(index.z, local.z, size, voxel)};
    return true;
}

bool NearSurface(const TsdfBlock& block, float cutoff, float minimum_weight)
{
    for (int i = 0; i < kVoxelsPerBlock; ++i)
        if (block.weight[i] >= minimum_weight && std::abs(block.distance_m[i]) <= cutoff)
            return true;
    return false;
}

void AppendCube(const std::array<float, 8>& distance, const std::array<Vector3f, 8>& position,
    MeshBlock& result)
{
    unsigned configuration = 0;
    for (unsigned c = 0; c < 8; ++c)
        if (distance[c] < 0)
            configuration |= 1U << c;
    if (configuration == 0 || configuration == 255)
        return;
    std::array<Vector3f, 12> crossings{};
    for (unsigned e = 0; e < 12; ++e)
    {
        const int a = kEdges[e][0], b = kEdges[e][1];
        if ((distance[a] < 0) != (distance[b] < 0))
            crossings[e] = Interpolate(position[a], position[b], distance[a], distance[b]);
    }
    const auto& row = surface_detail::kTriangleEdges[configuration];
    for (int i = 0; i < 15 && row[i] >= 0; i += 3)
    {
        const auto a = crossings[row[i + 2]], b = crossings[row[i + 1]], c = crossings[row[i]];
        const auto base = static_cast<std::int32_t>(result.vertices.size());
        result.vertices.insert(result.vertices.end(), {a, b, c});
        result.triangles.insert(result.triangles.end(), {base, base + 1, base + 2});
        const auto n = Normal(a, b, c);
        result.normals.insert(result.normals.end(), {n, n, n});
    }
}

MeshBlock ExtractBlock(const TsdfLayer& input, Index3D index, float minimum_weight)
{
    MeshBlock result;
    for (int x = 0; x < 8; ++x)
        for (int y = 0; y < 8; ++y)
            for (int z = 0; z < 8; ++z)
            {
                std::array<float, 8> distance{};
                std::array<Vector3f, 8> position{};
                bool observed = true;
                for (int c = 0; c < 8; ++c)
                {
                    const int dx = kCorners[c][0], dy = kCorners[c][1], dz = kCorners[c][2];
                    observed &= SampleVoxel(input, index, x + dx, y + dy, z + dz, minimum_weight,
                        distance[c], position[c]);
                }
                if (observed)
                    AppendCube(distance, position, result);
            }
    return result;
}

std::size_t PositionHash(Vector3f point)
{
    const auto quantize = [](float value)
    {
        const float scaled = value * 1000;
        if (!std::isfinite(scaled) || double(scaled) < -2147483648.0 ||
            double(scaled) >= 2147483648.0)
            throw std::domain_error("Mesh position cannot be represented by the weld hash");
        return static_cast<std::int32_t>(scaled);
    };
    constexpr std::size_t kStride = 17191;
    return std::size_t(quantize(point.x)) + std::size_t(quantize(point.y)) * kStride +
        std::size_t(quantize(point.z)) * kStride * kStride;
}

}  // namespace

void MeshBlock::Clear() noexcept
{
    vertices.clear();
    normals.clear();
    colors.clear();
    triangles.clear();
}

MeshExtractor::MeshExtractor(MeshParams params)
{
    SetParams(params);
}

void MeshExtractor::SetParams(MeshParams params)
{
    if (!std::isfinite(params.minimum_weight) || params.minimum_weight < 0)
        throw std::invalid_argument("Mesh minimum weight must be finite and nonnegative");
    params_ = params;
}

MeshUpdate MeshExtractor::Update(
    const TsdfLayer& input, const std::vector<Index3D>& indices, MeshLayer& output) const
{
    if (std::abs(input.GetBlockSize() - output.GetBlockSize()) > 1.0e-4F)
        throw std::invalid_argument("TSDF and mesh block sizes differ");
    MeshUpdate result;
    result.processed_blocks.reserve(indices.size());
    for (const auto index : indices)
    {
        const auto* source = input.Find(index);
        if (!source)
            continue;
        if (auto* existing = output.Find(index))
            existing->Clear();
        if (NearSurface(*source, 5 * input.GetVoxelSize(), params_.minimum_weight))
        {
            auto generated = ExtractBlock(input, index, params_.minimum_weight);
            if (params_.weld)
                WeldVertices(generated);
            if (!generated.vertices.empty())
                output.Allocate(index) = std::move(generated);
        }
        result.processed_blocks.push_back(index);
    }
    return result;
}

MeshUpdate MeshExtractor::UpdateAll(const TsdfLayer& input, MeshLayer& output) const
{
    auto indices = input.GetIndices();
    std::sort(indices.begin(), indices.end());
    return Update(input, indices, output);
}

void WeldVertices(MeshBlock& mesh)
{
    const auto count = mesh.vertices.size();
    if (mesh.normals.size() != count || (!mesh.colors.empty() && mesh.colors.size() != count) ||
        mesh.triangles.size() % 3 != 0)
        throw std::invalid_argument("Mesh normals, colors or triangle triplets are incomplete");
    for (auto i : mesh.triangles)
        if (i < 0 || std::size_t(i) >= count)
            throw std::invalid_argument("Mesh triangle index is out of range");
    if (count == 0 || count >= 2560)
        return;

    std::vector<std::size_t> order(count), hashes(count);
    std::iota(order.begin(), order.end(), std::size_t{0});
    for (std::size_t i = 0; i < count; ++i)
        hashes[i] = PositionHash(mesh.vertices[i]);
    std::stable_sort(
        order.begin(), order.end(), [&](auto a, auto b) { return hashes[a] < hashes[b]; });
    MeshBlock merged;
    merged.vertices.reserve(count);
    merged.normals.reserve(count);
    if (!mesh.colors.empty())
        merged.colors.reserve(count);
    std::vector<std::int32_t> remap(count);
    std::size_t previous = 0;
    for (auto i : order)
    {
        if (merged.vertices.empty() || hashes[i] != previous)
        {
            merged.vertices.push_back(mesh.vertices[i]);
            merged.normals.push_back(mesh.normals[i]);
            if (!mesh.colors.empty())
                merged.colors.push_back(mesh.colors[i]);
            previous = hashes[i];
        }
        remap[i] = static_cast<std::int32_t>(merged.vertices.size() - 1);
    }
    merged.triangles.reserve(mesh.triangles.size());
    for (auto i : mesh.triangles)
        merged.triangles.push_back(remap[i]);
    mesh = std::move(merged);
}

const MeshParams& MeshExtractor::GetParams() const noexcept
{
    return params_;
}

}  // namespace spacemit_mapping
