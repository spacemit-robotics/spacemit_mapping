// SPDX-License-Identifier: Apache-2.0
/**
 * @file scene.cpp
 * @brief Build renderable surface and distance geometry from voxel layers.
 */

#include "spacemit_mapping/rendering/scene.h"
#include "spacemit_mapping/surface/topology.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>

namespace spacemit_mapping::rendering
{
namespace
{
constexpr int kCorners[8][3] = {
    {0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};
constexpr int kEdges[12][2] = {
    {0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6}, {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};

void Threshold(float value)
{
    if (!(value > 0) || !std::isfinite(value))
        throw std::invalid_argument("Rendering threshold must be positive and finite");
}

Vector3f Position(Index3D index, int x, int y, int z, float voxel)
{
    const float size = voxel * 8;
    return {index.x * size + (x + 0.5F) * voxel, index.y * size + (y + 0.5F) * voxel,
        index.z * size + (z + 0.5F) * voxel};
}

std::uint32_t Color(const TsdfBlock& block, int i, bool fallback)
{
    return fallback && !(block.color_weight[i] > 0)
        ? 0xffd0d0d0U
        : PackColor({block.red[i], block.green[i], block.blue[i]});
}

GridSample SampleVoxel(const TsdfLayer& layer, Index3D owner, int x, int y, int z, bool fallback)
{
    const std::int64_t a = std::int64_t(owner.x) + x / 8, b = std::int64_t(owner.y) + y / 8,
                        c = std::int64_t(owner.z) + z / 8;
    const auto maximum = std::numeric_limits<std::int32_t>::max();
    if (a > maximum || b > maximum || c > maximum)
        return {};
    const auto* block = layer.Find({std::int32_t(a), std::int32_t(b), std::int32_t(c)});
    if (!block)
        return {};
    const int i = (x % 8) * 64 + (y % 8) * 8 + z % 8;
    return {block->distance_m[i], block->weight[i], Color(*block, i, fallback), 0};
}

bool Observed(GridSample sample, float weight)
{
    return sample.weight >= weight && std::isfinite(sample.weight) &&
        std::isfinite(sample.distance_m);
}

Vertex Crossing(Vertex a, Vertex b, float da, float db)
{
    const float denominator = da - db;
    const float t =
        std::abs(denominator) > 1.0e-12F ? std::clamp(da / denominator, 0.0F, 1.0F) : 0.5F;
    Vertex result{{a.position.x + t * (b.position.x - a.position.x),
                        a.position.y + t * (b.position.y - a.position.y),
                        a.position.z + t * (b.position.z - a.position.z)},
        0xff000000U};
    for (unsigned shift : {0U, 8U, 16U})
    {
        const float first = float((a.rgba >> shift) & 255U), last = float((b.rgba >> shift) & 255U);
        result.rgba |= std::uint32_t(std::clamp(std::lround(first + t * (last - first)), 0L, 255L))
            << shift;
    }
    return result;
}

std::vector<Index3D> Owners(const std::vector<Index3D>& dirty, Generator generator)
{
    const bool mesh = generator == Generator::kMesh || generator == Generator::kIndexedMesh;
    const bool halo = mesh || generator == Generator::kSurfacePoints;
    std::vector<Index3D> result;
    std::set<Index3D> unique;
    for (auto index : dirty)
        for (int x = 0; x < 2; ++x)
            for (int y = 0; y < 2; ++y)
                for (int z = 0; z < 2; ++z)
                {
                    if ((!mesh && x + y + z > 1) || (!halo && x + y + z != 0))
                        continue;
                    if ((x && index.x == std::numeric_limits<std::int32_t>::min()) ||
                        (y && index.y == std::numeric_limits<std::int32_t>::min()) ||
                        (z && index.z == std::numeric_limits<std::int32_t>::min()))
                        continue;
                    const Index3D owner{index.x - x, index.y - y, index.z - z};
                    if (unique.insert(owner).second)
                        result.push_back(owner);
                }
    return result;
}
}  // namespace

std::uint32_t PackColor(Rgb8 c, std::uint8_t alpha) noexcept
{
    return std::uint32_t(c.red) | (std::uint32_t(c.green) << 8) | (std::uint32_t(c.blue) << 16) |
        (std::uint32_t(alpha) << 24);
}

std::vector<GeometryBlock> SurfacePoints(
    const TsdfLayer& layer, const std::vector<Index3D>& indices, SurfaceOptions options)
{
    Threshold(options.minimum_weight);
    if (!std::isfinite(options.surface_band_m))
        throw std::invalid_argument("Rendering surface band must be finite");
    const float band = options.surface_band_m < 0 ? layer.GetVoxelSize() : options.surface_band_m;
    Threshold(band);
    std::vector<GeometryBlock> result;
    result.reserve(indices.size());
    for (auto index : indices)
    {
        GeometryBlock item;
        item.index = index;
        item.voxel_size_m = layer.GetVoxelSize();
        const auto* block = layer.Find(index);
        if (!block)
            item.removed = true;
        else
            for (int i = 0; i < kVoxelsPerBlock; ++i)
                if (Observed(
                        {block->distance_m[i], block->weight[i], 0, 0}, options.minimum_weight) &&
                    std::abs(block->distance_m[i]) <= band)
                    item.vertices.push_back(
                        {Position(index, i / 64, (i / 8) % 8, i % 8, layer.GetVoxelSize()),
                            Color(*block, i, true)});
        result.push_back(std::move(item));
    }
    return result;
}

std::vector<GeometryBlock> TsdfGrid(const TsdfLayer& layer, const std::vector<Index3D>& dirty,
    Generator generator, GridOptions options)
{
    Threshold(options.minimum_weight);
    if (generator < Generator::kSurfacePoints || generator > Generator::kOccupiedSlice)
        throw std::invalid_argument("TSDF grid needs an explicit GPU geometry generator");
    if (!std::isfinite(options.surface_band_m) || !std::isfinite(options.minimum_z_m) ||
        !std::isfinite(options.maximum_z_m) || options.minimum_z_m > options.maximum_z_m)
        throw std::invalid_argument("Invalid GPU surface band or slice range");
    const float band = options.surface_band_m < 0 ? layer.GetVoxelSize() : options.surface_band_m;
    Threshold(band);
    const auto indices = Owners(dirty, generator);
    std::vector<GeometryBlock> result;
    for (auto index : indices)
    {
        GeometryBlock item;
        item.index = index;
        item.voxel_size_m = layer.GetVoxelSize();
        item.minimum_weight = options.minimum_weight;
        item.surface_band_m = band;
        item.minimum_z_m = options.minimum_z_m;
        item.maximum_z_m = options.maximum_z_m;
        item.generator = generator;
        item.primitive = generator == Generator::kMesh || generator == Generator::kIndexedMesh
            ? Primitive::kTriangles
            : (generator == Generator::kOccupiedVolume ? Primitive::kCubes : Primitive::kPoints);
        item.removed = !layer.Contains(index);
        if (!item.removed)
        {
            item.grid.reserve(kHaloSamples);
            for (int x = 0; x <= 8; ++x)
                for (int y = 0; y <= 8; ++y)
                    for (int z = 0; z <= 8; ++z)
                        item.grid.push_back(SampleVoxel(
                            layer, index, x, y, z, generator == Generator::kSurfaceBand));
        }
        result.push_back(std::move(item));
    }
    return result;
}

std::vector<GeometryBlock> SurfaceMesh(
    const TsdfLayer& layer, const std::vector<Index3D>& dirty, float weight)
{
    auto result = TsdfGrid(layer, dirty, Generator::kMesh, GridOptions{weight});
    for (auto& item : result)
    {
        item.generator = Generator::kNone;
        if (item.removed)
            continue;
        for (int x = 0; x < 8; ++x)
            for (int y = 0; y < 8; ++y)
                for (int z = 0; z < 8; ++z)
                {
                    std::array<GridSample, 8> values{};
                    std::array<Vertex, 8> vertices{};
                    unsigned code = 0;
                    bool valid = true;
                    for (unsigned c = 0; c < 8; ++c)
                    {
                        const int a = x + kCorners[c][0], b = y + kCorners[c][1],
                                    d = z + kCorners[c][2];
                        values[c] = item.grid[a * 81 + b * 9 + d];
                        valid = valid && Observed(values[c], weight);
                        if (values[c].distance_m < 0)
                            code |= 1U << c;
                        const auto center = [&](int coordinate, int local)
                        {
                            return (float(std::int64_t(coordinate) * 8 + local) + 0.5F) *
                                layer.GetVoxelSize();
                        };
                        vertices[c] = {{center(item.index.x, a), center(item.index.y, b),
                                            center(item.index.z, d)},
                            values[c].rgba};
                    }
                    if (!valid)
                        continue;
                    const auto* table = CubeTriangleEdges(static_cast<std::uint8_t>(code));
                    for (int i = 0; i < 15 && table[i] >= 0; i += 3)
                        for (int j = 2; j >= 0; --j)
                        {
                            const int edge = table[i + j], a = kEdges[edge][0], b = kEdges[edge][1];
                            item.vertices.push_back(Crossing(vertices[a], vertices[b],
                                values[a].distance_m, values[b].distance_m));
                        }
                }
        item.grid.clear();
    }
    return result;
}

std::vector<GeometryBlock> OccupiedCells(const TsdfLayer& layer,
    const std::vector<Index3D>& indices, float weight, float low, float high, bool slice)
{
    Threshold(weight);
    if (!std::isfinite(low) || !std::isfinite(high) || low > high)
        throw std::invalid_argument("Invalid occupancy display band");
    std::vector<GeometryBlock> result;
    for (auto index : indices)
    {
        GeometryBlock item;
        item.index = index;
        item.voxel_size_m = layer.GetVoxelSize();
        item.primitive = slice ? Primitive::kPoints : Primitive::kCubes;
        const auto* block = layer.Find(index);
        item.removed = !block;
        if (block)
            for (int i = 0; i < kVoxelsPerBlock; ++i)
            {
                const auto value = block->distance_m[i];
                const auto p = Position(index, i / 64, (i / 8) % 8, i % 8, layer.GetVoxelSize());
                if (Observed({value, block->weight[i], 0, 0}, weight) && value <= 0 &&
                    value >= -layer.GetVoxelSize() && p.z >= low && p.z <= high)
                    item.vertices.push_back({p, 0xff28a0ffU});
            }
        result.push_back(std::move(item));
    }
    return result;
}

std::vector<GeometryBlock> DistanceCells(
    const EsdfLayer& layer, const std::vector<Index3D>& indices, float maximum, bool /*slice*/)
{
    Threshold(maximum);
    std::vector<GeometryBlock> result;
    for (auto index : indices)
    {
        GeometryBlock item;
        item.index = index;
        item.voxel_size_m = layer.GetVoxelSize();
        item.primitive = Primitive::kPoints;
        const auto* block = layer.Find(index);
        item.removed = !block;
        if (block)
            for (int i = 0; i < kVoxelsPerBlock; ++i)
            {
                const auto distance = block->squared_distance_vox[i];
                if (!block->observed[i] || !(distance >= 0) || !std::isfinite(distance))
                    continue;
                const float normalized = std::clamp(
                    std::sqrt(distance) * layer.GetVoxelSize() * (1.0F / maximum), 0.0F, 1.0F);
                const auto level = static_cast<std::uint32_t>(255.0F * normalized);
                const auto rgba = block->inside[i] ? (0xff0000ffU | ((255U - level) << 8))
                                                    : (0xffff0000U | ((255U - level) << 8) | level);
                item.vertices.push_back(
                    {Position(index, i / 64, (i / 8) % 8, i % 8, layer.GetVoxelSize()), rgba});
            }
        result.push_back(std::move(item));
    }
    return result;
}

std::vector<GeometryBlock> MeshGeometry(const MeshLayer& layer, const std::vector<Index3D>& indices)
{
    std::vector<GeometryBlock> result;
    for (auto index : indices)
    {
        GeometryBlock item;
        item.index = index;
        item.voxel_size_m = layer.GetVoxelSize();
        item.primitive = Primitive::kTriangles;
        const auto* block = layer.Find(index);
        item.removed = !block;
        if (block)
        {
            if (!block->colors.empty() && block->colors.size() != block->vertices.size())
                throw std::invalid_argument("Display mesh color count differs");
            for (std::size_t i = 0; i < block->vertices.size(); ++i)
                item.vertices.push_back({block->vertices[i],
                    block->colors.empty() ? 0xffb4b4b4U : PackColor(block->colors[i])});
            if (block->triangles.size() % 3)
                throw std::invalid_argument("Display mesh triangle count differs");
            for (auto i : block->triangles)
            {
                if (i < 0 || static_cast<std::size_t>(i) >= item.vertices.size())
                    throw std::invalid_argument("Display mesh index is absent");
                item.indices.push_back(static_cast<std::uint32_t>(i));
            }
        }
        result.push_back(std::move(item));
    }
    return result;
}

bool IsBlockVisible(Index3D index, float voxel, const Matrix4& matrix)
{
    Threshold(voxel);
    for (float v : matrix)
        if (!std::isfinite(v))
            throw std::invalid_argument("Clip matrix must be finite");
    const float size = voxel * 8;
    std::array<int, 6> outside{};
    for (int c = 0; c < 8; ++c)
    {
        const float x = index.x * size + ((c & 1) ? size : 0),
                    y = index.y * size + ((c & 2) ? size : 0),
                    z = index.z * size + ((c & 4) ? size : 0);
        const float a = matrix[0] * x + matrix[4] * y + matrix[8] * z + matrix[12],
                    b = matrix[1] * x + matrix[5] * y + matrix[9] * z + matrix[13];
        const float d = matrix[2] * x + matrix[6] * y + matrix[10] * z + matrix[14],
                    w = matrix[3] * x + matrix[7] * y + matrix[11] * z + matrix[15];
        outside[0] += a < -w;
        outside[1] += a > w;
        outside[2] += b < -w;
        outside[3] += b > w;
        outside[4] += d < -w;
        outside[5] += d > w;
    }
    return std::none_of(outside.begin(), outside.end(), [](int n) { return n == 8; });
}

}  // namespace spacemit_mapping::rendering
