// SPDX-License-Identifier: Apache-2.0
/**
 * @file ply.cpp
 * @brief Export map surfaces, meshes and distance fields in PLY format.
 */

#include "spacemit_mapping/map_io/ply.h"
#include "spacemit_mapping/map_storage/grid.h"
#include "files_internal.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <locale>
#include <set>
#include <sstream>
#include <stdexcept>

namespace spacemit_mapping
{
namespace
{
bool IsFinite(Vector3f value)
{
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

std::ostringstream Text()
{
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(std::numeric_limits<float>::max_digits10);
    return out;
}

void Header(std::ostream& out, std::size_t count)
{
    out << "ply\nformat ascii 1.0\nelement vertex " << count
        << "\nproperty float x\nproperty float y\nproperty float z\n";
}

void Point(std::ostream& out, Vector3f value)
{
    if (!IsFinite(value))
        throw std::invalid_argument("PLY positions and normals must be finite");
    out << value.x << ' ' << value.y << ' ' << value.z;
}

void Color(std::ostream& out, Rgb8 value)
{
    out << ' ' << int(value.red) << ' ' << int(value.green) << ' ' << int(value.blue);
}

void Finish(const std::filesystem::path& path, std::ostringstream& out)
{
    if (!out)
        throw std::runtime_error("Cannot format PLY output");
    const auto bytes = out.str();
    detail::ReplaceFile(path, bytes.data(), bytes.size());
}

using DistanceBlocks = std::vector<std::pair<Index3D, const EsdfBlock*>>;

void DistanceFile(const std::filesystem::path& path, float voxel, DistanceBlocks blocks,
    std::optional<float> height)
{
    TsdfLayer resolution(voxel);
    if (height && !std::isfinite(*height))
        throw std::invalid_argument("PLY slice output height must be finite");
    std::sort(blocks.begin(), blocks.end(),
        [](const auto& a, const auto& b) { return a.first < b.first; });
    std::size_t count = 0;
    for (const auto& item : blocks)
        for (auto flag : item.second->observed)
            if (flag)
                ++count;
    auto out = Text();
    Header(out, count);
    out << "property float distance\nend_header\n";
    for (const auto& item : blocks)
        for (int i = 0; i < kVoxelsPerBlock; ++i)
        {
            const auto& b = *item.second;
            if (!b.observed[i])
                continue;
            const auto squared = b.squared_distance_vox[i];
            if (!(squared >= 0) || !std::isfinite(squared))
                throw std::invalid_argument("PLY requires finite nonnegative squared distances");
            const auto location = VoxelCenter(item.first, {i / 64, (i / 8) % 8, i % 8}, voxel);
            auto position = location;
            if (height)
                position.z = *height;
            const float distance = std::sqrt(squared) * voxel * (b.inside[i] ? -1.0F : 1.0F);
            if (!std::isfinite(distance))
                throw std::invalid_argument("PLY signed distance is not finite");
            Point(out, position);
            out << ' ' << distance << '\n';
        }
    Finish(path, out);
}
}  // namespace

void WriteSurfacePly(
    const std::filesystem::path& path, const TsdfLayer& layer, SurfacePointParams params)
{
    auto indices = layer.GetIndices();
    std::sort(indices.begin(), indices.end());
    const auto points = ExtractSurfacePoints(layer, indices, params);
    auto out = Text();
    Header(out, points.size());
    out << "property float tsdf\nproperty float weight\n"
            "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
    for (const auto& p : points)
    {
        if (!std::isfinite(p.signed_distance_m) || !std::isfinite(p.weight))
            throw std::invalid_argument("PLY surface values must be finite");
        Point(out, p.position);
        out << ' ' << p.signed_distance_m << ' ' << p.weight;
        Color(out, p.color);
        out << '\n';
    }
    Finish(path, out);
}

void WriteMeshPly(const std::filesystem::path& path, const MeshLayer& layer, bool normals)
{
    auto indices = layer.GetIndices();
    std::sort(indices.begin(), indices.end());
    std::size_t vertices = 0, triangles = 0;
    for (auto index : indices)
    {
        const auto& b = *layer.Find(index);
        if ((!b.normals.empty() && b.normals.size() != b.vertices.size()) ||
            (!b.colors.empty() && b.colors.size() != b.vertices.size()) ||
            b.triangles.size() % 3 != 0)
            throw std::invalid_argument("PLY mesh attributes or triangle shape differ");
        if (b.vertices.size() > std::size_t(std::numeric_limits<std::int32_t>::max()) - vertices ||
            b.triangles.size() / 3 > std::numeric_limits<std::size_t>::max() - triangles)
            throw std::overflow_error("PLY mesh counts exceed declared index range");
        vertices += b.vertices.size();
        triangles += b.triangles.size() / 3;
        for (auto i : b.triangles)
            if (i < 0 || static_cast<std::size_t>(i) >= b.vertices.size())
                throw std::invalid_argument("PLY mesh triangle references an absent vertex");
    }
    auto out = Text();
    Header(out, vertices);
    if (normals)
        out << "property float nx\nproperty float ny\nproperty float nz\n";
    out << "property uchar red\nproperty uchar green\nproperty uchar blue\nelement face "
        << triangles << "\nproperty list uchar int vertex_indices\nend_header\n";
    for (auto index : indices)
    {
        const auto& b = *layer.Find(index);
        for (std::size_t i = 0; i < b.vertices.size(); ++i)
        {
            Point(out, b.vertices[i]);
            if (normals)
            {
                out << ' ';
                Point(out, b.normals.empty() ? Vector3f{} : b.normals[i]);
            }
            Color(out, b.colors.empty() ? Rgb8{180, 180, 180} : b.colors[i]);
            out << '\n';
        }
    }
    std::size_t offset = 0;
    for (auto index : indices)
    {
        const auto& b = *layer.Find(index);
        for (std::size_t i = 0; i < b.triangles.size(); i += 3)
            out << "3 " << offset + b.triangles[i] << ' ' << offset + b.triangles[i + 1] << ' '
                << offset + b.triangles[i + 2] << '\n';
        offset += b.vertices.size();
    }
    Finish(path, out);
}

void WriteDistancePly(
    const std::filesystem::path& path, const EsdfLayer& layer, std::optional<float> height)
{
    DistanceBlocks blocks;
    blocks.reserve(layer.Size());
    for (const auto& item : layer.GetBlocks())
        blocks.emplace_back(item.first, &item.second);
    DistanceFile(path, layer.GetVoxelSize(), std::move(blocks), height);
}

void WriteDistancePly(
    const std::filesystem::path& path, const DistanceFieldState& state, bool slice)
{
    const auto& updates = slice ? state.slice : state.volume;
    DistanceBlocks blocks;
    blocks.reserve(updates.size());
    std::set<Index3D> unique;
    for (const auto& update : updates)
    {
        if (update.removed || !unique.insert(update.index).second)
            throw std::invalid_argument("PLY full distance state requires unique resident blocks");
        blocks.emplace_back(update.index, &update.block);
    }
    DistanceFile(
        path, state.voxel_size_m, std::move(blocks), slice ? state.slice_output_m : std::nullopt);
}

}  // namespace spacemit_mapping
