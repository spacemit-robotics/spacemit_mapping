// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_surface.cpp
 * @brief Verify surface topology, color updates and sampled points.
 */

#include "spacemit_mapping/surface/mesh.h"
#include "spacemit_mapping/surface/points.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>

namespace
{
using spacemit_mapping::ColorLayer;
using spacemit_mapping::ExtractSurfacePoints;
using spacemit_mapping::Index3D;
using spacemit_mapping::MeshBlock;
using spacemit_mapping::MeshExtractor;
using spacemit_mapping::MeshLayer;
using spacemit_mapping::Rgb8;
using spacemit_mapping::SurfacePointParams;
using spacemit_mapping::TsdfLayer;
using spacemit_mapping::UpdateMeshColors;
using spacemit_mapping::Vector3f;
using spacemit_mapping::WeldVertices;

void Require(bool value, const char* message)
{
    if (!value)
        throw std::runtime_error(message);
}

void Near(float a, float b)
{
    Require(std::isfinite(a) && std::abs(a - b) <= 2.0e-6F, "Surface analytic value differs");
}

template <class Error = std::invalid_argument, class Action> void Fails(Action action)
{
    try
    {
        action();
    }
    catch (const Error&)
    {
        return;
    }
    throw std::runtime_error("Expected surface exception");
}

std::size_t CountUniqueCrossings(const TsdfLayer& input)
{
    MeshLayer mesh(input.GetVoxelSize());
    MeshExtractor({1.0F, false}).UpdateAll(input, mesh);
    std::set<std::array<float, 3>> points;
    for (const auto& entry : mesh.GetBlocks())
        for (const auto& point : entry.second.vertices)
            points.insert({point.x, point.y, point.z});
    return points.size();
}

void CheckSharedCrossings()
{
    TsdfLayer plane(0.05F);
    for (int x : {-1, 0})
    {
        auto& block = plane.Allocate({x, 0, 0});
        block.weight.fill(1.0F);
        for (int i = 0; i < spacemit_mapping::kVoxelsPerBlock; ++i)
            block.distance_m[i] = (i / 8) % 8 == 0 ? -0.04F : 0.09F;
    }
    Require(CountUniqueCrossings(plane) == 16 * 8,
        "Each Y edge contributes one crossing even at the X block boundary");

    TsdfLayer corner(0.05F);
    auto& block = corner.Allocate({0, 0, 0});
    block.weight.fill(1.0F);
    block.distance_m.fill(0.1F);
    block.distance_m[3 * 64 + 3 * 8 + 3] = -0.0004F;
    Require(CountUniqueCrossings(corner) == 6,
        "Six distinct crossings within a millimetre of one voxel must survive");
}

void Topology()
{
    CheckSharedCrossings();
    constexpr int kCorners[8][3] = {
        {0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};
    constexpr int kEdges[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6}, {6, 7}, {7, 4},
        {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    for (unsigned signs = 0; signs < 256; ++signs)
    {
        TsdfLayer input(0.1F);
        auto& b = input.Allocate({0, 0, 0});
        for (unsigned c = 0; c < 8; ++c)
        {
            const auto* p = kCorners[c];
            const int i = (3 + p[0]) * 64 + (3 + p[1]) * 8 + 3 + p[2];
            b.weight[i] = 1;
            b.distance_m[i] = (signs & (1U << c)) ? -0.03F : 0.03F;
        }
        MeshLayer output(0.1F);
        MeshExtractor extractor({1.0e-4F, false});
        extractor.UpdateAll(input, output);
        if (signs == 0 || signs == 255)
        {
            Require(output.Size() == 0, "Uniform cube creates no output block");
            continue;
        }
        const auto* mesh = output.Find({0, 0, 0});
        Require(mesh && mesh->vertices.size() >= 3 && mesh->vertices.size() <= 15,
            "Mixed cube emits one to five triangles");
        Require(mesh->vertices.size() == mesh->normals.size() &&
                mesh->triangles.size() == mesh->vertices.size(),
            "Unwelded triangle soup owns complete normal/index arrays");
        for (std::size_t i = 0; i < mesh->vertices.size(); ++i)
        {
            const auto p = mesh->vertices[i];
            bool crossing = false;
            for (const auto& edge : kEdges)
                if (bool(signs & (1U << edge[0])) != bool(signs & (1U << edge[1])))
                {
                    const auto* a = kCorners[edge[0]];
                    const auto* c = kCorners[edge[1]];
                    const Vector3f midpoint{(3.5F + (a[0] + c[0]) * 0.5F) * 0.1F,
                        (3.5F + (a[1] + c[1]) * 0.5F) * 0.1F, (3.5F + (a[2] + c[2]) * 0.5F) * 0.1F};
                    crossing |= std::abs(p.x - midpoint.x) < 2e-6F &&
                        std::abs(p.y - midpoint.y) < 2e-6F && std::abs(p.z - midpoint.z) < 2e-6F;
                }
            Require(crossing && mesh->triangles[i] == static_cast<std::int32_t>(i),
                "Vertex lies on a sign-changing edge and index is sequential");
            const auto n = mesh->normals[i];
            Near(n.x * n.x + n.y * n.y + n.z * n.z, 1);
        }
    }

    TsdfLayer input(0.1F);
    for (int x = -1; x <= 0; ++x)
        for (int y = -1; y <= 0; ++y)
            for (int z = -1; z <= 0; ++z)
            {
                auto& b = input.Allocate({x, y, z});
                b.weight.fill(1);
                for (int i = 0; i < 512; ++i)
                    b.distance_m[i] = z * 0.8F + (i % 8 + 0.5F) * 0.1F - 0.02F;
            }
    MeshLayer output(0.1F);
    MeshExtractor().UpdateAll(input, output);
    Require(
        output.Size() == 4, "Plane creates four owner blocks across negative/positive XY seams");
    std::size_t triangles = 0;
    for (const auto& entry : output.GetBlocks())
    {
        triangles += entry.second.triangles.size() / 3;
        for (auto p : entry.second.vertices)
            Near(p.z, 0.02F);
        for (auto n : entry.second.normals)
        {
            Near(n.x, 0);
            Near(n.y, 0);
            Near(n.z, 1);
        }
    }
    Require(
        triangles == 450, "Cross-block plane covers all 15 by 15 cubes with consistent winding");

    // The interpolation threshold changes the surface from a midpoint to the
    // linear crossing; check geometry rather than reproducing the case table.
    for (bool midpoint : {false, true})
    {
        TsdfLayer small(0.1F);
        auto& b = small.Allocate({0, 0, 0});
        b.weight.fill(1);
        for (int i = 0; i < 512; ++i)
            b.distance_m[i] = i % 8 < 4 ? -2e-5F : (midpoint ? 6e-5F : 1.8e-4F);
        MeshLayer mesh(0.1F);
        MeshExtractor({1e-4F, false}).UpdateAll(small, mesh);
        Require(mesh.Size() == 1, "Small distance difference emits a plane");
        for (auto p : mesh.Find({0, 0, 0})->vertices)
            Near(p.z, midpoint ? 0.4F : 0.36F);
    }
}

void TestState()
{
    TsdfLayer input(0.1F);
    auto& b = input.Allocate({-1, 0, 0});
    b.weight.fill(1);
    for (int i = 0; i < 512; ++i)
        b.distance_m[i] = (i % 8 + 0.5F) * 0.1F - 0.4F;
    MeshLayer output(0.1F);
    MeshExtractor extractor;
    const auto first = extractor.Update(input, {{2, 0, 0}, {-1, 0, 0}, {-1, 0, 0}}, output);
    Require(first.processed_blocks == std::vector<Index3D>{{-1, 0, 0}, {-1, 0, 0}},
        "Missing input skipped and duplicate order retained");
    const auto saved = output.CopyUpdates({{-1, 0, 0}, {2, 0, 0}});
    Require(!saved[0].removed && saved[1].removed && !saved[0].block.vertices.empty(),
        "Snapshots include owned payload and missing tombstone");
    b.distance_m.fill(1);
    extractor.UpdateAll(input, output);
    Require(output.Size() == 1 && output.Find({-1, 0, 0})->vertices.empty(),
        "Previously populated mesh remains allocated and empty");
    extractor.UpdateAll(input, output);
    Require(output.Size() == 1, "Repeated empty update stable");
    output.ApplyUpdates(saved);
    input.Erase({-1, 0, 0});
    extractor.Update(input, {{-1, 0, 0}}, output);
    Require(!output.Find({-1, 0, 0})->vertices.empty(),
        "Missing source does not implicitly remove mesh");
    input.Clear();
    output.Clear();
    output.ApplyUpdates(saved);
    Require(output.Size() == 1 && !saved[0].block.vertices.empty(),
        "Deep snapshot survives both source and output clear");
    Fails(
        [&]
        {
            MeshLayer wrong(0.2F);
            extractor.UpdateAll(input, wrong);
        });
    Fails([] { MeshExtractor({-1, true}); });
    Fails([] { MeshExtractor({std::numeric_limits<float>::quiet_NaN(), true}); });

    TsdfLayer thresholds(0.1F);
    auto& t = thresholds.Allocate({0, 0, 0});
    t.weight.fill(1e-4F);
    for (int i = 0; i < 512; ++i)
        t.distance_m[i] = (i % 8 < 4 ? -0.01F : 0.01F);
    MeshLayer target(0.1F);
    extractor.UpdateAll(thresholds, target);
    Require(target.Size() == 1, "Minimum weight equality is observed");
    t.weight.fill(std::nextafter(1e-4F, 0.0F));
    extractor.UpdateAll(thresholds, target);
    Require(target.Find({0, 0, 0})->vertices.empty(), "Weight below cutoff clears prior output");
    t.weight.fill(1);
    for (int i = 0; i < 512; ++i)
        t.distance_m[i] = (i % 8 < 4 ? -0.51F : 0.51F);
    target.Clear();
    extractor.UpdateAll(thresholds, target);
    Require(target.Size() == 0, "Far-only sign changes fail block prefilter");
    t.distance_m[0] = 0.5F;
    extractor.UpdateAll(thresholds, target);
    Require(target.Size() == 1, "Block cutoff includes equality");
    t.distance_m[0] = std::numeric_limits<float>::quiet_NaN();
    t.weight.fill(std::numeric_limits<float>::quiet_NaN());
    target.Clear();
    extractor.UpdateAll(thresholds, target);
    Require(target.Size() == 0, "NaN does not pass block prefilter");

    TsdfLayer extreme(0.1F);
    auto& e = extreme.Allocate({std::numeric_limits<std::int32_t>::max(), 0, 0});
    e.weight.fill(1);
    for (int i = 0; i < 512; ++i)
        e.distance_m[i] = i % 8 < 4 ? -0.01F : 0.01F;
    MeshLayer extreme_mesh(0.1F);
    MeshExtractor({1e-4F, false}).UpdateAll(extreme, extreme_mesh);
    Require(extreme_mesh.Size() == 1,
        "Positive neighbor outside int32 domain is missing without signed overflow");
}

void Weld()
{
    MeshBlock b;
    b.vertices = {{-0.0009F, 0, 0}, {0, 0, 0}, {17.191F, 0, 0}, {0, 0.001F, 0}};
    b.normals = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {1, 1, 0}};
    b.colors = {{1, 2, 3}, {4, 5, 6}, {7, 8, 9}, {10, 11, 12}};
    b.triangles = {0, 1, 2, 2, 3, 0};
    WeldVertices(b);
    Require(b.vertices.size() == 2 && b.colors[0] == Rgb8{1, 2, 3} && b.colors[1] == Rgb8{7, 8, 9},
        "Truncation through zero and hash collision keep first color");
    Require(b.triangles == std::vector<std::int32_t>{0, 0, 1, 1, 1, 0},
        "Collision keeps degenerate face topology and remaps every index");
    Near(b.normals[0].x, 1);
    Near(b.normals[1].z, 1);
    MeshBlock large;
    large.vertices.resize(2560);
    large.normals.resize(2560);
    WeldVertices(large);
    Require(large.vertices.size() == 2560, "Capacity guard leaves mesh unwelded");
    large.vertices.pop_back();
    large.normals.pop_back();
    WeldVertices(large);
    Require(large.vertices.size() == 1, "Just below capacity still welds");
    MeshBlock invalid;
    invalid.vertices.resize(1);
    Fails([&] { WeldVertices(invalid); });
    invalid.normals.resize(1);
    invalid.triangles = {0, 0, 1};
    Fails([&] { WeldVertices(invalid); });
    Require(invalid.vertices.size() == 1, "Malformed index fails without modifying mesh");
    invalid.triangles.clear();
    invalid.vertices[0].x = std::numeric_limits<float>::infinity();
    Fails<std::domain_error>([&] { WeldVertices(invalid); });
    invalid.vertices[0].x = 2147483.75F;
    Fails<std::domain_error>([&] { WeldVertices(invalid); });
}

void AppearancePoints()
{
    ColorLayer colors(0.1F);
    auto& source = colors.Allocate({-1, 0, 0});
    for (int i = 0; i < 512; ++i)
        source.voxels[i].color = {
            std::uint8_t(i / 64), std::uint8_t(i / 8 % 8), std::uint8_t(i % 8)};
    MeshLayer mesh(0.1F);
    auto& b = mesh.Allocate({-1, 0, 0});
    b.vertices = {{-0.81F, -0.01F, 0}, {0.2F, 1, 1}, {-0.65F, 0.25F, 0.35F}};
    UpdateMeshColors(colors, {{-1, 0, 0}, {9, 0, 0}}, mesh);
    Require(b.colors == std::vector<Rgb8>{{0, 0, 0}, {7, 7, 7}, {1, 2, 3}},
        "Nearest same-block color truncates/clamps and ignores zero weights");
    colors.Clear();
    b.vertices.push_back({});
    UpdateMeshColors(colors, mesh);
    Require(b.colors[2] == Rgb8{1, 2, 3} && b.colors[3] == Rgb8{127, 127, 127},
        "Missing color retains old entries and initializes new entries gray");
    Fails(
        [&]
        {
            ColorLayer wrong(0.2F);
            UpdateMeshColors(wrong, mesh);
        });
    colors.Allocate({-1, 0, 0});
    b.vertices[0].x = std::numeric_limits<float>::quiet_NaN();
    Fails<std::domain_error>([&] { UpdateMeshColors(colors, mesh); });

    TsdfLayer tsdf(0.1F);
    auto& input = tsdf.Allocate({-1, 0, 0});
    input.weight.fill(1);
    input.distance_m.fill(0.11F);
    input.distance_m[0] = -0.1F;
    input.distance_m[1] = 0;
    input.weight[1] = 1e-4F;
    input.distance_m[2] = std::numeric_limits<float>::quiet_NaN();
    input.distance_m[3] = 0;
    input.weight[3] = std::numeric_limits<float>::quiet_NaN();
    input.red[0] = 5;
    input.green[0] = 6;
    input.blue[0] = 7;
    const auto points = ExtractSurfacePoints(
        tsdf, {{9, 0, 0}, {-1, 0, 0}, {-1, 0, 0}}, SurfacePointParams{-1, 1e-4F});
    Require(points.size() == 4 && points[0].color == Rgb8{5, 6, 7},
        "Point cutoff equality, repeated blocks, embedded RGB and NaN selection");
    Near(points[0].position.x, -0.75F);
    Near(points[0].position.z, 0.05F);
    Near(points[0].signed_distance_m, -0.1F);
    Require(ExtractSurfacePoints(tsdf).size() == 1, "Default point minimum weight remains one");
    Require(ExtractSurfacePoints(tsdf, SurfacePointParams{-1, 1e-4F}).size() == 2,
        "Full point extraction includes both threshold endpoints");
    Require(ExtractSurfacePoints(tsdf, SurfacePointParams{0, 0}).size() == 1,
        "Zero distance threshold selects exact surface");
    Fails(
        [&]
        {
            ExtractSurfacePoints(
                tsdf, SurfacePointParams{std::numeric_limits<float>::infinity(), 0});
        });
    tsdf.Clear();
    Require(points.size() == 4 && points[0].weight == 1, "Surface points own data after clear");
}
}  // namespace

int main(int argc, char** argv)
{
    try
    {
        Require(argc == 2, "Specify a surface test group");
        const std::string mode = argv[1];
        if (mode == "topology")
            Topology();
        else if (mode == "state")
            TestState();
        else if (mode == "weld")
            Weld();
        else if (mode == "appearance_points")
            AppearancePoints();
        else
            throw std::invalid_argument("Unknown group");
        std::cout << "PASS surface " << mode << '\n';
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
