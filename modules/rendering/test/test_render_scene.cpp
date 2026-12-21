// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_render_scene.cpp
 * @brief Verify construction and visibility of scene geometry.
 */

#include "spacemit_mapping/rendering/scene.h"
#include "spacemit_mapping/surface/topology.h"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace
{
using spacemit_mapping::CubeTriangleEdges;
using spacemit_mapping::EsdfLayer;
using spacemit_mapping::Index3D;
using spacemit_mapping::TsdfLayer;
using spacemit_mapping::rendering::DistanceCells;
using spacemit_mapping::rendering::Generator;
using spacemit_mapping::rendering::GridOptions;
using spacemit_mapping::rendering::IsBlockVisible;
using spacemit_mapping::rendering::kIdentityMatrix;
using spacemit_mapping::rendering::Primitive;
using spacemit_mapping::rendering::SurfaceMesh;
using spacemit_mapping::rendering::SurfacePoints;
using spacemit_mapping::rendering::TsdfGrid;

void Require(bool value, const char* message)
{
    if (!value)
        throw std::runtime_error(message);
}

template <class Action> void Rejects(Action action)
{
    try
    {
        action();
    }
    catch (const std::exception&)
    {
        return;
    }
    throw std::runtime_error("Invalid scene input accepted");
}
}  // namespace

int main()
{
    try
    {
        TsdfLayer layer(0.125F);
        auto& first = layer.Allocate({0, 0, 0});
        auto& next = layer.Allocate({1, 0, 0});
        for (auto* b : {&first, &next})
            for (int i = 0; i < 512; ++i)
            {
                b->weight[i] = 2;
                b->distance_m[i] = (float(i % 8) - 3.5F) * 0.125F;
                b->color_weight[i] = 1;
                b->red[i] = 23;
                b->green[i] = 97;
                b->blue[i] = 211;
            }
        auto points = SurfacePoints(layer, {{0, 0, 0}, {9, 9, 9}}, {});
        Require(points.size() == 2 && points[0].vertices.size() == 128 && points[1].removed,
            "Surface point selection or tombstone differs");
        Require(points[0].vertices[0].rgba == 0xffd36117U, "RGBA packing differs");
        Require(points[0].vertices[0].position.x == 0.0625F &&
                points[0].vertices[0].position.z == 0.4375F,
            "Surface point centers differ");
        auto grid = TsdfGrid(layer, {{1, 0, 0}}, Generator::kSurfacePoints);
        bool found_owner = false;
        for (const auto& update : grid)
            if (update.index == Index3D{0, 0, 0})
            {
                found_owner = true;
                Require(update.grid.size() == 729 && update.grid[8 * 81].weight == 2,
                    "Cross-block halo missing");
            }
        Require(found_owner, "Changed block must include negative point-halo owner");
        const auto band_grid = TsdfGrid(layer, {{1, 0, 0}}, Generator::kSurfaceBand);
        Require(band_grid.size() == 1 && band_grid[0].primitive == Primitive::kPoints,
            "Band generation must not expand unrelated halo owners");
        Rejects([&] { TsdfGrid(layer, {}, Generator::kOccupiedSlice, GridOptions{1, 1, 2, 1}); });
        auto mesh = SurfaceMesh(layer, {{0, 0, 0}}, 1);
        std::size_t count = 0;
        for (const auto& update : mesh)
            for (const auto& v : update.vertices)
            {
                ++count;
                Require(
                    v.position.z == 0.5F && v.rgba == 0xffd36117U, "Mesh crossing/color differs");
            }
        Require(count > 0 && count % 3 == 0, "No triangle geometry generated");
        layer.Erase({1, 0, 0});
        grid = TsdfGrid(layer, {{1, 0, 0}}, Generator::kMesh);
        found_owner = false;
        for (const auto& update : grid)
            if (update.index == Index3D{0, 0, 0})
            {
                found_owner = true;
                Require(update.grid[8 * 81].weight == 0, "Deleted neighbor halo remained stale");
            }
        Require(found_owner, "Mesh dependency closure omitted surviving owner");
        EsdfLayer field(0.125F);
        auto& block = field.Allocate({-1, 0, 0});
        block.observed[0] = 1;
        block.squared_distance_vox[0] = 4;
        auto distance = DistanceCells(field, {{-1, 0, 0}}, 1);
        Require(distance[0].vertices.size() == 1 && distance[0].vertices[0].position.x == -0.9375F,
            "Distance geometry differs");
        Require(distance[0].vertices[0].rgba == (0xffff0000U | ((255U - 63U) << 8) | 63U),
            "Distance palette differs");
        Require(IsBlockVisible({0, 0, 0}, 0.125F, kIdentityMatrix) &&
                !IsBlockVisible({9, 9, 9}, 0.125F, kIdentityMatrix),
            "Frustum block test differs");
        Rejects([&] { SurfacePoints(layer, {{0, 0, 0}}, {0, 0.125F}); });
        Rejects([&] { DistanceCells(field, {}, std::numeric_limits<float>::quiet_NaN()); });
        for (unsigned c = 0; c < 256; ++c)
        {
            const auto* edges = CubeTriangleEdges(std::uint8_t(c));
            int count = 0;
            while (count < 16 && edges[count] >= 0)
            {
                Require(edges[count] < 12, "Invalid topology edge");
                ++count;
            }
            Require(count <= 15 && count % 3 == 0, "Invalid topology row");
        }
        std::cout << "PASS rendering scene and shared topology\n";
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
