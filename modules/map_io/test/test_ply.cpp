// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_ply.cpp
 * @brief Verify exported PLY layouts and geometric attributes.
 */

#include "spacemit_mapping/map_io/ply.h"

#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unistd.h>

namespace
{
using spacemit_mapping::DistanceFieldState;
using spacemit_mapping::EsdfLayer;
using spacemit_mapping::Index3D;
using spacemit_mapping::MeshLayer;
using spacemit_mapping::TsdfLayer;
using spacemit_mapping::WriteDistancePly;
using spacemit_mapping::WriteMeshPly;
using spacemit_mapping::WriteSurfacePly;

void Require(bool pass, const char* message)
{
    if (!pass)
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
    throw std::runtime_error("Invalid PLY operation accepted");
}

std::string Contents(const std::filesystem::path& path)
{
    std::ifstream input(path, std::ios::binary);
    return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}

struct Parsed
{
    std::vector<std::string> properties;
    std::vector<std::vector<float>> vertices;
    std::vector<std::array<int, 3>> faces;
};

Parsed Parse(const std::filesystem::path& path)
{
    std::ifstream input(path);
    input.imbue(std::locale::classic());
    std::string line;
    Require(bool(std::getline(input, line)) && line == "ply", "Missing PLY marker");
    Parsed result;
    std::size_t vertices = 0, faces = 0;
    bool vertex_properties = false, ended = false;
    while (std::getline(input, line))
    {
        if (line == "end_header")
        {
            ended = true;
            break;
        }
        std::istringstream row(line);
        std::string token, name, type;
        row >> token;
        if (token == "element")
        {
            row >> name;
            vertex_properties = name == "vertex";
            if (vertex_properties)
                row >> vertices;
            else if (name == "face")
                row >> faces;
        }
        if (token == "property" && vertex_properties)
        {
            row >> type >> name;
            result.properties.push_back(name);
        }
    }
    Require(ended, "Truncated PLY header");
    for (std::size_t i = 0; i < vertices; ++i)
    {
        Require(bool(std::getline(input, line)), "Truncated PLY points");
        std::istringstream row(line);
        row.imbue(std::locale::classic());
        std::vector<float> values(result.properties.size());
        for (auto& value : values)
            Require(bool(row >> value), "Missing PLY scalar");
        std::string extra;
        Require(!(row >> extra), "Extra PLY scalar");
        result.vertices.push_back(std::move(values));
    }
    for (std::size_t i = 0; i < faces; ++i)
    {
        int count = 0;
        std::array<int, 3> triangle{};
        Require(bool(input >> count >> triangle[0] >> triangle[1] >> triangle[2]) && count == 3,
            "Malformed PLY face");
        result.faces.push_back(triangle);
    }
    return result;
}

void Geometry(const std::filesystem::path& dir)
{
    TsdfLayer first(0.125F), second(0.125F);
    const Index3D a{-1, 0, 0}, b{1, 0, 0};
    first.Allocate(b);
    first.Allocate(a);
    second.Allocate(a);
    second.Allocate(b);
    for (auto* layer : {&first, &second})
        for (auto index : {a, b})
        {
            auto& block = *layer->Find(index);
            block.weight[0] = 2;
            block.distance_m[0] = 0.1F;
            block.red[0] = 73;
            block.green[0] = 19;
            block.blue[0] = 253;
            block.weight[1] = 2;
            block.distance_m[1] = 1;  // Excluded outside the distance band.
        }
    WriteSurfacePly(dir / "surface-a.ply", first);
    WriteSurfacePly(dir / "surface-b.ply", second);
    Require(Contents(dir / "surface-a.ply") == Contents(dir / "surface-b.ply"),
        "Surface export depends on hash insertion order");
    auto points = Parse(dir / "surface-a.ply");
    Require(points.vertices.size() == 2 &&
            points.properties ==
                std::vector<std::string>{"x", "y", "z", "tsdf", "weight", "red", "green", "blue"},
        "Surface properties/count differ");
    Require(points.vertices[0][0] == -0.9375F && points.vertices[1][0] == 1.0625F &&
            points.vertices[0][5] == 73 && points.vertices[0][7] == 253,
        "Surface coordinates/colors differ");
    const float original = 0.1F;
    Require(std::memcmp(&points.vertices[0][3], &original, 4) == 0,
        "PLY float precision does not preserve the source value");
    MeshLayer mesh(0.125F);
    auto& left = mesh.Allocate({-1, 0, 0});
    auto& right = mesh.Allocate({1, 0, 0});
    left.vertices = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
    left.triangles = {0, 1, 2};
    right.vertices = {{0, 0, 1}, {1, 0, 1}, {0, 1, 1}};
    right.normals = {{0, 0, 1}, {0, 0, 1}, {0, 0, 1}};
    right.colors = {{1, 2, 3}, {4, 5, 6}, {7, 8, 9}};
    right.triangles = {2, 1, 0};
    WriteMeshPly(dir / "mesh.ply", mesh, true);
    auto output = Parse(dir / "mesh.ply");
    Require(output.vertices.size() == 6 &&
            output.faces == std::vector<std::array<int, 3>>{{0, 1, 2}, {5, 4, 3}},
        "Cross-block mesh face offsets differ");
    Require(output.vertices[0][3] == 0 && output.vertices[0][6] == 180 &&
            output.vertices[3][5] == 1 && output.vertices[3][6] == 1,
        "Mesh default/explicit normals or RGB differ");
    WriteMeshPly(dir / "mesh-default.ply", mesh);
    Require(Parse(dir / "mesh-default.ply").properties.size() == 6, "Normals must remain optional");
}

void Distance(const std::filesystem::path& dir)
{
    EsdfLayer layer(0.125F);
    auto& block = layer.Allocate({-1, 0, 0});
    block.observed[0] = 1;
    block.squared_distance_vox[0] = 4;
    block.inside[0] = 1;
    block.observed[1] = 1;
    block.squared_distance_vox[1] = 9;
    block.observed[2] = 1;
    block.squared_distance_vox[2] = 0;
    block.inside[2] = 1;
    WriteDistancePly(dir / "distance.ply", layer);
    auto output = Parse(dir / "distance.ply");
    Require(output.vertices.size() == 3 &&
            output.vertices[0] == std::vector<float>{-0.9375F, 0.0625F, 0.0625F, -0.25F} &&
            output.vertices[1][3] == 0.375F,
        "Distance sign/coordinates differ");
    Require(std::signbit(output.vertices[2][3]), "Inside zero distance sign was lost");
    DistanceFieldState state;
    state.voxel_size_m = 0.125F;
    state.slice = layer.CopyUpdates({{-1, 0, 0}});
    state.slice_output_m = 0.37F;
    WriteDistancePly(dir / "slice.ply", state, true);
    output = Parse(dir / "slice.ply");
    Require(output.vertices[0][2] == 0.37F && output.vertices[1][2] == 0.37F,
        "Slice export ignored the actual output height");
    WriteDistancePly(dir / "empty.ply", EsdfLayer(0.125F));
    Require(Parse(dir / "empty.ply").vertices.empty(), "Empty distance export must be valid");
}

void Failure(const std::filesystem::path& dir)
{
    const auto path = dir / "existing.ply";
    {
        std::ofstream out(path);
        out << "keep me";
    }
    MeshLayer bad(0.125F);
    auto& block = bad.Allocate({0, 0, 0});
    block.vertices = {{0, 0, 0}};
    block.triangles = {0, 1, 0};
    Rejects([&] { WriteMeshPly(path, bad); });
    Require(Contents(path) == "keep me", "Invalid mesh replaced previous file");
    block.triangles.clear();
    block.vertices[0].x = std::numeric_limits<float>::quiet_NaN();
    Rejects([&] { WriteMeshPly(path, bad); });
    Require(Contents(path) == "keep me", "Nonfinite mesh replaced previous file");
    EsdfLayer distance(0.125F);
    distance.Allocate({0, 0, 0}).observed[0] = 1;
    distance.Find({0, 0, 0})->squared_distance_vox[0] = -1;
    Rejects([&] { WriteDistancePly(path, distance); });
    Require(Contents(path) == "keep me", "Invalid squared distance replaced previous file");
    const auto blocked = dir / "blocked";
    Require(std::filesystem::create_directory(blocked), "Create blocked output fixture");
    Rejects([&] { WriteSurfacePly(blocked, TsdfLayer(0.125F)); });
    Require(std::distance(std::filesystem::directory_iterator(dir),
                std::filesystem::directory_iterator{}) == 2,
        "PLY write failure left a temporary file");
}
}  // namespace

int main(int argc, char** argv)
{
    const auto dir = std::filesystem::temp_directory_path() /
        ("spacemit_mapping-ply-" + std::to_string(::getpid()));
    bool owned = false;
    try
    {
        Require(argc == 2, "Choose PLY group");
        owned = std::filesystem::create_directory(dir);
        Require(owned, "Use a fresh PLY test directory");
        const std::string group = argv[1];
        if (group == "geometry")
            Geometry(dir);
        else if (group == "distance")
            Distance(dir);
        else if (group == "failure")
            Failure(dir);
        else
            throw std::invalid_argument("Unknown PLY test group");
        std::filesystem::remove_all(dir);
        std::cout << "PASS PLY " << group << '\n';
    }
    catch (const std::exception& error)
    {
        if (owned)
            std::filesystem::remove_all(dir);
        std::cerr << error.what() << '\n';
        return 1;
    }
}
