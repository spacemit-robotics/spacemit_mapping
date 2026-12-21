// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_xyz_pcd.cpp
 * @brief Verify exported XYZ point coordinates and the PCD header.
 */

#include "spacemit_mapping/map_io/pcd.h"

#include <array>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <limits>
#include <stdexcept>

namespace
{

void Require(bool condition, const char* error)
{
    if (!condition)
        throw std::runtime_error(error);
}

struct OutputDirectory
{
    std::filesystem::path path;

    ~OutputDirectory()
    {
        if (!path.empty())
            std::filesystem::remove_all(path);
    }
};

std::string ReadBinary(const std::filesystem::path& path)
{
    std::ifstream stream(path, std::ios::binary);
    Require(stream.good(), "could not open exported PCD");
    return {std::istreambuf_iterator<char>(stream), {}};
}

}  // namespace

int main()
{
    using spacemit_mapping::DepthPointMap;
    using spacemit_mapping::ImageView;
    using spacemit_mapping::PinholeCamera;
    using spacemit_mapping::RigidTransform;
    using spacemit_mapping::Vector3f;
    using spacemit_mapping::WriteXyzPcd;
    DepthPointMap map({1.0F, 0.0F, 2.0F, 2});
    const PinholeCamera camera(3, 2, 1, 1, 0, 0);
    std::array<float, 7> depth{1, 0.5F, 1, 99, 0.5F, 0.5F, 0.5F};
    const ImageView<float> image(depth.data(), depth.size(), 3, 2, 4);
    RigidTransform pose;
    pose.translation.x = -0.25F;
    Require(map.Integrate(image, camera, pose) == 1, "pixel stride or Euclidean range ignored");
    depth[0] = 1.25F;
    pose.translation.x = -0.75F;
    Require(map.Integrate(image, camera, pose) == 1, "second observation lost");
    Require(map.Size() == 1, "same negative coordinate voxel must merge");
    map.ForEachPoint(
        [](Vector3f point)
        {
            Require(point.x == -0.5F && point.y == 0 && point.z == 1.125F,
                "export must retain the real centroid");
        });

    DepthPointMap invalid;
    const PinholeCamera small(3, 1, 1, 1, 0, 0);
    const std::array<float, 3> bad_depth{0, -1, std::numeric_limits<float>::quiet_NaN()};
    Require(invalid.Integrate({bad_depth.data(), bad_depth.size(), 3, 1}, small, {}) == 0,
        "invalid depth contributed an observation");

    auto directory_name =
        (std::filesystem::temp_directory_path() / "mapping-xyz-pcd-XXXXXX").string();
    Require(::mkdtemp(directory_name.data()) != nullptr, "cannot create output directory");
    const OutputDirectory directory{directory_name};
    const auto path = directory.path / "map.pcd";
    WriteXyzPcd(path, map, "map");
    const auto first = ReadBinary(path);
    const std::string header_end = "POINTS 1\nDATA binary\n";
    const auto header = first.find(header_end);
    Require(header != std::string::npos, "PCD header missing binary XYZ count");
    const auto payload = first.substr(header + header_end.size());
    const std::string expected("\0\0\0\xbf\0\0\0\0\0\0\x90\x3f", 12);
    Require(payload == expected, "binary PCD does not contain the expected XYZ bytes");

    bool refused = false;
    try
    {
        WriteXyzPcd(path, map, "map");
    }
    catch (const std::system_error&)
    {
        refused = true;
    }
    Require(refused && ReadBinary(path) == first, "export replaced an existing file");
    Require(std::distance(std::filesystem::directory_iterator(directory.path),
                std::filesystem::directory_iterator()) == 1,
        "failed write left a partial file");
}
