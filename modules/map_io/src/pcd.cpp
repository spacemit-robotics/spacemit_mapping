// SPDX-License-Identifier: Apache-2.0
/**
 * @file pcd.cpp
 * @brief Write XYZ point clouds in the PCD file format.
 */

#include "spacemit_mapping/map_io/pcd.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <system_error>
#include <utility>
#include <unistd.h>

namespace spacemit_mapping
{
namespace
{

class TemporaryFile
{
public:
    explicit TemporaryFile(std::string path) : path_(std::move(path))
    {
        const int fd = ::mkstemp(path_.data());
        if (fd < 0)
            throw std::system_error(errno, std::generic_category(), "Create PCD temporary file");
        stream_ = ::fdopen(fd, "wb");
        if (!stream_)
        {
            const int error = errno;
            ::close(fd);
            ::unlink(path_.c_str());
            throw std::system_error(error, std::generic_category(), "Open PCD temporary file");
        }
    }

    ~TemporaryFile()
    {
        if (stream_)
            std::fclose(stream_);
        ::unlink(path_.c_str());
    }

    TemporaryFile(const TemporaryFile&) = delete;
    TemporaryFile& operator=(const TemporaryFile&) = delete;

    void Write(const void* data, std::size_t size)
    {
        if (std::fwrite(data, 1, size, stream_) != size)
            throw std::system_error(errno, std::generic_category(), "Write PCD");
    }

    void Publish(const std::filesystem::path& output)
    {
        const int result = std::fclose(stream_);
        stream_ = nullptr;
        if (result != 0)
            throw std::system_error(errno, std::generic_category(), "Close PCD before publication");
        if (::link(path_.c_str(), output.c_str()) != 0)
            throw std::system_error(errno, std::generic_category(), "Publish fresh PCD");
    }

private:
    std::string path_;
    FILE* stream_ = nullptr;
};

std::array<unsigned char, 12> BinaryXyz(Vector3f point)
{
    static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
    const std::array<float, 3> coordinates{point.x, point.y, point.z};
    std::array<unsigned char, 12> bytes{};
    for (std::size_t axis = 0; axis < coordinates.size(); ++axis)
    {
        std::uint32_t word = 0;
        std::memcpy(&word, &coordinates[axis], sizeof(word));
        for (std::size_t byte = 0; byte < sizeof(word); ++byte)
            bytes[axis * sizeof(word) + byte] = static_cast<unsigned char>(word >> (8 * byte));
    }
    return bytes;
}

}  // namespace

void WriteXyzPcd(
    const std::filesystem::path& path, const DepthPointMap& map, const std::string& frame_id)
{
    if (path.filename().empty() || path.filename() == "." || path.filename() == ".." ||
        path.native().find('\0') != std::string::npos)
        throw std::invalid_argument("PCD output must name a file in an existing directory");
    if (frame_id.empty() ||
        std::any_of(
            frame_id.begin(), frame_id.end(), [](unsigned char c) { return c < 32 || c == 127; }))
        throw std::invalid_argument("PCD requires a valid frame ID");
    if (map.Size() == 0)
        throw std::invalid_argument("Cannot export an empty XYZ point map");

    std::ostringstream header;
    header.imbue(std::locale::classic());
    header << "# .PCD v0.7 - Point Cloud Data file format\n# frame_id: " << frame_id
            << "\n# voxel_size_m: " << map.GetOptions().voxel_size_m
            << "\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH "
            << map.Size() << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << map.Size()
            << "\nDATA binary\n";
    TemporaryFile file(path.string() + ".partial-XXXXXX");
    const auto contents = header.str();
    file.Write(contents.data(), contents.size());
    map.ForEachPoint(
        [&file](Vector3f point)
        {
            const auto bytes = BinaryXyz(point);
            file.Write(bytes.data(), bytes.size());
        });
    file.Publish(path);
}

}  // namespace spacemit_mapping
