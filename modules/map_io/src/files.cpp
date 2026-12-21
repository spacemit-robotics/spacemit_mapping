// SPDX-License-Identifier: Apache-2.0
/**
 * @file files.cpp
 * @brief Read and replace bounded map archives on disk.
 */

#include "spacemit_mapping/map_io/archive.h"
#include "files_internal.h"

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <fcntl.h>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <system_error>
#include <unistd.h>

namespace spacemit_mapping
{
namespace detail
{
void ReplaceFile(const std::filesystem::path& path, const char* bytes, std::size_t size)
{
    auto pattern = path.string() + ".tmp.XXXXXX";
    std::vector<char> temporary(pattern.begin(), pattern.end());
    temporary.push_back(0);
    int file = ::mkstemp(temporary.data());
    if (file < 0)
        throw std::system_error(errno, std::generic_category(), "Create map temporary file");
    try
    {
        std::size_t offset = 0;
        while (offset < size)
        {
            const auto count = ::write(file, bytes + offset,
                std::min(size - offset, std::size_t(std::numeric_limits<ssize_t>::max())));
            if (count < 0 && errno == EINTR)
                continue;
            if (count <= 0)
                throw std::system_error(
                    count < 0 ? errno : EIO, std::generic_category(), "Write map file");
            offset += static_cast<std::size_t>(count);
        }
        const int closing = file;
        file = -1;
        if (::close(closing) != 0)
            throw std::system_error(errno, std::generic_category(), "Close map file");
        if (::rename(temporary.data(), path.c_str()) != 0)
            throw std::system_error(errno, std::generic_category(), "Replace map file");
    }
    catch (...)
    {
        if (file >= 0)
            ::close(file);
        ::unlink(temporary.data());
        throw;
    }
}
}  // namespace detail

void WriteMapFile(const std::filesystem::path& path, const MapState& state)
{
    const auto bytes = EncodeMap(state);
    detail::ReplaceFile(path, reinterpret_cast<const char*>(bytes.data()), bytes.size());
}

void WriteMapFile(const std::filesystem::path& path, const MultiMapState& state)
{
    const auto bytes = EncodeMap(state);
    detail::ReplaceFile(path, reinterpret_cast<const char*>(bytes.data()), bytes.size());
}

MapArchive ReadMapFile(const std::filesystem::path& path, DecodeLimits limits)
{
    std::ifstream input(path, std::ios::binary | std::ios::ate);
    if (!input)
        throw std::runtime_error("Cannot open map file");
    const auto length = input.tellg();
    if (length < 0 || static_cast<std::uint64_t>(length) > limits.maximum_file_bytes ||
        static_cast<std::uint64_t>(length) >
            std::uint64_t(std::numeric_limits<std::streamsize>::max()))
        throw std::invalid_argument("Map file exceeds size limit");
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(length));
    input.seekg(0);
    if (!input.read(
            reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(bytes.size())) ||
        input.peek() != std::char_traits<char>::eof() || input.bad())
        throw std::runtime_error("Map file read failed or length changed");
    return DecodeMap(bytes, limits);
}

}  // namespace spacemit_mapping
