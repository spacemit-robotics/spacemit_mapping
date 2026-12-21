// SPDX-License-Identifier: Apache-2.0
/**
 * @file files_internal.h
 * @brief Share bounded file access and replacement operations across map exporters.
 */

#ifndef FILES_INTERNAL_H
#define FILES_INTERNAL_H

#include <cstddef>
#include <filesystem>  // NOLINT(build/c++17): This target requires C++17.

namespace spacemit_mapping::detail
{
void ReplaceFile(const std::filesystem::path& path, const char* bytes, std::size_t count);
}

#endif  // FILES_INTERNAL_H
