// SPDX-License-Identifier: Apache-2.0
/**
 * @file input_checks.h
 * @brief Reject inconsistent image and sensor dimensions before map updates.
 */

#ifndef INPUT_CHECKS_H
#define INPUT_CHECKS_H

#include "spacemit_mapping/core/image_view.h"

#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>

namespace spacemit_mapping::mapping_detail
{

template <class Pixel> void CheckImage(ImageView<Pixel> image, int width, int height)
{
    if (image.IsEmpty() || image.GetWidth() != std::size_t(width) ||
        image.GetHeight() != std::size_t(height))
        throw std::invalid_argument("Image dimensions disagree with calibration or mask");
}

template <class Pixel> void CheckNonempty(ImageView<Pixel> image)
{
    if (image.IsEmpty() || image.GetWidth() > std::size_t(std::numeric_limits<int>::max()) ||
        image.GetHeight() > std::size_t(std::numeric_limits<int>::max()))
        throw std::invalid_argument("Mapping image requires positive integer dimensions");
}

inline std::optional<std::int32_t> FloorCoordinate(float value)
{
    const double rounded = std::floor(double(value));
    if (!std::isfinite(rounded) || rounded < -2147483648.0 || rounded >= 2147483648.0)
        return std::nullopt;
    return static_cast<std::int32_t>(rounded);
}

}  // namespace spacemit_mapping::mapping_detail

#endif  // INPUT_CHECKS_H
