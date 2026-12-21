// SPDX-License-Identifier: Apache-2.0
/**
 * @file masks.cpp
 * @brief Create and filter image masks for selective depth and color integration.
 */

#include "spacemit_mapping/mapping/masks.h"
#include "input_checks.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace spacemit_mapping
{

ImageBox ClipImageBox(ImageBox box, int width, int height)
{
    if (width <= 0 || height <= 0)
        throw std::invalid_argument("Image box needs positive dimensions");
    return {std::max(box.left, 0), std::max(box.top, 0), std::min(box.right, width - 1),
        std::min(box.bottom, height - 1)};
}

std::vector<std::uint8_t> CleanMask(ImageView<std::uint8_t> mask, int minimum_area)
{
    mapping_detail::CheckNonempty(mask);
    const auto width = mask.GetWidth(), height = mask.GetHeight();
    std::vector<std::uint8_t> result(width * height);
    if (minimum_area <= 0)
    {
        for (std::size_t y = 0; y < height; ++y)
            std::copy_n(mask.Row(y), width, result.begin() + y * width);
        return result;
    }
    if (width % 2 || height % 2)
        throw std::invalid_argument("Mask filtering requires even dimensions");
    const auto columns = width / 2, rows = height / 2;
    std::vector<std::uint8_t> reduced(columns * rows), visited(columns * rows);
    for (std::size_t y = 0; y < rows; ++y)
        for (std::size_t x = 0; x < columns; ++x)
            reduced[y * columns + x] = mask.Row(2 * y)[2 * x] ? 255 : 0;

    std::vector<std::size_t> component;
    for (std::size_t start = 0; start < reduced.size(); ++start)
    {
        if (!reduced[start] || visited[start])
            continue;
        component.clear();
        component.push_back(start);
        visited[start] = 1;
        for (std::size_t head = 0; head < component.size(); ++head)
        {
            const auto current = component[head], x = current % columns, y = current / columns;
            const auto visit = [&](std::size_t next)
            {
                if (!visited[next] && reduced[next])
                {
                    visited[next] = 1;
                    component.push_back(next);
                }
            };
            if (x > 0)
                visit(current - 1);
            if (x + 1 < columns)
                visit(current + 1);
            if (y > 0)
                visit(current - columns);
            if (y + 1 < rows)
                visit(current + columns);
        }
        if (component.size() < std::size_t(minimum_area / 4))
            for (auto i : component)
                reduced[i] = 0;
    }
    for (std::size_t y = 0; y < height; ++y)
        for (std::size_t x = 0; x < width; ++x)
            result[y * width + x] = reduced[y / 2 * columns + x / 2];
    return result;
}

std::vector<std::uint8_t> MaskFromBoxes(
    ImageView<float> depth, const std::vector<ImageBox>& boxes, float mode_proximity_m)
{
    mapping_detail::CheckNonempty(depth);
    if (!(mode_proximity_m >= 0) || !std::isfinite(mode_proximity_m))
        throw std::invalid_argument("Mask mode proximity must be finite and nonnegative");
    const auto width = depth.GetWidth(), height = depth.GetHeight();
    std::vector<std::uint8_t> result(width * height);
    for (auto source : boxes)
    {
        const auto box = ClipImageBox(source, static_cast<int>(width), static_cast<int>(height));
        if (box.left > box.right || box.top > box.bottom)
            continue;
        std::array<std::size_t, 100> counts{};
        for (int y = box.top; y <= box.bottom; ++y)
            for (int x = box.left; x <= box.right; ++x)
            {
                const float value = depth.Row(y)[x];
                if (value > 1 && value < 10)
                    ++counts[static_cast<int>(99 * (value - 1) / 9)];
            }
        int mode = 0;
        for (int i = 0; i < 100; ++i)
            if (counts[i] >= counts[mode])
                mode = i;
        if (counts[mode] == 0)
            continue;
        const float center = float(mode) * 9 / 99 + 1;
        for (int y = box.top; y <= box.bottom; ++y)
            for (int x = box.left; x <= box.right; ++x)
                if (std::abs(depth.Row(y)[x] - center) < mode_proximity_m)
                    result[std::size_t(y) * width + x] = 255;
    }
    return result;
}

}  // namespace spacemit_mapping
