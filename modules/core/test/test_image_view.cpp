// SPDX-License-Identifier: Apache-2.0
/**
 * @file test_image_view.cpp
 * @brief Verify borrowed image bounds, strides and invalid inputs.
 */

#include "spacemit_mapping/core/image_view.h"
#include "spacemit_mapping/core/types.h"

#include <cstddef>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace
{

void Require(bool condition, const char* message)
{
    if (!condition)
        throw std::runtime_error(message);
}

template <class Error, class Action> void RequireThrows(Action action)
{
    try
    {
        action();
    }
    catch (const Error&)
    {
        return;
    }
    throw std::runtime_error("Expected view contract exception");
}

}  // namespace

int main()
{
    try
    {
        using spacemit_mapping::ImageView;
        float pixels[] = {1, 2, -999, -999, 3, 4};
        const ImageView<float> image(pixels, 6, 2, 2, 4);
        Require(image.At(1, 1) == 4 && image.Row(1) == pixels + 4, "Padded row addressing");
        Require(image.GetWidth() == 2 && image.GetHeight() == 2 && image.GetRowStride() == 4,
            "Dimensions and stride are in pixel elements");
        const auto borrowed_copy = image;
        pixels[4] = 9;
        Require(borrowed_copy.At(0, 1) == 9, "A copied view still borrows the owner's data");
        RequireThrows<std::out_of_range>([&] { image.At(2, 0); });
        RequireThrows<std::out_of_range>([&] { image.Row(2); });
        RequireThrows<std::out_of_range>([&] { image.At(0, 2); });
        const ImageView<float> packed(pixels, 6, 3, 2);
        Require(packed.GetRowStride() == 3 && packed.At(2, 1) == 4, "Default contiguous stride");

        const ImageView<float> empty;
        const ImageView<float> explicit_empty(nullptr, 0, 0, 0);
        Require(empty.IsEmpty() && explicit_empty.GetData() == nullptr, "Canonical empty view");
        RequireThrows<std::out_of_range>([&] { empty.Row(0); });
        RequireThrows<std::invalid_argument>([] { ImageView<float>(nullptr, 1, 1, 1); });
        RequireThrows<std::invalid_argument>([&] { ImageView<float>(pixels, 5, 2, 2, 4); });
        RequireThrows<std::invalid_argument>([&] { ImageView<float>(pixels, 6, 3, 2, 2); });
        RequireThrows<std::invalid_argument>([&] { ImageView<float>(pixels, 6, 0, 2); });
        RequireThrows<std::invalid_argument>([&] { ImageView<float>(pixels, 6, 0, 0); });
        RequireThrows<std::invalid_argument>([] { ImageView<float>(nullptr, 0, 0, 0, 1); });
        RequireThrows<std::overflow_error>(
            [&]
            {
                ImageView<float>(pixels, std::numeric_limits<std::size_t>::max(), 2,
                    std::numeric_limits<std::size_t>::max(), 4);
            });
        const spacemit_mapping::Rgb8 rgb[] = {{1, 2, 3}, {4, 5, 6}};
        const ImageView<spacemit_mapping::Rgb8> color(rgb, 2, 2, 1);
        Require(color.At(1, 0) == spacemit_mapping::Rgb8{4, 5, 6},
            "RGB pixel stride is not byte stride");
        std::cout << "PASS image ownership, padding, bounds and overflow contracts\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
