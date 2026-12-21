// SPDX-License-Identifier: Apache-2.0
/**
 * @file split_images.cpp
 * @brief Separate depth and color observations using projected masks.
 */

#include "spacemit_mapping/mapping/masks.h"
#include "input_checks.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace spacemit_mapping
{

ColorSplit SplitColor(ImageView<Rgb8> image, ImageView<std::uint8_t> mask)
{
    mapping_detail::CheckNonempty(image);
    mapping_detail::CheckImage(
        mask, static_cast<int>(image.GetWidth()), static_cast<int>(image.GetHeight()));
    ColorSplit result;
    result.width = image.GetWidth();
    result.height = image.GetHeight();
    const auto count = result.width * result.height;
    result.background.resize(count);
    result.foreground.resize(count);
    result.overlay.resize(count);
    for (std::size_t y = 0; y < result.height; ++y)
        for (std::size_t x = 0; x < result.width; ++x)
        {
            const auto i = y * result.width + x;
            const auto color = image.Row(y)[x];
            const bool foreground = mask.Row(y)[x] != 0;
            if (foreground)
                result.foreground[i] = color;
            else
                result.background[i] = color;
            result.overlay[i] = color;
            if (foreground)
                result.overlay[i].red = 255;
        }
    return result;
}

DepthSplit SplitDepth(ImageView<float> depth, const PinholeCamera& depth_camera,
    ImageView<std::uint8_t> mask, const PinholeCamera& mask_camera,
    const RigidTransform& mask_from_depth, DepthSplitParams params)
{
    mapping_detail::CheckImage(depth, depth_camera.GetWidth(), depth_camera.GetHeight());
    mapping_detail::CheckImage(mask, mask_camera.GetWidth(), mask_camera.GetHeight());
    if (!(params.occlusion_threshold_m >= 0) || !std::isfinite(params.occlusion_threshold_m))
        throw std::invalid_argument("Occlusion threshold must be finite and nonnegative");
    const auto point = [&](int x, int y, float distance)
    {
        const Vector3f camera{
            (float(x) + 0.5F - depth_camera.GetCx()) / depth_camera.GetFx() * distance,
            (float(y) + 0.5F - depth_camera.GetCy()) / depth_camera.GetFy() * distance, distance};
        return TransformPoint(mask_from_depth, camera);
    };
    const auto mask_width = mask.GetWidth(), mask_height = mask.GetHeight();
    std::vector<float> closest(mask_width * mask_height, std::numeric_limits<float>::max());
    for (int y = 0; y < depth_camera.GetHeight(); ++y)
        for (int x = 0; x < depth_camera.GetWidth(); ++x)
        {
            const auto p = point(x, y, depth.Row(y)[x]);
            Pixel2i pixel;
            if (!mask_camera.Project(p, &pixel, true, 1.0e-4F))
                continue;
            const int first_y = std::max(0, pixel.v - 2), first_x = std::max(0, pixel.u - 2);
            // Use wide bounds to avoid overflow for extreme valid dimensions.
            const auto end_y =
                std::min(std::int64_t(mask_camera.GetHeight()), std::int64_t(pixel.v) + 3);
            const auto end_x =
                std::min(std::int64_t(mask_camera.GetWidth()), std::int64_t(pixel.u) + 3);
            for (std::int64_t py = first_y; py < end_y; ++py)
                for (std::int64_t px = first_x; px < end_x; ++px)
                {
                    auto& current = closest[std::size_t(py) * mask_width + std::size_t(px)];
                    current = std::min(current, p.z);
                }
        }
    DepthSplit result;
    result.width = depth.GetWidth();
    result.height = depth.GetHeight();
    const auto count = result.width * result.height;
    result.background.resize(count);
    result.foreground.resize(count);
    result.overlay.resize(count);
    for (int y = 0; y < depth_camera.GetHeight(); ++y)
        for (int x = 0; x < depth_camera.GetWidth(); ++x)
        {
            const auto i = std::size_t(y) * result.width + x;
            const float d = depth.Row(y)[x];
            const auto gray = std::isnan(d)
                ? std::uint8_t{0}
                : static_cast<std::uint8_t>(std::clamp(255.0F / 20.0F * d, 0.0F, 255.0F));
            result.overlay[i] = {gray, gray, gray};
            bool foreground = false;
            if (!std::isinf(d))
            {
                const auto p = point(x, y, d);
                Pixel2i pixel;
                if (mask_camera.Project(p, &pixel, true, 1.0e-4F))
                {
                    const bool occluded = closest[std::size_t(pixel.v) * mask_width + pixel.u] +
                            params.occlusion_threshold_m <
                        p.z;
                    foreground = mask.Row(pixel.v)[pixel.u] != 0 && !occluded;
                }
            }
            result.background[i] = foreground ? params.background_invalid : d;
            result.foreground[i] = foreground ? d : params.foreground_invalid;
            if (foreground)
                result.overlay[i].red = 255;
        }
    return result;
}

}  // namespace spacemit_mapping
