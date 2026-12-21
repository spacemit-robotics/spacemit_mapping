// SPDX-License-Identifier: Apache-2.0
/**
 * @file camera.h
 * @brief Project and unproject pixels using pinhole camera intrinsics.
 */

#ifndef CAMERA_H
#define CAMERA_H

#include "spacemit_mapping/core/types.h"

namespace spacemit_mapping
{

struct Pixel2f
{
    float u = 0;
    float v = 0;
};

struct Pixel2i
{
    int u = 0;
    int v = 0;
};

Pixel2f PixelCenter(Pixel2i pixel);
// Floor image-plane coordinates, including negative values; invalid inputs throw.
Pixel2i PixelIndex(Pixel2f pixel);

// Keep trivial accessors inline for use inside per-voxel projection loops.
class PinholeCamera
{
public:
    PinholeCamera(int width, int height, float fx, float fy, float cx, float cy);

    int GetWidth() const noexcept { return width_; }

    int GetHeight() const noexcept { return height_; }

    float GetFx() const noexcept { return fx_; }

    float GetFy() const noexcept { return fy_; }

    float GetCx() const noexcept { return cx_; }

    float GetCy() const noexcept { return cy_; }

    // Positive camera Z; minimum_z is an optional inclusive near limit.
    // All failed projections leave the output unchanged.
    bool Project(const Vector3f& point, Pixel2f* pixel, bool check_viewport = true,
        float minimum_z = 0) const;
    bool Project(const Vector3f& point, Pixel2i* pixel, bool check_viewport = true,
        float minimum_z = 0) const;
    Vector3f Unproject(Pixel2f pixel, float depth_z_m) const;
    Vector3f Unproject(Pixel2i pixel, float depth_z_m) const;

private:
    int width_;
    int height_;
    float fx_, fy_, cx_, cy_;
};

}  // namespace spacemit_mapping

#endif  // CAMERA_H
