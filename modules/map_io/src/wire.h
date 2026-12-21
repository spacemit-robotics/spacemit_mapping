// SPDX-License-Identifier: Apache-2.0
/**
 * @file wire.h
 * @brief Serialize map fields in the explicit versioned wire order.
 */

#ifndef WIRE_H
#define WIRE_H

#include "spacemit_mapping/map_io/archive.h"

#include <array>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <type_traits>

namespace spacemit_mapping::detail
{

template <class T> struct VectorType : std::false_type
{
};

template <class T, class A> struct VectorType<std::vector<T, A>> : std::true_type
{
    using Element = T;
};

template <class T> struct ArrayType : std::false_type
{
};

template <class T, std::size_t N> struct ArrayType<std::array<T, N>> : std::true_type
{
};

template <class T> struct OptionalType : std::false_type
{
};

template <class T> struct OptionalType<std::optional<T>> : std::true_type
{
    using Element = T;
};

template <class T> struct UpdateType : std::false_type
{
};

template <class T> struct UpdateType<BlockUpdate<T>> : std::true_type
{
    using Block = T;
};

template <class T> constexpr std::size_t MinimumWireSize()
{
    if constexpr (std::is_arithmetic_v<T>)
        return sizeof(T);
    else if constexpr (std::is_same_v<T, Index3D> || std::is_same_v<T, Vector3f>)
        return 12;
    else if constexpr (std::is_same_v<T, Rgb8>)
        return 3;
    else if constexpr (std::is_same_v<T, TsdfBlock>)
        return 15 * kVoxelsPerBlock;
    else if constexpr (std::is_same_v<T, OccupancyBlock>)
        return 4 * kVoxelsPerBlock;
    else if constexpr (std::is_same_v<T, ColorBlock>)
        return 7 * kVoxelsPerBlock;
    else if constexpr (std::is_same_v<T, FreespaceBlock>)
        return 17 * kVoxelsPerBlock;
    else if constexpr (std::is_same_v<T, EsdfBlock>)
        return 13 * kVoxelsPerBlock;
    else if constexpr (std::is_same_v<T, MeshBlock>)
        return 32;
    else if constexpr (UpdateType<T>::value)
        return 13 + MinimumWireSize<typename UpdateType<T>::Block>();
    else
        return 1;
}

template <class T> constexpr unsigned EnumMaximum()
{
    if constexpr (std::is_same_v<T, Weighting>)
        return 5;
    else if constexpr (std::is_same_v<T, MapKind>)
        return 3;
    else if constexpr (std::is_same_v<T, MappingMode>)
        return 4;
    else
        return 2;  // Backend, DistanceMode, UnknownSpace.
}

// One explicit version-1 field schema, shared by the two wire directions.
template <class Archive, class Value> void Fields(Archive& a, Value& v)
{
    using T = std::remove_cv_t<Value>;
    if constexpr (std::is_same_v<T, Index3D> || std::is_same_v<T, Vector3f>)
        a(v.x, v.y, v.z);
    else if constexpr (std::is_same_v<T, Rgb8>)
        a(v.red, v.green, v.blue);
    else if constexpr (std::is_same_v<T, RigidTransform>)
        a(v.rotation, v.translation);
    else if constexpr (std::is_same_v<T, TsdfKernelParams>)
        a(v.truncation_m, v.maximum_weight, v.weighting, v.reset_discrepancy_m,
            v.reset_minimum_weight, v.invalid_depth_weight_factor);
    else if constexpr (std::is_same_v<T, TsdfFrameParams>)
        a(v.kernel, v.maximum_distance_m, v.ray_subsampling, v.cull_blocks, v.backend);
    else if constexpr (std::is_same_v<T, OccupancyKernelParams>)
        a(v.free_probability, v.occupied_probability, v.unobserved_probability,
            v.surface_half_width_m);
    else if constexpr (std::is_same_v<T, OccupancyFrameParams>)
        a(v.kernel, v.maximum_distance_m, v.truncation_vox, v.ray_subsampling, v.backend);
    else if constexpr (std::is_same_v<T, DepthTraceParams>)
        a(v.ray_subsampling, v.maximum_steps, v.maximum_distance_m, v.surface_epsilon_vox);
    else if constexpr (std::is_same_v<T, AppearanceParams>)
        a(v.truncation_vox, v.maximum_distance_m, v.maximum_weight, v.measurement_weight,
            v.ray_subsampling, v.trace);
    else if constexpr (std::is_same_v<T, FreespaceParams>)
        a(v.occupancy_distance_m, v.maximum_unobserved_interval_ms, v.minimum_free_interval_ms,
            v.minimum_occupied_reset_ms, v.check_neighborhood, v.initialize_free);
    else if constexpr (std::is_same_v<T, DistanceFieldParams>)
        a(v.maximum_distance_m, v.minimum_tsdf_weight, v.maximum_site_distance_vox,
            v.truncation_vox, v.occupied_probability, v.negative_band_sites, v.unknown, v.backend);
    else if constexpr (std::is_same_v<T, MeshParams>)
        a(v.minimum_weight, v.weld);
    else if constexpr (std::is_same_v<T, TsdfDecayOptions>)
        a(v.factor, v.minimum_weight, v.set_free_distance, v.free_distance_vox,
            v.erase_decayed_blocks, v.backend);
    else if constexpr (std::is_same_v<T, OccupancyDecayKernelParams>)
        a(v.free_probability, v.occupied_probability, v.target_probability);
    else if constexpr (std::is_same_v<T, OccupancyDecayOptions>)
        a(v.kernel, v.erase_decayed_blocks, v.backend);
    else if constexpr (std::is_same_v<T, HeightBand>)
        a(v.minimum_m, v.maximum_m, v.output_m);
    else if constexpr (std::is_same_v<T, PlaneBand>)
        a(v.ground, v.height_above_m, v.thickness_m, v.output_m);
    else if constexpr (std::is_same_v<T, MapSessionParams>)
        a(v.tsdf, v.occupancy, v.appearance, v.freespace, v.distance, v.mesh, v.tsdf_decay,
            v.occupancy_decay, v.slice, v.slice_above_plane_m, v.slice_thickness_m);
    else if constexpr (std::is_same_v<T, MultiMapParams>)
        a(v.minimum_mask_area, v.clean_small_components, v.box_proximity_m);
    else if constexpr (std::is_same_v<T, TsdfBlock>)
        a(v.distance_m, v.weight, v.red, v.green, v.blue, v.color_weight);
    else if constexpr (std::is_same_v<T, OccupancyBlock>)
        a(v.log_odds);
    else if constexpr (std::is_same_v<T, ColorVoxel>)
        a(v.color, v.weight);
    else if constexpr (std::is_same_v<T, ColorBlock>)
        a(v.voxels);
    else if constexpr (std::is_same_v<T, FreespaceBlock>)
        a(v.last_occupied_timestamp_ms, v.consecutive_occupancy_duration_ms, v.high_confidence);
    else if constexpr (std::is_same_v<T, EsdfBlock>)
        a(v.squared_distance_vox, v.parent_x, v.parent_y, v.parent_z, v.observed, v.inside, v.site);
    else if constexpr (std::is_same_v<T, MeshBlock>)
        a(v.vertices, v.normals, v.colors, v.triangles);
    else if constexpr (UpdateType<T>::value)
        a(v.index, v.block, v.removed);
    else if constexpr (std::is_same_v<T, CameraObservation>)
        a(v.depth, v.camera, v.pose);
    else if constexpr (std::is_same_v<T, LidarObservation>)
        a(v.ranges, v.lidar, v.pose);
    else if constexpr (std::is_same_v<T, DistanceFieldState>)
        a(v.voxel_size_m, v.params, v.slice_output_m, v.volume, v.slice);
    else if constexpr (std::is_same_v<T, MapState>)
    {
        a(v.voxel_size_m, v.kind);
        a.Size(v.pending_capacity);
        a(v.params, v.distance_mode, v.history_time_ms, v.history_full_update, v.history_pending,
            v.slice_band, v.camera, v.lidar, v.last_view_blocks, v.tsdf, v.occupancy, v.colors,
            v.history, v.mesh, v.distance);
    }
    else if constexpr (std::is_same_v<T, MultiMapState>)
        a(v.mode, v.distance, v.params, v.background, v.foreground);
    else
        static_assert(!sizeof(T), "Missing explicit wire schema");
}

class Writer
{
public:
    std::vector<std::uint8_t> bytes;

    void Size(std::size_t v) { Value(static_cast<std::uint64_t>(v)); }

    template <class... T> void operator()(const T&... values) { (Value(values), ...); }

    template <class T> void Value(const T& v)
    {
        if constexpr (std::is_same_v<T, bool>)
            bytes.push_back(v ? 1 : 0);
        else if constexpr (std::is_enum_v<T>)
        {
            const auto raw = static_cast<unsigned>(v);
            if (raw > EnumMaximum<T>())
                throw std::invalid_argument("Invalid wire enum");
            Value(static_cast<std::uint8_t>(raw));
        }
        else if constexpr (std::is_integral_v<T>)
        {
            auto raw = static_cast<std::make_unsigned_t<T>>(v);
            for (std::size_t i = 0; i < sizeof(T); ++i)
                bytes.push_back(static_cast<std::uint8_t>(raw >> (i * 8)));
        }
        else if constexpr (std::is_same_v<T, float>)
        {
            std::uint32_t raw;
            std::memcpy(&raw, &v, 4);
            Value(raw);
        }
        else if constexpr (VectorType<T>::value)
        {
            Value(static_cast<std::uint64_t>(v.size()));
            for (const auto& item : v)
                Value(item);
        }
        else if constexpr (ArrayType<T>::value)
        {
            for (const auto& item : v)
                Value(item);
        }
        else if constexpr (OptionalType<T>::value)
        {
            Value(v.has_value());
            if (v)
                Value(*v);
        }
        else if constexpr (std::is_same_v<T, std::variant<HeightBand, PlaneBand>>)
        {
            Value(static_cast<std::uint8_t>(v.index()));
            std::visit([&](const auto& band) { Value(band); }, v);
        }
        else if constexpr (std::is_same_v<T, PinholeCamera>)
            (*this)(std::int32_t(v.GetWidth()), std::int32_t(v.GetHeight()), v.GetFx(), v.GetFy(),
                v.GetCx(), v.GetCy());
        else if constexpr (std::is_same_v<T, Lidar>)
            (*this)(std::int32_t(v.GetWidth()), std::int32_t(v.GetHeight()), v.GetMinimumRange(),
                v.AngleBelowZero(), v.AngleAboveZero(), v.LinearMaxDifferenceVox(),
                v.NearestMaxOffRayVox());
        else if constexpr (std::is_same_v<T, Plane>)
            (*this)(v.Normal(), v.Offset());
        else
            Fields(*this, v);
    }
};

class Reader
{
public:
    Reader(const std::uint8_t* data, std::size_t count, DecodeLimits limits)
        : data_(data), remaining_(count), limits_(limits)
    {
    }

    std::size_t Remaining() const noexcept { return remaining_; }

    template <class Element>
    void AllocateElements(std::uint64_t count, std::size_t minimum_bytes, bool blocks = false)
    {
        if (count > limits_.maximum_vector_elements || count > remaining_ / minimum_bytes ||
            count > (limits_.maximum_decoded_bytes - allocated_) / sizeof(Element))
            throw std::invalid_argument("Wire vector exceeds remaining input or decode limits");
        if (blocks)
        {
            if (count > limits_.maximum_blocks - blocks_)
                throw std::invalid_argument("Wire block limit exceeded");
            blocks_ += static_cast<std::size_t>(count);
        }
        allocated_ += static_cast<std::size_t>(count) * sizeof(Element);
    }

    void Size(std::size_t& v)
    {
        const auto raw = ReadObject<std::uint64_t>();
        if (raw > std::numeric_limits<std::size_t>::max())
            throw std::invalid_argument("Wire size is not representable");
        v = static_cast<std::size_t>(raw);
    }

    template <class... T> void operator()(T&... values) { (Value(values), ...); }

    template <class T> T ReadObject()
    {
        if constexpr (std::is_same_v<T, PinholeCamera>)
        {
            const auto width = ReadObject<std::int32_t>(), height = ReadObject<std::int32_t>();
            const auto fx = ReadObject<float>(), fy = ReadObject<float>(), cx = ReadObject<float>(),
                        cy = ReadObject<float>();
            return PinholeCamera(width, height, fx, fy, cx, cy);
        }
        else if constexpr (std::is_same_v<T, Lidar>)
        {
            const auto width = ReadObject<std::int32_t>(), height = ReadObject<std::int32_t>();
            const auto range = ReadObject<float>(), below = ReadObject<float>(),
                        above = ReadObject<float>();
            Lidar result(width, height, range, below, above);
            result.SetLinearMaxDifferenceVox(ReadObject<float>());
            result.SetNearestMaxOffRayVox(ReadObject<float>());
            return result;
        }
        else if constexpr (std::is_same_v<T, Plane>)
        {
            const auto normal = ReadObject<Vector3f>();
            const auto offset = ReadObject<float>();
            return Plane::FromNormalized(normal, offset);
        }
        else if constexpr (std::is_same_v<T, CameraObservation>)
        {
            auto pixels = ReadObject<std::vector<float>>();
            auto camera = ReadObject<PinholeCamera>();
            auto pose = ReadObject<RigidTransform>();
            return {std::move(pixels), camera, pose};
        }
        else if constexpr (std::is_same_v<T, LidarObservation>)
        {
            auto pixels = ReadObject<std::vector<float>>();
            auto lidar = ReadObject<Lidar>();
            auto pose = ReadObject<RigidTransform>();
            return {std::move(pixels), lidar, pose};
        }
        else
        {
            T result{};
            Value(result);
            return result;
        }
    }

    template <class T> void Value(T& v)
    {
        if constexpr (std::is_same_v<T, bool>)
        {
            const auto raw = ReadObject<std::uint8_t>();
            if (raw > 1)
                throw std::invalid_argument("Invalid wire bool");
            v = raw != 0;
        }
        else if constexpr (std::is_enum_v<T>)
        {
            const auto raw = ReadObject<std::uint8_t>();
            if (raw > EnumMaximum<T>())
                throw std::invalid_argument("Invalid wire enum");
            v = static_cast<T>(raw);
        }
        else if constexpr (std::is_integral_v<T>)
        {
            if (remaining_ < sizeof(T))
                throw std::invalid_argument("Truncated wire scalar");
            std::uint64_t raw = 0;
            for (std::size_t i = 0; i < sizeof(T); ++i)
                raw |= std::uint64_t(*data_++) << (8 * i);
            remaining_ -= sizeof(T);
            using U = std::make_unsigned_t<T>;
            const auto bits = static_cast<U>(raw);
            if constexpr (std::is_signed_v<T>)
                v = (bits > static_cast<U>(std::numeric_limits<T>::max()))
                    ? T(-1) - static_cast<T>(static_cast<U>(~bits))
                    : static_cast<T>(bits);
            else
                v = bits;
        }
        else if constexpr (std::is_same_v<T, float>)
        {
            const auto raw = ReadObject<std::uint32_t>();
            std::memcpy(&v, &raw, 4);
        }
        else if constexpr (VectorType<T>::value)
        {
            using Element = typename VectorType<T>::Element;
            const auto count = ReadObject<std::uint64_t>();
            AllocateElements<Element>(
                count, MinimumWireSize<Element>(), UpdateType<Element>::value);
            v.reserve(static_cast<std::size_t>(count));
            for (std::uint64_t i = 0; i < count; ++i)
                v.push_back(ReadObject<Element>());
        }
        else if constexpr (ArrayType<T>::value)
        {
            for (auto& item : v)
                Value(item);
        }
        else if constexpr (OptionalType<T>::value)
        {
            if (ReadObject<bool>())
                v = ReadObject<typename OptionalType<T>::Element>();
            else
                v.reset();
        }
        else if constexpr (std::is_same_v<T, std::variant<HeightBand, PlaneBand>>)
        {
            const auto tag = ReadObject<std::uint8_t>();
            if (tag == 0)
                v = ReadObject<HeightBand>();
            else if (tag == 1)
                v = ReadObject<PlaneBand>();
            else
                throw std::invalid_argument("Invalid wire slice band");
        }
        else if constexpr (std::is_same_v<T, Plane>)
            v = ReadObject<Plane>();
        else
            Fields(*this, v);
    }

private:
    const std::uint8_t* data_;
    std::size_t remaining_, allocated_ = 0, blocks_ = 0;
    DecodeLimits limits_;
};

}  // namespace spacemit_mapping::detail

#endif  // WIRE_H
