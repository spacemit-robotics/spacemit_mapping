// SPDX-License-Identifier: Apache-2.0
/**
 * @file renderer.cpp
 * @brief Upload changed geometry and draw the map and camera overlays.
 */

#include "spacemit_mapping/rendering/renderer.h"
#include "output.h"
#include "spacemit_mapping/surface/topology.h"
#include "shaders.h"

#include <GLES3/gl3ext.h>
#include <dlfcn.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <thread>

namespace spacemit_mapping::rendering
{
namespace
{
using Clock = std::chrono::steady_clock;

double Milliseconds(Clock::time_point begin)
{
    return std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
}

bool IsFinite(Vector3f p)
{
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

void Positive(float value)
{
    if (!(value > 0) || !std::isfinite(value))
        throw std::invalid_argument("Rendering size must be positive and finite");
}

std::size_t AlignSize(std::size_t size, std::size_t alignment)
{
    return (size + alignment - 1) / alignment * alignment;
}

struct DrawCommand
{
    GLuint count = 0, instances = 1, first = 0, base_vertex = 0, base_instance = 0;
};

static_assert(sizeof(DrawCommand) == 20, "Indirect command layout differs");

void Matrix(GLuint program, const Matrix4& value)
{
    glUniformMatrix4fv(glGetUniformLocation(program, "clip"), 1, GL_FALSE, value.data());
}

void Scalar(GLuint program, const char* name, float value)
{
    glUniform1f(glGetUniformLocation(program, name), value);
}

void Integer(GLuint program, const char* name, int value)
{
    glUniform1i(glGetUniformLocation(program, name), value);
}

void Uniform(GLuint program, const char* name, GLuint value)
{
    glUniform1ui(glGetUniformLocation(program, name), value);
}

void Attributes(GLuint buffer)
{
    glBindBuffer(GL_ARRAY_BUFFER, buffer);
    glEnableVertexAttribArray(0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), nullptr);
    glVertexAttribPointer(
        1, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(Vertex), reinterpret_cast<void*>(12));
    glVertexAttribDivisor(0, 0);
    glVertexAttribDivisor(1, 0);
}

bool Extension(const char* name)
{
    GLint count = 0;
    glGetIntegerv(GL_NUM_EXTENSIONS, &count);
    for (int i = 0; i < count; ++i)
        if (std::strcmp(
                reinterpret_cast<const char*>(glGetStringi(GL_EXTENSIONS, GLuint(i))), name) == 0)
            return true;
    return false;
}

// Reject empty generated blocks before they can evict a visible cache entry.
bool HasGeneratedGeometry(const GeometryBlock& block)
{
    const auto valid = [&](const GridSample& sample)
    {
        return sample.weight >= block.minimum_weight && std::isfinite(sample.weight) &&
            std::isfinite(sample.distance_m);
    };
    constexpr int kCorners[8] = {0, 81, 90, 9, 1, 82, 91, 10};
    const float band = block.surface_band_m < 0 ? block.voxel_size_m : block.surface_band_m;
    for (int x = 0; x < 8; ++x)
        for (int y = 0; y < 8; ++y)
            for (int z = 0; z < 8; ++z)
            {
                const auto address = x * 81 + y * 9 + z;
                const auto& self = block.grid[address];
                if (!valid(self))
                    continue;
                const float height =
                    block.index.z * (8 * block.voxel_size_m) + (z + 0.5F) * block.voxel_size_m;
                if (block.generator == Generator::kSurfaceBand ||
                    block.generator == Generator::kOccupiedVolume ||
                    block.generator == Generator::kOccupiedSlice)
                {
                    const bool selected = block.generator == Generator::kSurfaceBand
                        ? std::abs(self.distance_m) <= band
                        : self.distance_m <= 0 && self.distance_m >= -band;
                    if (selected &&
                        (block.generator == Generator::kOccupiedVolume ||
                            (height >= block.minimum_z_m && height <= block.maximum_z_m)))
                        return true;
                }
                else if (block.generator == Generator::kSurfacePoints)
                {
                    // Match the shader's final averaged crossing, not the source voxel center.
                    float sum = 0;
                    int count = 0;
                    for (int step : {81, 9, 1})
                    {
                        const auto& next = block.grid[address + step];
                        if (!valid(next) || ((self.distance_m < 0) == (next.distance_m < 0)))
                            continue;
                        float crossing = height;
                        if (step == 1)
                        {
                            const float t = self.distance_m / (self.distance_m - next.distance_m);
                            crossing += std::clamp(t, 0.0F, 1.0F) * block.voxel_size_m;
                        }
                        sum += crossing;
                        ++count;
                    }
                    if (count && sum / count >= block.minimum_z_m &&
                        sum / count <= block.maximum_z_m)
                        return true;
                }
                else
                {
                    unsigned code = 0;
                    bool observed = true;
                    for (unsigned i = 0; i < 8; ++i)
                    {
                        const auto& sample = block.grid[address + kCorners[i]];
                        observed = observed && valid(sample);
                        if (sample.distance_m < 0)
                            code |= 1U << i;
                    }
                    if (observed && code != 0 && code != 255)
                        return true;
                }
            }
    return false;
}

void GrowBuffer(GLuint& object, std::size_t old_bytes, std::size_t bytes, bool zero)
{
    GLuint next = 0;
    glGenBuffers(1, &next);
    glBindBuffer(GL_COPY_WRITE_BUFFER, next);
    std::vector<std::uint8_t> initial;
    if (zero)
        initial.resize(bytes);
    glBufferData(GL_COPY_WRITE_BUFFER, static_cast<GLsizeiptr>(bytes),
        zero ? initial.data() : nullptr, GL_DYNAMIC_DRAW);
    if (object && old_bytes)
    {
        glBindBuffer(GL_COPY_READ_BUFFER, object);
        glCopyBufferSubData(
            GL_COPY_READ_BUFFER, GL_COPY_WRITE_BUFFER, 0, 0, static_cast<GLsizeiptr>(old_bytes));
    }
    try
    {
        detail::GlCheck("Grow geometry storage");
    }
    catch (...)
    {
        glDeleteBuffers(1, &next);
        throw;
    }
    if (object)
        glDeleteBuffers(1, &object);
    object = next;
}

void Upload(GLuint buffer, std::size_t offset, std::size_t bytes, const void* data)
{
    glBindBuffer(GL_COPY_WRITE_BUFFER, buffer);
    glBufferSubData(GL_COPY_WRITE_BUFFER, GLintptr(offset), GLsizeiptr(bytes), data);
}

GLuint Texture()
{
    GLuint id = 0;
    glGenTextures(1, &id);
    glBindTexture(GL_TEXTURE_2D, id);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    return id;
}

void Image(GLuint id, GLint internal, int width, int height, GLenum format, GLenum type,
    const void* data, std::size_t row_pixels)
{
    if (row_pixels > std::size_t(std::numeric_limits<GLint>::max()))
        throw std::invalid_argument("Image row stride exceeds GLES range");
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);
    glBindTexture(GL_TEXTURE_2D, id);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glPixelStorei(GL_UNPACK_ROW_LENGTH, GLint(row_pixels));
    glTexImage2D(GL_TEXTURE_2D, 0, internal, width, height, 0, format, type, data);
    glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
}
}  // namespace

struct Renderer::State
{
    struct Slot
    {
        Index3D index{};
        float voxel = 0;
        Primitive primitive = Primitive::kPoints;
        bool active = false, indexed = false, generated = false;
        std::uint64_t serial = 0;
    };

    struct Pool
    {
        GLuint vertex = 0, index = 0, commands = 0, grid = 0, array = 0;
        std::size_t capacity = 0, vertex_step = 0, index_step = 0, command_step = 0, grid_step = 0;
        std::vector<Slot> slots;
        std::map<Index3D, std::size_t> lookup;

        void Destroy()
        {
            const GLuint buffers[] = {vertex, index, commands, grid};
            glDeleteBuffers(4, buffers);
            if (array)
                glDeleteVertexArrays(1, &array);
            vertex = index = commands = grid = array = 0;
            capacity = 0;
            slots.clear();
            lookup.clear();
        }
    };

    explicit State(RendererOptions selected) : options(std::move(selected))
    {
        if (options.width <= 0 || options.height <= 0 || options.width > 16384 ||
            options.height > 16384 || !options.maximum_blocks ||
            !options.maximum_vertices_per_block || !options.maximum_indices_per_block ||
            options.maximum_vertices_per_block > 65536 ||
            options.maximum_indices_per_block > 65536 ||
            options.maximum_blocks > std::size_t(std::numeric_limits<GLint>::max()) /
                    (options.maximum_vertices_per_block + 256) ||
            options.maximum_trajectory_points < 2 ||
            options.maximum_trajectory_points > std::size_t(std::numeric_limits<GLsizei>::max()) ||
            !std::isfinite(options.trajectory_step_m) || options.trajectory_step_m < 0 ||
            options.overlay_x < 0 || options.overlay_y < 0 || options.overlay_maximum_width < 0 ||
            !std::isfinite(options.secondary_overlay_z_m))
            throw std::invalid_argument("Invalid renderer configuration");
        Positive(options.point_size_pixels);
        Positive(options.camera_axis_m);
        Positive(options.secondary_fov_range_m);
        Positive(options.secondary_marker_m);
        Positive(options.secondary_marker_pixels);
        if (!(options.secondary_fov_degrees > 0 && options.secondary_fov_degrees < 180))
            throw std::invalid_argument("Invalid camera field of view");
        for (auto channel : options.clear_color)
            if (!std::isfinite(channel) || channel < 0 || channel > 1)
                throw std::invalid_argument("Clear color must be within [0,1]");
    }

    void ReleaseResources() noexcept;

    void Require(bool allow_busy = false)
    {
        if (!output)
            throw std::logic_error("Renderer is not open");
        if (thread != std::this_thread::get_id() || (busy && !allow_busy))
            throw std::logic_error("Renderer requires its owning thread without reentry");
        output->Activate();
    }

    Pool& GetPool(SceneLayer layer)
    {
        if (layer != SceneLayer::kPrimary && layer != SceneLayer::kSecondary)
            throw std::invalid_argument("Unknown scene layer");
        return pools[layer == SceneLayer::kPrimary ? 0 : 1];
    }

    void Ensure(Pool& p, std::size_t count)
    {
        if (count <= p.capacity)
            return;
        const auto next = std::min(
            options.maximum_blocks, std::max(count, std::max(std::size_t(4), p.capacity * 2)));
        GrowBuffer(p.vertex, p.capacity * p.vertex_step, next * p.vertex_step, false);
        GrowBuffer(p.index, p.capacity * p.index_step, next * p.index_step, false);
        GrowBuffer(p.commands, p.capacity * p.command_step, next * p.command_step, true);
        GrowBuffer(p.grid, p.capacity * p.grid_step, next * p.grid_step, false);
        if (!p.array)
            glGenVertexArrays(1, &p.array);
        glBindVertexArray(p.array);
        Attributes(p.vertex);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, p.index);
        p.slots.resize(next);
        // Submit copies of resident geometry before the first draw from the new buffers.
        if (p.capacity)
            glFlush();
        p.capacity = next;
    }

    std::size_t Acquire(Pool& p, Index3D key)
    {
        const auto found = p.lookup.find(key);
        if (found != p.lookup.end())
            return found->second;
        auto free = std::find_if(
            p.slots.begin(), p.slots.end(), [](const auto& slot) { return !slot.active; });
        if (free == p.slots.end() && p.capacity < options.maximum_blocks)
        {
            const auto old = p.capacity;
            Ensure(p, old + 1);
            free = p.slots.begin() + static_cast<std::ptrdiff_t>(old);
        }
        if (free == p.slots.end())
        {
            free = std::min_element(p.slots.begin(), p.slots.end(),
                [](const auto& a, const auto& b) { return a.serial < b.serial; });
            p.lookup.erase(free->index);
            ++stats.evictions;
        }
        const auto index = std::size_t(free - p.slots.begin());
        p.lookup.emplace(key, index);
        return index;
    }

    void Erase(Pool& p, Index3D key)
    {
        const auto found = p.lookup.find(key);
        if (found == p.lookup.end())
            return;
        p.slots[found->second].active = false;
        DrawCommand empty;
        empty.count = 0;
        Upload(p.commands, found->second * p.command_step, sizeof(empty), &empty);
        p.lookup.erase(found);
        ++stats.removals;
    }

    void Dispatch(Pool& p, std::size_t slot, const GeometryBlock& block)
    {
        glBindBufferRange(GL_SHADER_STORAGE_BUFFER, 0, p.vertex, GLintptr(slot * p.vertex_step),
            GLsizeiptr(p.vertex_step));
        glBindBufferRange(GL_SHADER_STORAGE_BUFFER, 1, p.commands, GLintptr(slot * p.command_step),
            sizeof(DrawCommand));
        glBindBufferRange(GL_SHADER_STORAGE_BUFFER, 2, p.grid, GLintptr(slot * p.grid_step),
            kHaloSamples * sizeof(GridSample));
        glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 3, topology);
        glBindBufferRange(GL_SHADER_STORAGE_BUFFER, 4, p.index, GLintptr(slot * p.index_step),
            GLsizeiptr(p.index_step));
        glUseProgram(compute);
        Uniform(compute, "slot", 0);
        Uniform(compute, "vertex_base", 0);
        Uniform(compute, "index_base", 0);
        Uniform(compute, "draw_vertex_base", GLuint(slot * p.vertex_step / sizeof(Vertex)));
        Integer(compute, "kind", static_cast<int>(block.generator));
        Scalar(compute, "voxel", block.voxel_size_m);
        Scalar(compute, "minimum_weight", block.minimum_weight);
        Scalar(compute, "surface_band",
            block.surface_band_m < 0 ? block.voxel_size_m : block.surface_band_m);
        glUniform2f(
            glGetUniformLocation(compute, "slice_range"), block.minimum_z_m, block.maximum_z_m);
        const float size = block.voxel_size_m * 8;
        glUniform3f(glGetUniformLocation(compute, "origin"), block.index.x * size,
            block.index.y * size, block.index.z * size);
        if (block.generator == Generator::kIndexedMesh)
        {
            Integer(compute, "phase", 0);
            glDispatchCompute(31, 1, 1);
            glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);
            ++stats.compute_dispatches;
        }
        Integer(compute, "phase", 1);
        glDispatchCompute(8, 1, 1);
        ++stats.compute_dispatches;
        glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT | GL_VERTEX_ATTRIB_ARRAY_BARRIER_BIT |
            GL_ELEMENT_ARRAY_BARRIER_BIT | GL_COMMAND_BARRIER_BIT | GL_BUFFER_UPDATE_BARRIER_BIT);
    }

    void Geometry(const std::vector<GeometryBlock>& updates, SceneLayer layer)
    {
        auto& p = GetPool(layer);
        for (const auto& block : updates)
        {
            if (block.removed || (block.generator == Generator::kNone && block.vertices.empty()))
            {
                Erase(p, block.index);
                continue;
            }
            Positive(block.voxel_size_m);
            if (block.primitive < Primitive::kPoints || block.primitive > Primitive::kSquares ||
                block.generator < Generator::kNone || block.generator > Generator::kOccupiedSlice)
                throw std::invalid_argument("Unknown geometry primitive or generator");
            if (block.vertices.size() > options.maximum_vertices_per_block ||
                block.indices.size() > options.maximum_indices_per_block)
                throw std::length_error("Geometry block exceeds configured capacity");
            for (const auto& value : block.vertices)
                if (!IsFinite(value.position))
                    throw std::invalid_argument("Geometry positions must be finite");
            for (auto value : block.indices)
                if (value >= block.vertices.size())
                    throw std::invalid_argument("Geometry index is absent");
            if (block.primitive != Primitive::kTriangles && !block.indices.empty())
                throw std::invalid_argument("Only triangle geometry may use indices");
            if (block.primitive == Primitive::kTriangles && block.generator == Generator::kNone &&
                (block.indices.empty() ? block.vertices.size() : block.indices.size()) % 3)
                throw std::invalid_argument("Triangle geometry is incomplete");
            if (block.generator != Generator::kNone)
            {
                const auto expected = block.generator == Generator::kMesh ||
                        block.generator == Generator::kIndexedMesh
                    ? Primitive::kTriangles
                    : (block.generator == Generator::kOccupiedVolume ? Primitive::kCubes
                                                                    : Primitive::kPoints);
                if (block.primitive != expected)
                    throw std::invalid_argument("Generator and geometry primitive differ");
                Positive(block.minimum_weight);
                Positive(block.surface_band_m < 0 ? block.voxel_size_m : block.surface_band_m);
                if (!std::isfinite(block.minimum_z_m) || !std::isfinite(block.maximum_z_m) ||
                    block.minimum_z_m > block.maximum_z_m)
                    throw std::invalid_argument("Invalid generated geometry slice range");
                if (block.grid.size() != kHaloSamples || !block.vertices.empty() ||
                    !block.indices.empty())
                    throw std::invalid_argument("Generated geometry requires one owned TSDF halo");
                const auto vertices = block.generator == Generator::kMesh
                    ? 7680U
                    : (block.generator == Generator::kIndexedMesh ? 1944U : 512U);
                if (options.maximum_vertices_per_block < vertices ||
                    (block.generator == Generator::kIndexedMesh &&
                        options.maximum_indices_per_block < 7680))
                    throw std::length_error(
                        "Configured block capacity cannot hold the generator output");
                if (!HasGeneratedGeometry(block))
                {
                    Erase(p, block.index);
                    continue;
                }
            }
            if (serial == std::numeric_limits<std::uint64_t>::max())
                throw std::overflow_error("Geometry update serial exhausted");
            const auto slot = Acquire(p, block.index);
            auto& record = p.slots[slot];
            record = {block.index, block.voxel_size_m, block.primitive, true,
                block.generator == Generator::kIndexedMesh || !block.indices.empty(),
                block.generator != Generator::kNone, ++serial};
            DrawCommand command;
            command.count = block.generator == Generator::kNone
                ? GLuint(block.indices.empty() ? block.vertices.size() : block.indices.size())
                : 0;
            command.first = GLuint(
                record.indexed ? slot * p.index_step / 4 : slot * p.vertex_step / sizeof(Vertex));
            Upload(p.commands, slot * p.command_step, sizeof(command), &command);
            if (block.generator != Generator::kNone)
            {
                Upload(p.grid, slot * p.grid_step, kHaloSamples * sizeof(GridSample),
                    block.grid.data());
                Dispatch(p, slot, block);
                stats.uploaded_bytes += kHaloSamples * sizeof(GridSample);
            }
            else
            {
                Upload(p.vertex, slot * p.vertex_step, block.vertices.size() * sizeof(Vertex),
                    block.vertices.data());
                std::vector<GLuint> indices;
                indices.reserve(block.indices.size());
                for (auto i : block.indices)
                    indices.push_back(i + GLuint(slot * p.vertex_step / sizeof(Vertex)));
                if (!indices.empty())
                    Upload(p.index, slot * p.index_step, indices.size() * 4, indices.data());
                stats.uploaded_bytes += block.vertices.size() * sizeof(Vertex) + indices.size() * 4;
            }
            stats.uploaded_bytes += sizeof(command);
            ++stats.updates;
            detail::GlCheck("Upload scene geometry");
        }
    }

    void DrawPool(Pool& p, const Matrix4& projection)
    {
        if (p.lookup.empty())
            return;
        glBindVertexArray(p.array);
        Attributes(p.vertex);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, p.index);
        glUseProgram(points);
        Matrix(points, projection);
        Scalar(points, "diameter", options.point_size_pixels);
        bool all_indexed = !options.frustum_culling && multi_draw;
        for (const auto& entry : p.lookup)
            all_indexed = all_indexed && p.slots[entry.second].indexed &&
                p.slots[entry.second].primitive == Primitive::kTriangles;
        if (all_indexed)
        {
            Integer(points, "round_points", 0);
            glBindBuffer(GL_DRAW_INDIRECT_BUFFER, p.commands);
            multi_draw(GL_TRIANGLES, GL_UNSIGNED_INT, nullptr, GLsizei(p.capacity),
                GLsizei(p.command_step));
            stats.visible_blocks += p.lookup.size();
            return;
        }
        for (const auto& entry : p.lookup)
        {
            const auto slot = entry.second;
            const auto& s = p.slots[slot];
            if (options.frustum_culling && !IsBlockVisible(s.index, s.voxel, projection))
                continue;
            ++stats.visible_blocks;
            glBindBuffer(GL_DRAW_INDIRECT_BUFFER, p.commands);
            if (s.primitive == Primitive::kCubes)
            {
                glUseProgram(cubes);
                Matrix(cubes, projection);
                Scalar(cubes, "voxel", s.voxel);
                Integer(cubes, "colored", options.colored_cubes);
                glUniform3f(glGetUniformLocation(cubes, "camera"), camera.translation.x,
                    camera.translation.y, camera.translation.z);
                glBindVertexArray(cube_array);
                glBindBuffer(GL_ARRAY_BUFFER, p.vertex);
                const auto offset = slot * p.vertex_step;
                glVertexAttribPointer(
                    1, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), reinterpret_cast<void*>(offset));
                glVertexAttribPointer(2, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(Vertex),
                    reinterpret_cast<void*>(offset + 12));
                // Both uploaded and generated voxel centers use the resident draw count.
                glBindBuffer(GL_COPY_READ_BUFFER, p.commands);
                auto* bytes = static_cast<const DrawCommand*>(glMapBufferRange(GL_COPY_READ_BUFFER,
                    GLintptr(slot * p.command_step), sizeof(DrawCommand), GL_MAP_READ_BIT));
                if (!bytes)
                    throw std::runtime_error("Cannot read voxel draw count");
                const auto count = bytes->count;
                glUnmapBuffer(GL_COPY_READ_BUFFER);
                glDrawElementsInstanced(
                    GL_TRIANGLES, 36, GL_UNSIGNED_SHORT, nullptr, GLsizei(count));
                glBindVertexArray(p.array);
                Attributes(p.vertex);
                glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, p.index);
            }
            else
            {
                glUseProgram(points);
                Matrix(points, projection);
                Scalar(points, "diameter",
                    s.primitive == Primitive::kSquares ? options.point_size_pixels * 2
                                                        : options.point_size_pixels);
                Integer(points, "round_points", s.primitive == Primitive::kPoints);
                if (s.indexed)
                    glDrawElementsIndirect(GL_TRIANGLES, GL_UNSIGNED_INT,
                        reinterpret_cast<void*>(slot * p.command_step));
                else
                    glDrawArraysIndirect(
                        s.primitive == Primitive::kTriangles ? GL_TRIANGLES : GL_POINTS,
                        reinterpret_cast<void*>(slot * p.command_step));
            }
        }
    }

    void LineGeometry(const std::vector<Vertex>& vertices, GLenum primitive,
        const Matrix4& projection, float diameter = 0)
    {
        if (vertices.empty())
            return;
        glBindVertexArray(lines_array);
        glBindBuffer(GL_ARRAY_BUFFER, lines);
        glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(vertices.size() * sizeof(Vertex)), vertices.data(),
            GL_DYNAMIC_DRAW);
        Attributes(lines);
        glUseProgram(points);
        Matrix(points, projection);
        Integer(points, "round_points", primitive == GL_POINTS);
        Scalar(points, "diameter", diameter > 0 ? diameter : options.point_size_pixels);
        glDrawArrays(primitive, 0, GLsizei(vertices.size()));
    }

    void CameraGeometry(bool secondary)
    {
        if (!camera_set)
            return;
        const auto& projection = projections[secondary ? 1 : 0];
        if (secondary)
        {
            if (!options.secondary_camera_indicator)
                return;
            std::vector<Vertex> fan;
            const auto c = camera.translation;
            const Vector3f center{c.x, c.y, options.secondary_overlay_z_m};
            constexpr float kPi = 3.14159265358979323846F;
            const float half = options.secondary_fov_degrees * kPi / 360;
            fan.push_back({center, 0x8cffffffU});
            for (int i = 0; i <= 48; ++i)
            {
                const float a = navigation_heading - half + 2 * half * i / 48;
                fan.push_back(
                    {{center.x + options.secondary_fov_range_m * std::cos(a),
                        center.y + options.secondary_fov_range_m * std::sin(a), center.z},
                        0x00ffffffU});
            }
            glEnable(GL_BLEND);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            LineGeometry(fan, GL_TRIANGLE_FAN, projection);
            std::vector<Vertex> ring;
            for (int i = 0; i < 64; ++i)
            {
                const float a = 2 * kPi * i / 64;
                ring.push_back({{center.x + options.secondary_marker_m * std::cos(a),
                                    center.y + options.secondary_marker_m * std::sin(a), center.z},
                    0xffffffffU});
            }
            LineGeometry(ring, GL_LINE_LOOP, projection);
            LineGeometry(
                {{center, 0xffffffffU}}, GL_POINTS, projection, options.secondary_marker_pixels);
            LineGeometry({{center, 0xffffc020U}}, GL_POINTS, projection,
                options.secondary_marker_pixels * 0.55F);
            glDisable(GL_BLEND);
            return;
        }
        std::vector<Vertex> trail;
        trail.reserve(trajectory.size());
        for (auto p : trajectory)
            trail.push_back({p, 0xff40ffffU});
        LineGeometry(trail, GL_LINE_STRIP, projection);
        std::vector<Vertex> axes;
        for (int i = 0; i < 3; ++i)
        {
            auto endpoint = camera.translation;
            endpoint.x += camera.rotation[i] * options.camera_axis_m;
            endpoint.y += camera.rotation[3 + i] * options.camera_axis_m;
            endpoint.z += camera.rotation[6 + i] * options.camera_axis_m;
            const std::uint32_t rgba = i == 0 ? 0xff0000ffU : (i == 1 ? 0xff00ff00U : 0xffff0000U);
            axes.push_back({camera.translation, rgba});
            axes.push_back({endpoint, rgba});
        }
        LineGeometry(axes, GL_LINES, projection);
    }

    void Quad(GLuint program, GLuint first, GLuint second, const std::array<float, 4>& rectangle)
    {
        glUseProgram(program);
        glBindVertexArray(empty_array);
        glUniform4fv(glGetUniformLocation(program, "rectangle"), 1, rectangle.data());
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(program == external ? GL_TEXTURE_EXTERNAL_OES : GL_TEXTURE_2D, first);
        Integer(program, program == nv12 ? "luma" : "image", 0);
        if (program == nv12)
        {
            glActiveTexture(GL_TEXTURE1);
            glBindTexture(GL_TEXTURE_2D, second);
            Integer(program, "chroma", 1);
        }
        glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    }

    void CountGeometry()
    {
        stats.resident_blocks = stats.resident_vertices = stats.gpu_capacity_bytes = 0;
        for (auto& p : pools)
        {
            stats.resident_blocks += p.lookup.size();
            stats.gpu_capacity_bytes +=
                p.capacity * (p.vertex_step + p.index_step + p.command_step + p.grid_step);
            if (!p.capacity)
                continue;
            glBindBuffer(GL_COPY_READ_BUFFER, p.commands);
            auto* data = static_cast<const std::uint8_t*>(glMapBufferRange(
                GL_COPY_READ_BUFFER, 0, GLsizeiptr(p.capacity * p.command_step), GL_MAP_READ_BIT));
            if (!data)
                throw std::runtime_error("Cannot read completed geometry counters");
            for (const auto& entry : p.lookup)
            {
                DrawCommand command;
                std::memcpy(&command, data + entry.second * p.command_step, sizeof(command));
                stats.resident_vertices += command.count;
            }
            glUnmapBuffer(GL_COPY_READ_BUFFER);
        }
    }

    RendererOptions options;
    RenderStats stats;
    std::unique_ptr<detail::Output> output;
    std::thread::id thread;
    std::array<Pool, 2> pools;
    std::array<Matrix4, 2> projections{kIdentityMatrix, kIdentityMatrix};
    ViewMode mode = ViewMode::kSurfacePoints;
    GLuint points = 0, cubes = 0, raw = 0, nv12 = 0, rgba = 0, external = 0, compute = 0,
            topology = 0, empty_array = 0;
    GLuint cube_array = 0, cube_vertices = 0, cube_indices = 0, lines_array = 0, lines = 0;
    GLuint depth_texture = 0, rgb_texture = 0, y_texture = 0, uv_texture = 0, dma_texture = 0,
            dma_target = 0;
    int raw_width = 0, raw_height = 0, overlay_width = 0, overlay_height = 0, dma_width = 0,
        dma_height = 0;
    std::array<float, 4> calibration{};
    std::array<float, 2> depth_range{};
    bool raw_ready = false, nv12_ready = false, busy = false, camera_set = false,
        external_trajectory = false;
    RigidTransform camera;
    float navigation_heading = 0;
    std::vector<Vector3f> trajectory;
    std::uint64_t serial = 0;
    FrameView frame;
    PFNGLMULTIDRAWELEMENTSINDIRECTEXTPROC multi_draw = nullptr;
    void* gles_library = nullptr;
};

Renderer::Renderer(RendererOptions options) : state_(std::make_unique<State>(std::move(options))) {}

Renderer::~Renderer()
{
    state_->ReleaseResources();
}

void Renderer::Open()
{
    auto& s = *state_;
    if (s.output)
    {
        s.Require();
        return;
    }
    s.thread = std::this_thread::get_id();
    try
    {
        s.output = std::make_unique<detail::Output>(s.options);
        s.points = detail::GraphicsProgram(detail::kGeometryVertex, detail::kGeometryFragment);
        s.cubes = detail::GraphicsProgram(detail::kCubeVertex, detail::kCubeFragment);
        s.raw = detail::GraphicsProgram(detail::kRawVertex, detail::kGeometryFragment);
        s.nv12 = detail::GraphicsProgram(detail::kQuadVertex, detail::kNv12Fragment);
        s.rgba = detail::GraphicsProgram(detail::kQuadVertex, detail::kTextureFragment);
        s.compute = detail::ComputeProgram(detail::kGeometryCompute);
        GLint alignment = 0;
        glGetIntegerv(GL_SHADER_STORAGE_BUFFER_OFFSET_ALIGNMENT, &alignment);
        if (alignment <= 0)
            throw std::runtime_error("Invalid shader storage alignment");
        for (auto& p : s.pools)
        {
            p.vertex_step = AlignSize(
                s.options.maximum_vertices_per_block * sizeof(Vertex), std::size_t(alignment));
            p.index_step =
                AlignSize(s.options.maximum_indices_per_block * 4, std::size_t(alignment));
            p.command_step = AlignSize(sizeof(DrawCommand), std::size_t(alignment));
            p.grid_step = AlignSize(kHaloSamples * sizeof(GridSample), std::size_t(alignment));
        }
        std::array<GLint, 256 * 16> table{};
        for (unsigned c = 0; c < 256; ++c)
            std::copy_n(CubeTriangleEdges(std::uint8_t(c)), 16, table.begin() + c * 16);
        glGenBuffers(1, &s.topology);
        glBindBuffer(GL_SHADER_STORAGE_BUFFER, s.topology);
        glBufferData(GL_SHADER_STORAGE_BUFFER, sizeof(table), table.data(), GL_STATIC_DRAW);
        glGenVertexArrays(1, &s.empty_array);
        glGenVertexArrays(1, &s.lines_array);
        glGenBuffers(1, &s.lines);
        constexpr GLfloat kCorners[] = {-0.5F, -0.5F, -0.5F, 0.5F, -0.5F, -0.5F, 0.5F, 0.5F, -0.5F,
            -0.5F, 0.5F, -0.5F, -0.5F, -0.5F, 0.5F, 0.5F, -0.5F, 0.5F, 0.5F, 0.5F, 0.5F, -0.5F,
            0.5F, 0.5F};
        constexpr GLushort kFaces[] = {0, 1, 2, 0, 2, 3, 4, 6, 5, 4, 7, 6, 0, 4, 5, 0, 5, 1, 3, 2,
            6, 3, 6, 7, 0, 3, 7, 0, 7, 4, 1, 5, 6, 1, 6, 2};
        glGenVertexArrays(1, &s.cube_array);
        glBindVertexArray(s.cube_array);
        glGenBuffers(1, &s.cube_vertices);
        glBindBuffer(GL_ARRAY_BUFFER, s.cube_vertices);
        glBufferData(GL_ARRAY_BUFFER, sizeof(kCorners), kCorners, GL_STATIC_DRAW);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(GLfloat), nullptr);
        glEnableVertexAttribArray(1);
        glEnableVertexAttribArray(2);
        glVertexAttribDivisor(1, 1);
        glVertexAttribDivisor(2, 1);
        glGenBuffers(1, &s.cube_indices);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, s.cube_indices);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof(kFaces), kFaces, GL_STATIC_DRAW);
        s.depth_texture = Texture();
        s.rgb_texture = Texture();
        s.y_texture = Texture();
        s.uv_texture = Texture();
        s.dma_texture = Texture();
        glGenFramebuffers(1, &s.dma_target);
        if (Extension("GL_EXT_multi_draw_indirect"))
        {
            s.multi_draw = reinterpret_cast<PFNGLMULTIDRAWELEMENTSINDIRECTEXTPROC>(
                eglGetProcAddress("glMultiDrawElementsIndirectEXT"));
            if (!s.multi_draw)
            {
                s.gles_library = dlopen("libGLESv2.so.2", RTLD_LAZY | RTLD_LOCAL);
                if (s.gles_library)
                {
                    const auto address = dlsym(s.gles_library, "glMultiDrawElementsIndirectEXT");
                    std::memcpy(&s.multi_draw, &address, sizeof(address));
                }
            }
        }
        s.stats.indexed_multi_draw = s.multi_draw != nullptr;
        detail::GlCheck("Initialize rendering resources");
    }
    catch (...)
    {
        Close();
        throw;
    }
}

void Renderer::Close() noexcept
{
    // Leave the session intact so the owning thread can close it later.
    if (state_->thread == std::this_thread::get_id() && !state_->busy)
        state_->ReleaseResources();
}

void Renderer::State::ReleaseResources() noexcept
{
    if (!output)
        return;
    try
    {
        Require();
        detail::WaitGpu();
        for (auto& pool : pools)
            pool.Destroy();
        const GLuint programs[] = {points, cubes, raw, nv12, rgba, external, compute};
        for (auto program : programs)
            if (program)
                glDeleteProgram(program);
        const GLuint arrays[] = {empty_array, cube_array, lines_array};
        glDeleteVertexArrays(3, arrays);
        const GLuint buffers[] = {topology, cube_vertices, cube_indices, lines};
        glDeleteBuffers(4, buffers);
        const GLuint textures[] = {depth_texture, rgb_texture, y_texture, uv_texture, dma_texture};
        glDeleteTextures(5, textures);
        if (dma_target)
            glDeleteFramebuffers(1, &dma_target);
    }
    catch (...)
    {
        // Never issue GL deletes on a foreign context. Destroying our private
        // EGL context releases its objects even when it cannot be activated.
        pools = {};
    }
    output.reset();
    if (gles_library)
        dlclose(gles_library);
    points = cubes = raw = nv12 = rgba = external = compute = topology = empty_array = cube_array =
        cube_vertices = cube_indices = lines = lines_array = 0;
    depth_texture = rgb_texture = y_texture = uv_texture = dma_texture = dma_target = 0;
    gles_library = nullptr;
    multi_draw = nullptr;
    raw_ready = nv12_ready = false;
    dma_width = dma_height = 0;
    frame = {};
    stats = {};
    camera_set = external_trajectory = false;
    navigation_heading = 0;
    trajectory.clear();
    camera = {};
    serial = 0;
}

bool Renderer::IsOpen() const noexcept
{
    return bool(state_->output);
}

const RenderStats& Renderer::GetStats() const noexcept
{
    return state_->stats;
}

void Renderer::SetView(ViewMode mode)
{
    if (state_->output)
        state_->Require();
    if (mode < ViewMode::kSurfacePoints || mode > ViewMode::kSurfaceAndDistance)
        throw std::invalid_argument("Unknown scene view");
    state_->mode = mode;
}

void Renderer::SetProjection(const Matrix4& value, SceneLayer layer)
{
    if (state_->output)
        state_->Require();
    for (float v : value)
        if (!std::isfinite(v))
            throw std::invalid_argument("Projection must be finite");
    state_->GetPool(layer);
    state_->projections[layer == SceneLayer::kPrimary ? 0 : 1] = value;
}

void Renderer::SetPointSize(float value)
{
    if (state_->output)
        state_->Require();
    Positive(value);
    state_->options.point_size_pixels = value;
}

void Renderer::Update(const std::vector<GeometryBlock>& geometry, SceneLayer layer)
{
    state_->Require();
    state_->Geometry(geometry, layer);
}

void Renderer::Clear(SceneLayer layer)
{
    auto& s = *state_;
    s.Require();
    auto& p = s.GetPool(layer);
    std::vector<Index3D> keys;
    for (const auto& e : p.lookup)
        keys.push_back(e.first);
    for (auto key : keys)
        s.Erase(p, key);
}

void Renderer::SetCamera(const RigidTransform& pose)
{
    auto& s = *state_;
    s.Require();
    for (float v : pose.rotation)
        if (!std::isfinite(v))
            throw std::invalid_argument("Camera rotation must be finite");
    if (!IsFinite(pose.translation))
        throw std::invalid_argument("Camera position must be finite");
    s.camera = pose;
    s.camera_set = true;
    const float forward_x = pose.rotation[2], forward_y = pose.rotation[5];
    if (std::sqrt(forward_x * forward_x + forward_y * forward_y) > 1.0e-5F)
        s.navigation_heading = std::atan2(forward_y, forward_x);
    if (!s.external_trajectory)
    {
        const auto p = pose.translation;
        float distance_squared = std::numeric_limits<float>::infinity();
        if (!s.trajectory.empty())
        {
            const auto old = s.trajectory.back();
            const float x = p.x - old.x, y = p.y - old.y, z = p.z - old.z;
            distance_squared = x * x + y * y + z * z;
        }
        if (distance_squared >= s.options.trajectory_step_m * s.options.trajectory_step_m &&
            s.trajectory.size() < s.options.maximum_trajectory_points)
        {
            s.trajectory.push_back(p);
        }
    }
}

void Renderer::ReplaceTrajectory(const std::vector<Vector3f>& positions)
{
    auto& s = *state_;
    s.Require();
    if (positions.size() > s.options.maximum_trajectory_points)
        throw std::length_error("Trajectory exceeds configured capacity");
    for (auto point : positions)
        if (!IsFinite(point))
            throw std::invalid_argument("Trajectory must be finite");
    s.trajectory = positions;
    s.external_trajectory = true;
}

void Renderer::SetRawDepth(const RawDepthView& frame)
{
    auto& s = *state_;
    s.Require();
    const auto w = frame.depth.GetWidth(), h = frame.depth.GetHeight();
    if (!w || w != frame.rgb.GetWidth() || h != frame.rgb.GetHeight() ||
        w != std::size_t(frame.camera.GetWidth()) || h != std::size_t(frame.camera.GetHeight()) ||
        w > std::size_t(std::numeric_limits<GLsizei>::max()) / h)
        throw std::invalid_argument("Raw depth/color/calibration sizes differ");
    Positive(frame.minimum_depth_m);
    Positive(frame.maximum_depth_m);
    if (frame.minimum_depth_m > frame.maximum_depth_m)
        throw std::invalid_argument("Invalid raw depth range");
    static_assert(sizeof(Rgb8) == 3, "RGB texture pixels must occupy three bytes");
    Image(s.depth_texture, GL_R32F, int(w), int(h), GL_RED, GL_FLOAT, frame.depth.GetData(),
        frame.depth.GetRowStride());
    Image(s.rgb_texture, GL_RGB8, int(w), int(h), GL_RGB, GL_UNSIGNED_BYTE, frame.rgb.GetData(),
        frame.rgb.GetRowStride());
    detail::GlCheck("Upload raw depth images");
    s.raw_width = int(w);
    s.raw_height = int(h);
    s.calibration = {
        frame.camera.GetFx(), frame.camera.GetFy(), frame.camera.GetCx(), frame.camera.GetCy()};
    s.depth_range = {frame.minimum_depth_m, frame.maximum_depth_m};
    s.raw_ready = true;
}

void Renderer::SetOverlay(Nv12View frame)
{
    auto& s = *state_;
    s.Require();
    const auto w = frame.y.GetWidth(), h = frame.y.GetHeight();
    if (!w || (w & 1) || (h & 1) || w != frame.uv.GetWidth() || h / 2 != frame.uv.GetHeight() ||
        w > 16384 || h > 16384)
        throw std::invalid_argument("NV12 image planes have invalid dimensions");
    Image(s.y_texture, GL_R8, int(w), int(h), GL_RED, GL_UNSIGNED_BYTE, frame.y.GetData(),
        frame.y.GetRowStride());
    std::vector<std::uint8_t> tight;
    const auto* uv = frame.uv.GetData();
    auto stride = frame.uv.GetRowStride();
    if (stride & 1)
    {
        tight.reserve(w * h / 2);
        for (std::size_t row = 0; row < h / 2; ++row)
            tight.insert(tight.end(), frame.uv.Row(row), frame.uv.Row(row) + w);
        uv = tight.data();
        stride = w;
    }
    Image(s.uv_texture, GL_RG8, int(w / 2), int(h / 2), GL_RG, GL_UNSIGNED_BYTE, uv, stride / 2);
    detail::GlCheck("Upload NV12 image");
    s.overlay_width = int(w);
    s.overlay_height = int(h);
    s.nv12_ready = true;
}

void Renderer::SetOverlay(Nv12Buffer input)
{
    auto& s = *state_;
    s.Require();
    if (input.dma_fd < 0 || input.width <= 0 || input.height <= 0 || (input.width & 1) ||
        (input.height & 1) || input.width > 16384 || input.height > 16384 ||
        input.stride_bytes < input.width ||
        input.stride_bytes > std::numeric_limits<int>::max() / input.height)
        throw std::invalid_argument("Invalid NV12 DMA image");
    if (!Extension("GL_OES_EGL_image_external_essl3"))
        throw std::runtime_error("External NV12 sampling is unavailable");
    if (!s.external)
        s.external = detail::GraphicsProgram(detail::kQuadVertex, detail::kExternalFragment);
    const auto imported = s.output->ImportNv12(input);
    GLuint source = 0;
    try
    {
        glGenTextures(1, &source);
        glBindTexture(GL_TEXTURE_EXTERNAL_OES, source);
        glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        s.output->ImageTexture(GL_TEXTURE_EXTERNAL_OES, imported);
        Image(s.dma_texture, GL_RGBA8, input.width, input.height, GL_RGBA, GL_UNSIGNED_BYTE,
            nullptr, 0);
        glBindFramebuffer(GL_FRAMEBUFFER, s.dma_target);
        glFramebufferTexture2D(
            GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, s.dma_texture, 0);
        if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
            throw std::runtime_error("NV12 copy framebuffer incomplete");
        glViewport(0, 0, input.width, input.height);
        glDisable(GL_DEPTH_TEST);
        s.Quad(s.external, source, 0, {-1, -1, 1, 1});
        detail::WaitGpu();
        detail::GlCheck("Copy NV12 DMA image");
        glDeleteTextures(1, &source);
        s.output->ReleaseImage(imported);
        s.dma_width = input.width;
        s.dma_height = input.height;
    }
    catch (...)
    {
        if (source)
            glDeleteTextures(1, &source);
        s.output->ReleaseImage(imported);
        throw;
    }
}

void Renderer::ClearImages()
{
    state_->Require();
    state_->raw_ready = state_->nv12_ready = false;
    state_->dma_width = state_->dma_height = 0;
}

FrameView Renderer::Render(const std::function<void(int, int)>& callback)
{
    auto& s = *state_;
    s.Require();
    s.busy = true;

    struct Reset
    {
        bool& flag;

        ~Reset() { flag = false; }
    } reset{s.busy};

    const auto start = Clock::now();
    const auto target = s.output->Begin();
    const int w = s.output->GetWidth(), h = s.output->GetHeight();
    glBindFramebuffer(GL_FRAMEBUFFER, target);
    glViewport(0, 0, w, h);
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_BLEND);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glClearColor(s.options.clear_color[0], s.options.clear_color[1], s.options.clear_color[2],
        s.options.clear_color[3]);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    s.stats.visible_blocks = 0;
    const bool split = s.mode == ViewMode::kSurfaceAndDistance;
    glViewport(0, 0, split ? w / 2 : w, h);
    if (s.raw_ready)
    {
        glUseProgram(s.raw);
        Matrix(s.raw, s.projections[0]);
        Scalar(s.raw, "diameter", s.options.point_size_pixels);
        Integer(s.raw, "round_points", 1);
        glUniform2i(glGetUniformLocation(s.raw, "image_size"), s.raw_width, s.raw_height);
        glUniform4fv(glGetUniformLocation(s.raw, "calibration"), 1, s.calibration.data());
        glUniform2fv(glGetUniformLocation(s.raw, "valid_depth"), 1, s.depth_range.data());
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, s.depth_texture);
        Integer(s.raw, "depth_map", 0);
        glActiveTexture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_2D, s.rgb_texture);
        Integer(s.raw, "color_map", 1);
        glBindVertexArray(s.empty_array);
        glDrawArrays(GL_POINTS, 0, s.raw_width * s.raw_height);
    }
    else
        s.DrawPool(s.pools[0], s.projections[0]);
    s.CameraGeometry(false);
    if (split)
    {
        glViewport(w / 2, 0, w - w / 2, h);
        s.DrawPool(s.pools[1], s.projections[1]);
        glDisable(GL_DEPTH_TEST);
        s.CameraGeometry(true);
    }
    glViewport(0, 0, w, h);
    glDisable(GL_DEPTH_TEST);
    if (s.nv12_ready)
    {
        float scale = 1;
        if (s.options.overlay_maximum_width > 0)
            scale = std::min(scale, float(s.options.overlay_maximum_width) / s.overlay_width);
        scale = std::min(scale, float(std::max(1, w - s.options.overlay_x)) / s.overlay_width);
        scale = std::min(scale, float(std::max(1, h - s.options.overlay_y)) / s.overlay_height);
        const float left = -1 + 2.0F * s.options.overlay_x / w,
                    top = 1 - 2.0F * s.options.overlay_y / h;
        s.Quad(s.nv12, s.y_texture, s.uv_texture,
            {left, top - 2 * s.overlay_height * scale / h, left + 2 * s.overlay_width * scale / w,
                top});
    }
    if (s.dma_width > 0)
    {
        const int available = split ? w / 2 : w;
        float scale = std::min(float(std::max(1, available - 32)) / s.dma_width,
            float(std::max(1, h / 3)) / s.dma_height);
        const int width = std::max(1, int(s.dma_width * scale)),
                    height = std::max(1, int(s.dma_height * scale));
        glViewport(16, 16, width, height);
        s.Quad(s.rgba, s.dma_texture, 0, {-1, -1, 1, 1});
    }
    glViewport(0, 0, w, h);
    s.stats.prepare_ms = Milliseconds(start);
    if (callback)
        callback(w, h);
    s.stats.draw_ms = Milliseconds(start);
    const auto fence = Clock::now();
    detail::WaitGpu();
    s.stats.fence_ms = Milliseconds(fence);
    detail::GlCheck("Draw scene");
    s.CountGeometry();
    s.frame = s.output->Present(s.stats.frames);
    s.stats.page_flip_ms = s.output->FlipMs();
    ++s.stats.frames;
    return s.frame;
}

FrameView Renderer::GetCurrentFrame() const
{
    if (!state_->output || state_->frame.dma_fd < 0)
        throw std::logic_error("No completed rendered frame");
    return state_->frame;
}

}  // namespace spacemit_mapping::rendering
