// SPDX-License-Identifier: Apache-2.0
/**
 * @file mapping_backend.h
 * @brief Declares the private C-linkage boundary used by the Mapping library.
 */

#ifndef MAPPING_BACKEND_H
#define MAPPING_BACKEND_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define SPACEMIT_MAPPING_ABI_VERSION 1u

    typedef struct spacemit_mapping_map spacemit_mapping_map;
    typedef struct spacemit_mapping_distance spacemit_mapping_distance;
    typedef struct spacemit_mapping_snapshot spacemit_mapping_snapshot;
    typedef struct spacemit_mapping_renderer spacemit_mapping_renderer;

    typedef int32_t spacemit_mapping_status;
#define SPACEMIT_MAPPING_OK 0
#define SPACEMIT_MAPPING_INVALID_ARGUMENT 1
#define SPACEMIT_MAPPING_INVALID_STATE 2
#define SPACEMIT_MAPPING_NOT_SUPPORTED 3
#define SPACEMIT_MAPPING_BUFFER_TOO_SMALL 4
#define SPACEMIT_MAPPING_OUT_OF_MEMORY 5
#define SPACEMIT_MAPPING_BACKEND_ERROR 6

#define SPACEMIT_MAPPING_CAP_RGBD UINT64_C(1)
#define SPACEMIT_MAPPING_CAP_DISTANCE UINT64_C(2)
#define SPACEMIT_MAPPING_CAP_DISTANCE_SLICE UINT64_C(4)
#define SPACEMIT_MAPPING_CAP_SURFACE_POINTS UINT64_C(8)
#define SPACEMIT_MAPPING_CAP_RENDERING UINT64_C(16)
#define SPACEMIT_MAPPING_CAP_EXCLUSION_MASK UINT64_C(32)
#define SPACEMIT_MAPPING_CAP_RVV_FUSION UINT64_C(64)

    /* All distances are metres. Transforms map camera coordinates to map coordinates.
     * Rotation is a row-major 3x3 matrix. Image coordinates are x right, y down, z forward.
     * Initializers require storage of at least sizeof(the current record) and write that
     * entire record without reading an uninitialized struct_size. Use the corresponding
     * initializer before passing option/input records.
     * All input arrays and descriptors are borrowed only until the function returns.
     * A map, distance object or renderer has one serialized caller. Independent objects
     * may be called concurrently. Immutable snapshots may cross threads and outlive their
     * producer; every owned snapshot reference is balanced by snapshot_release().
     * No exception crosses this interface. last_error() is thread-local, borrowed until
     * the next API operation on the same thread, and is meaningful after an error status.
     */
    typedef struct spacemit_mapping_vec3
    {
        float x, y, z;
    } spacemit_mapping_vec3;

    typedef struct spacemit_mapping_pose
    {
        float rotation[9];
        float translation[3];
    } spacemit_mapping_pose;

    typedef struct spacemit_mapping_camera
    {
        uint32_t width, height;
        float fx, fy, cx, cy;
    } spacemit_mapping_camera;

    /* An opaque stable identifier within a map/update stream. Never interpret either
     * word as a spatial index, storage address, voxel size or implementation type. */
    typedef struct spacemit_mapping_chunk_key
    {
        uint64_t low, high;
    } spacemit_mapping_chunk_key;

    typedef struct spacemit_mapping_chunk_info
    {
        spacemit_mapping_chunk_key key;
        uint32_t removed;
        uint32_t reserved;
    } spacemit_mapping_chunk_info;

    /* A borrowed reference to one item in an immutable snapshot. The snapshot must
     * remain retained through the consuming call. Item selection enables bounded,
     * last-write-wins application queues without exposing a storage payload. */
    typedef struct spacemit_mapping_change
    {
        const spacemit_mapping_snapshot* snapshot;
        uint64_t item;
    } spacemit_mapping_change;

    typedef struct spacemit_mapping_map_options
    {
        uint32_t struct_size, abi_version;
        float resolution_m;
        float surface_truncation_m;
        float maximum_observation_distance_m;
        float invalid_observation_decay;
        uint64_t pending_change_limit;
    } spacemit_mapping_map_options;

    typedef struct spacemit_mapping_rgbd_frame
    {
        uint32_t struct_size, abi_version;
        int64_t timestamp_ns;
        spacemit_mapping_camera camera;
        spacemit_mapping_pose map_from_camera;
        const float* depth_m;
        uint64_t depth_bytes, depth_stride_bytes;
        const uint8_t* rgb8;
        uint64_t rgb_bytes, rgb_stride_bytes;
        /* Optional byte mask: nonzero excludes a pixel from geometry AND color. */
        const uint8_t* exclude_mask;
        uint64_t mask_bytes, mask_stride_bytes;
    } spacemit_mapping_rgbd_frame;

    typedef struct spacemit_mapping_integration_stats
    {
        uint64_t allocated_chunks, candidate_samples, changed_chunks;
    } spacemit_mapping_integration_stats;

    typedef struct spacemit_mapping_distance_options
    {
        uint32_t struct_size, abi_version;
        float maximum_distance_m;
        float minimum_surface_confidence;
    } spacemit_mapping_distance_options;

    typedef struct spacemit_mapping_distance_request
    {
        uint32_t struct_size, abi_version;
        /* 0 updates a volume; 1 updates a horizontal distance slice. */
        uint32_t slice, all_input;
        float minimum_height_m, maximum_height_m, output_height_m;
    } spacemit_mapping_distance_request;

    typedef struct spacemit_mapping_distance_stats
    {
        uint64_t input_chunks, changed_chunks, propagated_chunks, resident_chunks;
    } spacemit_mapping_distance_stats;

    typedef struct spacemit_mapping_surface_options
    {
        uint32_t struct_size, abi_version;
        float minimum_confidence, surface_band_m;
        float minimum_height_m, maximum_height_m;
        uint32_t interpolate_surface;
        uint32_t reserved;
    } spacemit_mapping_surface_options;

    typedef struct spacemit_mapping_surface_point
    {
        float x, y, z;
        /* Packed 0xAARRGGBB. */
        uint32_t rgba;
    } spacemit_mapping_surface_point;

    typedef struct spacemit_mapping_renderer_options
    {
        uint32_t struct_size, abi_version;
        const char *render_device, *display_device;
        uint32_t width, height;
        uint32_t headless, split_view;
        uint64_t maximum_chunks;
        /* A zero geometry capacity selects the backend default. */
        uint64_t maximum_vertices_per_chunk, maximum_indices_per_chunk;
        uint64_t maximum_trajectory_points;
        float point_size_pixels, trajectory_step_m, camera_axis_m;
        float clear_rgba[4];
        uint32_t frustum_culling, colored_cells, wait_for_display, secondary_camera_indicator;
        float secondary_fov_degrees, secondary_fov_range_m, secondary_marker_m;
        float secondary_marker_pixels, secondary_overlay_height_m;
        int32_t overlay_x, overlay_y, overlay_maximum_width;
    } spacemit_mapping_renderer_options;

    typedef struct spacemit_mapping_render_stats
    {
        uint64_t frames, updates, removals, evictions, uploaded_bytes, compute_dispatches;
        uint64_t resident_chunks, visible_chunks, resident_vertices, gpu_capacity_bytes;
        uint32_t indexed_multi_draw, reserved;
        double prepare_ms, draw_ms, fence_ms, page_flip_ms;
        double apply_changes_ms, prepare_geometry_ms, submit_geometry_ms;
        uint64_t input_chunks, output_chunks;
    } spacemit_mapping_render_stats;

/* Byte order B, G, R, unused on little-endian targets (DRM XRGB8888). */
#define SPACEMIT_MAPPING_PIXEL_BGRX8 1u

    typedef struct spacemit_mapping_render_frame
    {
        int32_t dma_fd;
        uint32_t width, height, stride_bytes;
        uint32_t pixel_format;
        uint64_t sequence;
    } spacemit_mapping_render_frame;

    typedef struct spacemit_mapping_nv12_overlay
    {
        int32_t dma_fd;
        uint32_t width, height, stride_bytes;
    } spacemit_mapping_nv12_overlay;

    /* Called synchronously with the rendering GL context current. The framebuffer
     * is bound by the library. It must not reenter/destroy this renderer or throw.
     * Rendered-frame DMA fd is borrowed until the next render/close operation;
     * duplicate/import it within that lifetime before handing it to another thread. */
    typedef void (*spacemit_mapping_overlay_callback)(void* user, uint32_t width, uint32_t height);

    uint32_t spacemit_mapping_abi_version(void);
    const char* spacemit_mapping_version(void);
    uint64_t spacemit_mapping_capabilities(void);
    const char* spacemit_mapping_last_error(void);
    void spacemit_mapping_pose_identity(spacemit_mapping_pose* pose);
    void spacemit_mapping_map_options_init(spacemit_mapping_map_options* options);
    void spacemit_mapping_rgbd_frame_init(spacemit_mapping_rgbd_frame* frame);
    void spacemit_mapping_distance_options_init(spacemit_mapping_distance_options* options);
    void spacemit_mapping_distance_request_init(spacemit_mapping_distance_request* request);
    void spacemit_mapping_surface_options_init(spacemit_mapping_surface_options* options);
    void spacemit_mapping_renderer_options_init(spacemit_mapping_renderer_options* options);

    spacemit_mapping_status spacemit_mapping_map_create(
        const spacemit_mapping_map_options* options, spacemit_mapping_map** output);
    void spacemit_mapping_map_destroy(spacemit_mapping_map* map);
    spacemit_mapping_status spacemit_mapping_map_clear(spacemit_mapping_map* map);
    spacemit_mapping_status spacemit_mapping_map_integrate_rgbd(spacemit_mapping_map* map,
        const spacemit_mapping_rgbd_frame* frame, spacemit_mapping_integration_stats* stats);
    spacemit_mapping_status spacemit_mapping_map_chunk_count(
        const spacemit_mapping_map* map, uint64_t* count);
    spacemit_mapping_status spacemit_mapping_map_capture_changes(
        const spacemit_mapping_map* map, spacemit_mapping_snapshot** output);
    spacemit_mapping_status spacemit_mapping_map_capture_all(
        const spacemit_mapping_map* map, spacemit_mapping_snapshot** output);
    spacemit_mapping_status spacemit_mapping_map_capture_keys(const spacemit_mapping_map* map,
        const spacemit_mapping_chunk_key* keys, uint64_t count, spacemit_mapping_snapshot** output);
    spacemit_mapping_status spacemit_mapping_map_apply(
        spacemit_mapping_map* map, const spacemit_mapping_change* changes, uint64_t count);
    spacemit_mapping_status spacemit_mapping_map_clear_outside(spacemit_mapping_map* map,
        spacemit_mapping_vec3 center, float radius_m, spacemit_mapping_snapshot** removed);
    /* Visit each mesh vertex synchronously. Vertices on block boundaries may be shared. */
    spacemit_mapping_status spacemit_mapping_map_mesh_vertices(const spacemit_mapping_map* map,
        float minimum_weight, void* context, void (*append)(void*, float, float, float));
    /* Returns at most capacity uniformly subsampled points, in caller-owned storage.
     * total_available reports the unthinned count. A null output/capacity=0 is a count
     * query. This query does not expose any storage block or voxel layout. */
    spacemit_mapping_status spacemit_mapping_map_surface_points(const spacemit_mapping_map* map,
        const spacemit_mapping_surface_options* options, spacemit_mapping_surface_point* output,
        uint64_t capacity, uint64_t* written, uint64_t* total_available);

    void spacemit_mapping_snapshot_retain(const spacemit_mapping_snapshot* snapshot);
    void spacemit_mapping_snapshot_release(const spacemit_mapping_snapshot* snapshot);
    spacemit_mapping_status spacemit_mapping_snapshot_count(
        const spacemit_mapping_snapshot* snapshot, uint64_t* count);
    spacemit_mapping_status spacemit_mapping_snapshot_item(
        const spacemit_mapping_snapshot* snapshot, uint64_t index,
        spacemit_mapping_chunk_info* output);
    spacemit_mapping_status spacemit_mapping_snapshot_select(
        const spacemit_mapping_change* changes, uint64_t count, spacemit_mapping_snapshot** output);

    spacemit_mapping_status spacemit_mapping_distance_create(float resolution_m,
        const spacemit_mapping_distance_options* options, spacemit_mapping_distance** output);
    void spacemit_mapping_distance_destroy(spacemit_mapping_distance* distance);
    spacemit_mapping_status spacemit_mapping_distance_update(spacemit_mapping_distance* distance,
        const spacemit_mapping_map* map, const spacemit_mapping_chunk_key* keys, uint64_t count,
        const spacemit_mapping_distance_request* request, spacemit_mapping_distance_stats* stats);
    /* Retire unsupported output after update() has propagated removal effects.
     * Includes removed slice columns in the next captured geometry update. */
    spacemit_mapping_status spacemit_mapping_distance_retire(spacemit_mapping_distance* distance,
        const spacemit_mapping_map* map, const spacemit_mapping_chunk_key* removed, uint64_t count,
        const spacemit_mapping_distance_request* request);
    spacemit_mapping_status spacemit_mapping_distance_capture_geometry(
        const spacemit_mapping_distance* distance, uint32_t slice,
        spacemit_mapping_snapshot** output);
    spacemit_mapping_status spacemit_mapping_distance_chunk_count(
        const spacemit_mapping_distance* distance, uint32_t slice, uint64_t* count);
    /* found is 0 for unknown space; distance is left untouched for that item. */
    spacemit_mapping_status spacemit_mapping_distance_query(
        const spacemit_mapping_distance* distance, const spacemit_mapping_vec3* positions,
        uint64_t count, uint32_t slice, float* distances_m, uint8_t* found);

    spacemit_mapping_status spacemit_mapping_renderer_create(
        const spacemit_mapping_renderer_options* options, spacemit_mapping_renderer** output);
    void spacemit_mapping_renderer_destroy(spacemit_mapping_renderer* renderer);
    spacemit_mapping_status spacemit_mapping_renderer_open(spacemit_mapping_renderer* renderer);
    spacemit_mapping_status spacemit_mapping_renderer_close(spacemit_mapping_renderer* renderer);
    /* Projection matrices are column-major clip_from_map; layer 0=surface, 1=distance. */
    spacemit_mapping_status spacemit_mapping_renderer_projection(
        spacemit_mapping_renderer* renderer, const float matrix[16], uint32_t layer);
    spacemit_mapping_status spacemit_mapping_renderer_camera(
        spacemit_mapping_renderer* renderer, const spacemit_mapping_pose* pose);
    spacemit_mapping_status spacemit_mapping_renderer_trajectory(
        spacemit_mapping_renderer* renderer, const spacemit_mapping_vec3* points, uint64_t count);
    spacemit_mapping_status spacemit_mapping_renderer_overlay(
        spacemit_mapping_renderer* renderer, const spacemit_mapping_nv12_overlay* frame);
    spacemit_mapping_status spacemit_mapping_renderer_surface(spacemit_mapping_renderer* renderer,
        const spacemit_mapping_change* changes, uint64_t count,
        const spacemit_mapping_surface_options* options);
    spacemit_mapping_status spacemit_mapping_renderer_geometry(spacemit_mapping_renderer* renderer,
        const spacemit_mapping_change* changes, uint64_t count, uint32_t layer);
    spacemit_mapping_status spacemit_mapping_renderer_render(spacemit_mapping_renderer* renderer,
        spacemit_mapping_overlay_callback overlay, void* user,
        spacemit_mapping_render_frame* frame);
    spacemit_mapping_status spacemit_mapping_renderer_frame(
        const spacemit_mapping_renderer* renderer, spacemit_mapping_render_frame* frame);
    spacemit_mapping_status spacemit_mapping_renderer_statistics(
        const spacemit_mapping_renderer* renderer, spacemit_mapping_render_stats* stats);

#ifdef __cplusplus
}
#endif
#endif  // MAPPING_BACKEND_H
