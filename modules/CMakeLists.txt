cmake_minimum_required(VERSION 3.22)
project(spacemit_mapping_modules VERSION 0.1.0 LANGUAGES CXX)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_BINARY_DIR)
    message(FATAL_ERROR "Use an out-of-source build directory.")
endif()

option(SPACEMIT_MAPPING_BUILD_TESTS "Build module contract tests" ON)
option(SPACEMIT_MAPPING_BUILD_EXAMPLES "Build C++ usage examples" ON)
option(SPACEMIT_MAPPING_ENABLE_RVV "Enable compiler-supported RVV backends" ON)
option(SPACEMIT_MAPPING_BUILD_RENDERING "Build optional GLES/DRM rendering" OFF)
option(SPACEMIT_MAPPING_BUILD_MAP_IO "Build optional map persistence" OFF)
option(SPACEMIT_MAPPING_MAP_IO_SQLITE "Build the optional SQLite archive adapter" OFF)
option(BUILD_SHARED_LIBS "Build shared module libraries" OFF)

if(SPACEMIT_MAPPING_MAP_IO_SQLITE AND NOT SPACEMIT_MAPPING_BUILD_MAP_IO)
    message(FATAL_ERROR "SPACEMIT_MAPPING_MAP_IO_SQLITE requires SPACEMIT_MAPPING_BUILD_MAP_IO.")
endif()
if(UNIX AND NOT APPLE)
    set(CMAKE_BUILD_RPATH_USE_ORIGIN ON)
    set(CMAKE_INSTALL_RPATH "$ORIGIN")
endif()

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
include(CheckCXXSourceCompiles)

set(SPACEMIT_MAPPING_COMPILED_RVV 0)
if(SPACEMIT_MAPPING_ENABLE_RVV)
    # A reconfigured build may have a different target ISA.
    unset(SPACEMIT_MAPPING_COMPILER_SUPPORTS_RVV CACHE)
    check_cxx_source_compiles("
        #ifndef __riscv_vector
        #error RVV is not enabled for this compiler target
        #endif
        #include <riscv_vector.h>
        int main() { return __riscv_vsetvl_e32m1(1) == 0; }
    " SPACEMIT_MAPPING_COMPILER_SUPPORTS_RVV)
    if(SPACEMIT_MAPPING_COMPILER_SUPPORTS_RVV)
        set(SPACEMIT_MAPPING_COMPILED_RVV 1)
    endif()
endif()

message(STATUS "Mapping RVV backend: ${SPACEMIT_MAPPING_COMPILED_RVV}")

if(SPACEMIT_MAPPING_BUILD_TESTS)
    enable_testing()
endif()
add_subdirectory(core)
add_subdirectory(geometry)
add_subdirectory(map_storage)
add_subdirectory(fusion)
add_subdirectory(distance_field)
add_subdirectory(surface)
add_subdirectory(mapping)
if(SPACEMIT_MAPPING_BUILD_MAP_IO)
    add_subdirectory(map_io)
endif()
if(SPACEMIT_MAPPING_BUILD_RENDERING)
    add_subdirectory(rendering)
endif()

if(SPACEMIT_MAPPING_BUILD_EXAMPLES)
    add_executable(spacemit_mapping_core_example
        ../examples/core_consumer/core_consumer.cpp)
    target_link_libraries(spacemit_mapping_core_example PRIVATE spacemit_mapping::core)
    add_executable(spacemit_mapping_geometry_example
        ../examples/geometry_consumer/geometry_consumer.cpp)
    target_link_libraries(spacemit_mapping_geometry_example PRIVATE spacemit_mapping::geometry)
    add_executable(spacemit_mapping_storage_example
        ../examples/storage_consumer/storage_consumer.cpp)
    target_link_libraries(spacemit_mapping_storage_example PRIVATE spacemit_mapping::map_storage)
    add_executable(spacemit_mapping_fusion_example
        ../examples/fusion_consumer/fusion_consumer.cpp)
    target_link_libraries(spacemit_mapping_fusion_example PRIVATE spacemit_mapping::fusion)
    add_executable(spacemit_mapping_distance_example
        ../examples/distance_consumer/distance_consumer.cpp)
    target_link_libraries(spacemit_mapping_distance_example PRIVATE
        spacemit_mapping::distance_field)
    add_executable(spacemit_mapping_surface_example
        ../examples/surface_consumer/surface_consumer.cpp)
    target_link_libraries(spacemit_mapping_surface_example PRIVATE spacemit_mapping::surface)
    add_executable(spacemit_mapping_session_example
        ../examples/mapping_consumer/mapping_consumer.cpp)
    target_link_libraries(spacemit_mapping_session_example PRIVATE spacemit_mapping::mapping)
    if(SPACEMIT_MAPPING_BUILD_RENDERING)
        add_executable(spacemit_mapping_rendering_example
            ../examples/rendering_consumer/rendering_consumer.cpp)
        target_link_libraries(spacemit_mapping_rendering_example PRIVATE
            spacemit_mapping::rendering)
    endif()
    if(SPACEMIT_MAPPING_BUILD_MAP_IO)
        add_executable(spacemit_mapping_map_io_example
            ../examples/map_io_consumer/map_io_consumer.cpp)
        target_link_libraries(spacemit_mapping_map_io_example PRIVATE spacemit_mapping::map_io)
        if(SPACEMIT_MAPPING_MAP_IO_SQLITE)
            add_executable(spacemit_mapping_map_sqlite_example
                ../examples/map_sqlite_consumer/map_sqlite_consumer.cpp)
            target_link_libraries(spacemit_mapping_map_sqlite_example PRIVATE
                spacemit_mapping::map_sqlite)
        endif()
    endif()
endif()

set(modules_config_directory "${CMAKE_INSTALL_LIBDIR}/cmake/spacemit_mapping_modules")
configure_package_config_file(
    ../cmake/spacemit_mapping_modules_config.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/spacemit_mapping_modulesConfig.cmake"
    INSTALL_DESTINATION "${modules_config_directory}")
write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/spacemit_mapping_modulesConfigVersion.cmake"
    VERSION "${PROJECT_VERSION}" COMPATIBILITY SameMajorVersion)
install(FILES
    "${CMAKE_CURRENT_BINARY_DIR}/spacemit_mapping_modulesConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/spacemit_mapping_modulesConfigVersion.cmake"
    DESTINATION "${modules_config_directory}")
install(EXPORT spacemit_mapping_modulesTargets
    NAMESPACE spacemit_mapping::
    DESTINATION "${modules_config_directory}")
install(FILES ../LICENSE surface/LICENSE.cube_cases
    DESTINATION "${CMAKE_INSTALL_DATADIR}/licenses/spacemit_mapping")
install(FILES ../README.md ../LICENSE DESTINATION "${CMAKE_INSTALL_DOCDIR}")
# Keep the SDK references in the installed README usable without the source tree.
install(FILES ../examples/sdk_consumer/CMakeLists.txt ../examples/sdk_consumer/sdk_consumer.cpp
    DESTINATION "${CMAKE_INSTALL_DOCDIR}/examples/sdk_consumer")
install(FILES ../src/include/spacemit_mapping.h
    DESTINATION "${CMAKE_INSTALL_DOCDIR}/src/include")
set(spacemit_mapping_documents
    ../docs/algorithms.md
    ../docs/map_sessions.md
    ../docs/map_io.md
    ../docs/rendering.md)
install(FILES ${spacemit_mapping_documents} DESTINATION "${CMAKE_INSTALL_DOCDIR}/docs")
install(FILES surface/LICENSE.cube_cases
    DESTINATION "${CMAKE_INSTALL_DOCDIR}/modules/surface")
