find_package(PkgConfig REQUIRED)
pkg_check_modules(SPACEMIT_MAPPING_EGL REQUIRED IMPORTED_TARGET egl)
pkg_check_modules(SPACEMIT_MAPPING_GLES REQUIRED IMPORTED_TARGET glesv2)
pkg_check_modules(SPACEMIT_MAPPING_GBM REQUIRED IMPORTED_TARGET gbm)
pkg_check_modules(SPACEMIT_MAPPING_DRM REQUIRED IMPORTED_TARGET libdrm)

add_library(spacemit_mapping_rendering src/scene.cpp src/output.cpp src/renderer.cpp)
add_library(spacemit_mapping::rendering ALIAS spacemit_mapping_rendering)
set_target_properties(spacemit_mapping_rendering PROPERTIES
    EXPORT_NAME rendering POSITION_INDEPENDENT_CODE ON)
target_link_libraries(spacemit_mapping_rendering
    PUBLIC spacemit_mapping::surface spacemit_mapping::distance_field
    PRIVATE PkgConfig::SPACEMIT_MAPPING_EGL PkgConfig::SPACEMIT_MAPPING_GLES
        PkgConfig::SPACEMIT_MAPPING_GBM PkgConfig::SPACEMIT_MAPPING_DRM ${CMAKE_DL_LIBS})
target_include_directories(spacemit_mapping_rendering PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(spacemit_mapping_rendering PRIVATE -Wall -Wextra -Wpedantic)
endif()
install(TARGETS spacemit_mapping_rendering EXPORT spacemit_mapping_modulesTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
if(SPACEMIT_MAPPING_BUILD_TESTS)
    add_executable(test_render_scene test/test_render_scene.cpp)
    target_link_libraries(test_render_scene PRIVATE spacemit_mapping::rendering)
    add_test(NAME rendering.scene COMMAND test_render_scene)
    add_executable(test_renderer test/test_renderer.cpp)
    target_link_libraries(test_renderer PRIVATE
        spacemit_mapping::rendering PkgConfig::SPACEMIT_MAPPING_GLES)
    add_test(NAME rendering.lifecycle COMMAND test_renderer)
    # Explicit device check; normal CTest must remain usable without DRI access.
    add_executable(test_render_device test/test_render_device.cpp)
    target_link_libraries(test_render_device PRIVATE
        spacemit_mapping::rendering PkgConfig::SPACEMIT_MAPPING_GLES)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_render_scene PRIVATE -Wall -Wextra -Wpedantic)
        target_compile_options(test_renderer PRIVATE -Wall -Wextra -Wpedantic)
        target_compile_options(test_render_device PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endif()
