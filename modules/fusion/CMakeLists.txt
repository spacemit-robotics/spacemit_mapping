add_library(spacemit_mapping_fusion src/kernels.cpp src/kernels_scalar.cpp
    src/frame_workspace.cpp src/tsdf_fusion.cpp src/occupancy_fusion.cpp
    src/appearance.cpp src/appearance_candidates.cpp src/depth_trace.cpp)
add_library(spacemit_mapping::fusion ALIAS spacemit_mapping_fusion)
set_target_properties(spacemit_mapping_fusion PROPERTIES
    EXPORT_NAME fusion
    POSITION_INDEPENDENT_CODE ON)
target_link_libraries(spacemit_mapping_fusion PUBLIC
    spacemit_mapping::geometry spacemit_mapping::map_storage)
target_include_directories(spacemit_mapping_fusion PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_compile_definitions(spacemit_mapping_fusion PRIVATE
    SPACEMIT_MAPPING_FUSION_RVV=${SPACEMIT_MAPPING_COMPILED_RVV})
if(SPACEMIT_MAPPING_COMPILED_RVV)
    target_sources(spacemit_mapping_fusion PRIVATE src/kernels_rvv.cpp)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(spacemit_mapping_fusion PRIVATE -Wall -Wextra -Wpedantic)
endif()
install(TARGETS spacemit_mapping_fusion EXPORT spacemit_mapping_modulesTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
if(SPACEMIT_MAPPING_BUILD_TESTS)
    add_executable(test_fusion_kernels test/test_fusion_kernels.cpp)
    target_link_libraries(test_fusion_kernels PRIVATE spacemit_mapping::fusion)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_fusion_kernels PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    add_test(NAME fusion.kernels COMMAND test_fusion_kernels)
    add_executable(test_fusion_frames test/test_fusion_frames.cpp)
    target_link_libraries(test_fusion_frames PRIVATE spacemit_mapping::fusion)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_fusion_frames PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    add_test(NAME fusion.tsdf_frames COMMAND test_fusion_frames tsdf)
    add_test(NAME fusion.occupancy_frames COMMAND test_fusion_frames occupancy)
    add_executable(test_appearance test/test_appearance.cpp)
    target_link_libraries(test_appearance PRIVATE spacemit_mapping::fusion)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_appearance PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    add_test(NAME fusion.appearance COMMAND test_appearance)
    add_executable(test_lidar_arithmetic test/test_lidar_arithmetic.cpp)
    target_link_libraries(test_lidar_arithmetic PRIVATE spacemit_mapping::fusion)
    target_include_directories(test_lidar_arithmetic PRIVATE src)
    target_compile_definitions(test_lidar_arithmetic PRIVATE
        SPACEMIT_MAPPING_FUSION_RVV=${SPACEMIT_MAPPING_COMPILED_RVV})
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_lidar_arithmetic PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    add_test(NAME fusion.lidar_arithmetic COMMAND test_lidar_arithmetic)
endif()
