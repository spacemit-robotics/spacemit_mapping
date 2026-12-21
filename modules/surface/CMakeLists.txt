add_library(spacemit_mapping_surface
    src/mesh.cpp src/appearance.cpp src/points.cpp src/topology.cpp)
add_library(spacemit_mapping::surface ALIAS spacemit_mapping_surface)
set_target_properties(spacemit_mapping_surface PROPERTIES
    EXPORT_NAME surface POSITION_INDEPENDENT_CODE ON)
target_link_libraries(spacemit_mapping_surface PUBLIC spacemit_mapping::map_storage)
target_include_directories(spacemit_mapping_surface PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(spacemit_mapping_surface PRIVATE -Wall -Wextra -Wpedantic)
endif()
install(TARGETS spacemit_mapping_surface EXPORT spacemit_mapping_modulesTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
if(SPACEMIT_MAPPING_BUILD_TESTS)
    add_executable(test_surface test/test_surface.cpp)
    target_link_libraries(test_surface PRIVATE spacemit_mapping::surface)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_surface PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    add_test(NAME surface.topology COMMAND test_surface topology)
    add_test(NAME surface.state COMMAND test_surface state)
    add_test(NAME surface.weld COMMAND test_surface weld)
    add_test(NAME surface.appearance_points COMMAND test_surface appearance_points)
endif()
