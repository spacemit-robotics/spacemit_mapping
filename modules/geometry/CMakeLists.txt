add_library(spacemit_mapping_geometry
    src/rigid_transform.cpp
    src/camera.cpp
    src/plane.cpp
    src/pointcloud.cpp
    src/lidar.cpp
    src/bounding_shape.cpp)
add_library(spacemit_mapping::geometry ALIAS spacemit_mapping_geometry)
set_target_properties(spacemit_mapping_geometry PROPERTIES
    EXPORT_NAME geometry
    POSITION_INDEPENDENT_CODE ON)
target_link_libraries(spacemit_mapping_geometry PUBLIC spacemit_mapping::core)
target_include_directories(spacemit_mapping_geometry PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(spacemit_mapping_geometry PRIVATE -Wall -Wextra -Wpedantic)
endif()
install(TARGETS spacemit_mapping_geometry EXPORT spacemit_mapping_modulesTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

if(SPACEMIT_MAPPING_BUILD_TESTS)
    foreach(test_name IN ITEMS geometry lidar_pointcloud)
        add_executable(test_${test_name} test/test_${test_name}.cpp)
        target_link_libraries(test_${test_name} PRIVATE spacemit_mapping::geometry)
        if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
            target_compile_options(test_${test_name} PRIVATE -Wall -Wextra -Wpedantic)
        endif()
        add_test(NAME geometry.${test_name} COMMAND test_${test_name})
    endforeach()
endif()
