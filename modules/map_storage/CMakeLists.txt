find_package(Threads REQUIRED)
add_library(spacemit_mapping_map_storage
    src/grid.cpp
    src/layer.cpp
    src/layer_registry.cpp
    src/change_tracker.cpp)
add_library(spacemit_mapping::map_storage ALIAS spacemit_mapping_map_storage)
set_target_properties(spacemit_mapping_map_storage PROPERTIES
    EXPORT_NAME map_storage
    POSITION_INDEPENDENT_CODE ON)
target_link_libraries(spacemit_mapping_map_storage PUBLIC spacemit_mapping::core Threads::Threads)
target_include_directories(spacemit_mapping_map_storage PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(spacemit_mapping_map_storage PRIVATE -Wall -Wextra -Wpedantic)
endif()
install(TARGETS spacemit_mapping_map_storage EXPORT spacemit_mapping_modulesTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
if(SPACEMIT_MAPPING_BUILD_TESTS)
    foreach(test_name IN ITEMS voxel_storage layer_registry change_tracker)
        add_executable(test_${test_name} test/test_${test_name}.cpp)
        target_link_libraries(test_${test_name} PRIVATE spacemit_mapping::map_storage)
        if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
            target_compile_options(test_${test_name} PRIVATE -Wall -Wextra -Wpedantic)
        endif()
        add_test(NAME map_storage.${test_name} COMMAND test_${test_name})
    endforeach()
endif()
