add_library(spacemit_mapping_distance_field src/field.cpp src/update.cpp src/sweep_scalar.cpp)
add_library(spacemit_mapping::distance_field ALIAS spacemit_mapping_distance_field)
set_target_properties(spacemit_mapping_distance_field PROPERTIES
    EXPORT_NAME distance_field POSITION_INDEPENDENT_CODE ON)
target_link_libraries(spacemit_mapping_distance_field
    PUBLIC spacemit_mapping::geometry spacemit_mapping::map_storage)
target_compile_definitions(spacemit_mapping_distance_field PRIVATE
    SPACEMIT_MAPPING_DISTANCE_RVV=${SPACEMIT_MAPPING_COMPILED_RVV})
if(SPACEMIT_MAPPING_COMPILED_RVV)
    target_sources(spacemit_mapping_distance_field PRIVATE src/rvv.cpp)
endif()
target_include_directories(spacemit_mapping_distance_field PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(spacemit_mapping_distance_field PRIVATE -Wall -Wextra -Wpedantic)
endif()
install(TARGETS spacemit_mapping_distance_field EXPORT spacemit_mapping_modulesTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
if(SPACEMIT_MAPPING_BUILD_TESTS)
    add_executable(test_distance_field test/test_distance_field.cpp)
    target_link_libraries(test_distance_field PRIVATE spacemit_mapping::distance_field)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_distance_field PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    add_test(NAME distance_field.volume COMMAND test_distance_field volume)
    add_test(NAME distance_field.slices COMMAND test_distance_field slices)
    add_executable(test_distance_backends test/test_distance_backends.cpp)
    target_link_libraries(test_distance_backends PRIVATE spacemit_mapping::distance_field)
    target_include_directories(test_distance_backends PRIVATE src)
    target_compile_definitions(test_distance_backends PRIVATE
        SPACEMIT_MAPPING_DISTANCE_RVV=${SPACEMIT_MAPPING_COMPILED_RVV})
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_distance_backends PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    add_test(NAME distance_field.backends COMMAND test_distance_backends)
    add_executable(test_distance_state test/test_distance_state.cpp)
    target_link_libraries(test_distance_state PRIVATE spacemit_mapping::distance_field)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_distance_state PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    add_test(NAME distance_field.state COMMAND test_distance_state)
endif()
