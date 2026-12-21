add_library(spacemit_mapping_core src/types.cpp)
add_library(spacemit_mapping::core ALIAS spacemit_mapping_core)
set_target_properties(spacemit_mapping_core PROPERTIES
    EXPORT_NAME core
    POSITION_INDEPENDENT_CODE ON)
target_compile_features(spacemit_mapping_core PUBLIC cxx_std_17)
target_compile_definitions(spacemit_mapping_core PRIVATE
    SPACEMIT_MAPPING_COMPILED_RVV=${SPACEMIT_MAPPING_COMPILED_RVV})
target_include_directories(spacemit_mapping_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(spacemit_mapping_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

install(TARGETS spacemit_mapping_core EXPORT spacemit_mapping_modulesTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

if(SPACEMIT_MAPPING_BUILD_TESTS)
    foreach(test_name IN ITEMS core_types image_view)
        add_executable(test_${test_name} test/test_${test_name}.cpp)
        target_link_libraries(test_${test_name} PRIVATE spacemit_mapping::core)
        if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
            target_compile_options(test_${test_name} PRIVATE -Wall -Wextra -Wpedantic)
        endif()
        add_test(NAME core.${test_name} COMMAND test_${test_name})
    endforeach()
endif()
