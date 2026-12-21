target_compile_definitions(spacemit_mapping_fusion PRIVATE SPACEMIT_MAPPING_PRODUCT_API_BUILD=1)

# The public library keeps its native mapping modules private.
add_library(spacemit_mapping SHARED spacemit_mapping.cpp mapping_backend.cpp)
add_library(spacemit_mapping::spacemit_mapping ALIAS spacemit_mapping)
target_compile_features(spacemit_mapping PUBLIC cxx_std_17)
target_include_directories(spacemit_mapping PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>")
target_link_libraries(spacemit_mapping PRIVATE spacemit_mapping::fusion
    spacemit_mapping::distance_field spacemit_mapping::surface spacemit_mapping::rendering)
target_compile_definitions(spacemit_mapping PRIVATE
    SPACEMIT_MAPPING_EXPORT=1 SPACEMIT_MAPPING_PRODUCT_RENDERING=1)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    set(mapping_version_script "${CMAKE_CURRENT_SOURCE_DIR}/cmake/spacemit_mapping.map")
    target_compile_options(spacemit_mapping PRIVATE -Wall -Wextra -Wpedantic -fno-rtti
        -ffunction-sections -fdata-sections)
    target_link_options(spacemit_mapping PRIVATE
        "LINKER:--version-script=${mapping_version_script}"
        "LINKER:--exclude-libs,ALL" "LINKER:--gc-sections")
    set_property(TARGET spacemit_mapping APPEND PROPERTY LINK_DEPENDS "${mapping_version_script}")
endif()

set(mapping_config_directory "${CMAKE_INSTALL_LIBDIR}/cmake/spacemit_mapping")
configure_package_config_file(cmake/spacemit_mapping_config.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/spacemit_mappingConfig.cmake"
    INSTALL_DESTINATION "${mapping_config_directory}"
    PATH_VARS CMAKE_INSTALL_INCLUDEDIR)
write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/spacemit_mappingConfigVersion.cmake"
    VERSION "${PROJECT_VERSION}" COMPATIBILITY SameMajorVersion)
install(TARGETS spacemit_mapping EXPORT spacemit_mappingTargets
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}")
install(FILES include/spacemit_mapping.h DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
install(EXPORT spacemit_mappingTargets NAMESPACE spacemit_mapping::
    DESTINATION "${mapping_config_directory}")
install(FILES
    "${CMAKE_CURRENT_BINARY_DIR}/spacemit_mappingConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/spacemit_mappingConfigVersion.cmake"
    DESTINATION "${mapping_config_directory}")
install(FILES ../LICENSE ../modules/surface/LICENSE.cube_cases
    DESTINATION "${CMAKE_INSTALL_DATADIR}/licenses/spacemit_mapping")
