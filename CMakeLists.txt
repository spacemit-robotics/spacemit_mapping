cmake_minimum_required(VERSION 3.22)
project(spacemit_mapping VERSION 0.1.0 LANGUAGES CXX)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_BINARY_DIR)
    message(FATAL_ERROR "Use an out-of-source build directory.")
endif()

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(SPACEMIT_MAPPING_ENABLE_RVV "Enable compiler-supported RVV backends" ON)
option(BUILD_TESTING "Build the public SDK example and register it with CTest" OFF)

# A RISC-V compiler commonly defaults to rv64gc even on a vector-capable K3.
# Respect an explicit target ISA and let the module probe verify the intrinsics.
if(SPACEMIT_MAPPING_ENABLE_RVV AND CMAKE_SYSTEM_PROCESSOR MATCHES "^riscv64"
        AND NOT CMAKE_CXX_FLAGS MATCHES "(^|[ \t])-m(cpu|arch)(=|[ \t])")
    include(CheckCXXCompilerFlag)
    check_cxx_compiler_flag("-march=rv64gcv" SPACEMIT_MAPPING_SUPPORTS_RV64GCV)
    if(SPACEMIT_MAPPING_SUPPORTS_RV64GCV)
        string(APPEND CMAKE_CXX_FLAGS " -march=rv64gcv")
    endif()
endif()

# Only the shared SDK has a public ABI. Keep module settings local so that
# an enclosing application can choose its own library and testing defaults.
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_CXX_VISIBILITY_PRESET hidden)
set(CMAKE_VISIBILITY_INLINES_HIDDEN ON)
set(BUILD_SHARED_LIBS OFF)
set(SPACEMIT_MAPPING_BUILD_TESTS OFF)
set(SPACEMIT_MAPPING_BUILD_EXAMPLES OFF)
set(SPACEMIT_MAPPING_BUILD_RENDERING ON)
set(SPACEMIT_MAPPING_BUILD_MAP_IO OFF)
add_subdirectory(modules EXCLUDE_FROM_ALL)
add_subdirectory(src)

if(BUILD_TESTING)
    enable_testing()
    add_subdirectory(examples/sdk_consumer)
    add_test(NAME spacemit_mapping.integrate COMMAND mapping_sdk_consumer)
    add_executable(test_pending_changes src/test/pending_changes_test.cpp)
    target_link_libraries(test_pending_changes PRIVATE spacemit_mapping::spacemit_mapping)
    add_test(NAME spacemit_mapping.pending_changes COMMAND test_pending_changes)
endif()
