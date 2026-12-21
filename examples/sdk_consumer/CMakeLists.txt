cmake_minimum_required(VERSION 3.22)
project(mapping_sdk_consumer LANGUAGES CXX)

if(NOT TARGET spacemit_mapping::spacemit_mapping)
    find_package(spacemit_mapping CONFIG REQUIRED COMPONENTS functional)
endif()

add_executable(mapping_sdk_consumer sdk_consumer.cpp)
target_link_libraries(mapping_sdk_consumer PRIVATE spacemit_mapping::spacemit_mapping)
