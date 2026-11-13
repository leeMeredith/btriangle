cmake_minimum_required(VERSION 3.19)

# Must precede project(): architecture selection is read during
# compiler detection. APPLE is not yet defined here, so no guard.
set(CMAKE_OSX_ARCHITECTURES "x86_64;arm64" CACHE STRING "Build universal binary")

project(btriangle)

set(C74_MAX_SDK_BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/max-sdk-base")

if(NOT EXISTS "${C74_MAX_SDK_BASE_DIR}/script/max-pretarget.cmake")
    message(FATAL_ERROR "max-sdk-base not found. Run: git submodule update --init --recursive")
endif()

set(C74_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/externals")

add_subdirectory(source/btriangle)
