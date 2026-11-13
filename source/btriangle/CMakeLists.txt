cmake_minimum_required(VERSION 3.19)

if(APPLE)
    set(CMAKE_OSX_ARCHITECTURES "x86_64;arm64" CACHE STRING "Build universal binary" FORCE)
endif()

include(${C74_MAX_SDK_BASE_DIR}/script/max-pretarget.cmake)
add_library(btriangle MODULE btriangle.c btri.c xeno_follower.c)
target_include_directories(btriangle PRIVATE
    ${C74_INCLUDES}
)
include(${C74_MAX_SDK_BASE_DIR}/script/max-posttarget.cmake)
