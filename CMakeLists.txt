cmake_minimum_required(VERSION 3.16)
project(wfb_mavlink_ts VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_BUILD_TYPE STREQUAL "Release")
    add_link_options(-s)
endif()

add_executable(wfb_mavlink_ts
    src/main.cpp
    src/config.cpp
    src/clock_utils.cpp
    src/freq_table.cpp
    src/mavlink_codec.cpp
    src/udp_transport.cpp
    src/wfb_stats_client.cpp
    src/gs_runner.cpp
    src/drone_runner.cpp
)

target_include_directories(wfb_mavlink_ts PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/inc
)

target_compile_options(wfb_mavlink_ts PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)
