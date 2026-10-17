cmake_minimum_required(VERSION 3.16)
project(ChromaTrace VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Threads REQUIRED)

add_executable(chromatrace
    src/main.cpp
)

target_include_directories(chromatrace PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(chromatrace PRIVATE Threads::Threads)

if(MSVC)
    target_compile_options(chromatrace PRIVATE /W4 /O2)
else()
    target_compile_options(chromatrace PRIVATE -Wall -Wextra -Wpedantic)
    if(CMAKE_BUILD_TYPE STREQUAL "Release")
        target_compile_options(chromatrace PRIVATE -O3)
    endif()
endif()
