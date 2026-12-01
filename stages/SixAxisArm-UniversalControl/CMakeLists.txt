cmake_minimum_required(VERSION 3.16)
project(SixAxisArmControl LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_executable(sil_runner
    cpp/sil_runner.cpp
)

target_include_directories(sil_runner PRIVATE cpp)

if(MSVC)
    target_compile_options(sil_runner PRIVATE /W4)
else()
    target_compile_options(sil_runner PRIVATE -O3 -Wall -Wextra)
endif()
