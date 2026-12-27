cmake_minimum_required(VERSION 3.20)
project(guidance_core LANGUAGES CXX)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

add_library(guidance_core STATIC
    guidance_3d_core.cpp
    inekf_core.cpp
    ocsort_core.cpp
    vision_uart_parser.cpp
)

target_compile_features(guidance_core PUBLIC cxx_std_20)
target_include_directories(guidance_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(guidance_core PUBLIC Eigen3::Eigen)

option(GUIDANCE_REAL_DOUBLE "Use double precision in guidance_core" OFF)
if(GUIDANCE_REAL_DOUBLE)
    target_compile_definitions(guidance_core PUBLIC GUIDANCE_REAL_DOUBLE)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(guidance_core PUBLIC -fno-exceptions -fno-rtti -ffp-contract=off)
endif()
