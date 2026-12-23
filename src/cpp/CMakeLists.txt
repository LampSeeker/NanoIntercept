cmake_minimum_required(VERSION 3.20)
project(guidance_collision_demo LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(OpenCV REQUIRED)

add_executable(collision_risk collision_risk.cpp)
add_executable(benchmark_collision_risk benchmark_collision_risk.cpp)

add_library(guidance_pipeline STATIC
    module1_yolo26.cpp
    module2_ocsort_gmc.cpp
    module3_inekf_kalmannet.cpp
    module4_guidance_3d.cpp
    pipeline.cpp
    simulator_6dof.cpp
)
# 6-DoF 폐루프 시뮬레이션 실행 파일 추가
add_executable(run_6dof_sim run_6dof_sim.cpp)
target_link_libraries(run_6dof_sim PRIVATE guidance_pipeline)

target_include_directories(guidance_pipeline PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(guidance_pipeline PUBLIC
    Eigen3::Eigen
    ${OpenCV_LIBS}
)

option(USE_ONNXRUNTIME "Enable YOLO26 ONNX Runtime inference wrapper" ON)
if(USE_ONNXRUNTIME)
    find_library(ONNXRUNTIME_LIB onnxruntime HINTS /usr/local/lib REQUIRED)
    target_compile_definitions(guidance_pipeline PUBLIC HAS_ONNXRUNTIME)
    target_include_directories(guidance_pipeline PUBLIC /usr/local/include)
    target_link_libraries(guidance_pipeline PUBLIC ${ONNXRUNTIME_LIB})

    add_executable(test_yolo26_onnx test_yolo26_onnx.cpp)
    target_link_libraries(test_yolo26_onnx PRIVATE guidance_pipeline)
endif()


add_executable(test_pipeline test_pipeline.cpp)
target_link_libraries(test_pipeline PRIVATE guidance_pipeline)
add_executable(benchmark_pipeline benchmark_pipeline.cpp)
target_link_libraries(benchmark_pipeline PRIVATE guidance_pipeline)
