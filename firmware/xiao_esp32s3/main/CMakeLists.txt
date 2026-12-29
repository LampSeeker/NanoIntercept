idf_component_register(
    SRCS "main.cpp" "core/guidance_3d_core.cpp" "core/inekf_core.cpp" "core/ocsort_core.cpp" "core/vision_uart_parser.cpp"
    INCLUDE_DIRS "." "core" "include" "/usr/include/eigen3"
    PRIV_REQUIRES esp_system heap esp_driver_uart esp_driver_gpio esp_timer
)
target_compile_features(${COMPONENT_LIB} PRIVATE cxx_std_20)
target_compile_definitions(${COMPONENT_LIB} PRIVATE EIGEN_RUNTIME_NO_MALLOC)
target_compile_options(${COMPONENT_LIB} PRIVATE -UNDEBUG -ffp-contract=off -fno-exceptions -fno-rtti)
