idf_component_register(SRCS "main.cpp" INCLUDE_DIRS "." PRIV_REQUIRES esp_system heap esp_driver_uart)
target_compile_features(${COMPONENT_LIB} PRIVATE cxx_std_20)
target_compile_options(${COMPONENT_LIB} PRIVATE -ffp-contract=off)
