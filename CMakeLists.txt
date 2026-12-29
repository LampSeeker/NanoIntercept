cmake_minimum_required(VERSION 3.20)
project(AeroKit VERSION 0.2.0 LANGUAGES CXX)

if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
    set(aerokit_top_level ON)
endif()
option(AEROKIT_BUILD_TESTS "Build AeroKit verification executables" ${aerokit_top_level})
option(AEROKIT_BUILD_PYTHON "Build AeroKit Python bindings" OFF)
option(AEROKIT_INSTALL_SDK "Install AeroKit C++ headers, archives, and CMake package config" ON)

if(AEROKIT_BUILD_PYTHON)
    set(CMAKE_POSITION_INDEPENDENT_CODE ON)
endif()
if(WIN32 AND NOT Eigen3_DIR AND EXISTS "$ENV{USERPROFILE}/vcpkg/installed/x64-windows")
    list(APPEND CMAKE_PREFIX_PATH "$ENV{USERPROFILE}/vcpkg/installed/x64-windows")
endif()

add_subdirectory(src/cpp/core)

if(AEROKIT_BUILD_PYTHON)
    if(NOT Python_EXECUTABLE AND NOT Python_ROOT_DIR AND EXISTS "${PROJECT_SOURCE_DIR}/.venv")
        set(Python_ROOT_DIR "${PROJECT_SOURCE_DIR}/.venv")
    endif()
    find_package(Python 3.9 COMPONENTS Interpreter Development.Module REQUIRED)
    if(NOT nanobind_DIR)
        execute_process(
            COMMAND "${Python_EXECUTABLE}" -m nanobind --cmake_dir
            OUTPUT_STRIP_TRAILING_WHITESPACE
            OUTPUT_VARIABLE nanobind_DIR
            RESULT_VARIABLE nanobind_rc
        )
        if(NOT nanobind_rc EQUAL 0)
            message(FATAL_ERROR "Failed to locate nanobind via ${Python_EXECUTABLE} -m nanobind --cmake_dir")
        endif()
    endif()
    find_package(nanobind CONFIG REQUIRED)

    nanobind_add_module(_aerokit NOMINSIZE src/python/bindings.cpp)
    target_link_libraries(_aerokit PRIVATE
        AeroKit::Core
        AeroKit::Tracking
        AeroKit::Estimation
        AeroKit::Guidance
        AeroKit::Comm
    )
    set(aerokit_py_out "${CMAKE_BINARY_DIR}/python/aerokit")
    set_target_properties(_aerokit PROPERTIES
        LIBRARY_OUTPUT_DIRECTORY "${aerokit_py_out}"
        RUNTIME_OUTPUT_DIRECTORY "${aerokit_py_out}"
    )
    foreach(cfg IN ITEMS DEBUG RELEASE RELWITHDEBINFO MINSIZEREL)
        set_target_properties(_aerokit PROPERTIES
            LIBRARY_OUTPUT_DIRECTORY_${cfg} "${aerokit_py_out}"
            RUNTIME_OUTPUT_DIRECTORY_${cfg} "${aerokit_py_out}"
        )
    endforeach()
    add_custom_command(TARGET _aerokit POST_BUILD
        COMMAND "${CMAKE_COMMAND}" -E make_directory "${aerokit_py_out}"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${PROJECT_SOURCE_DIR}/python/aerokit/__init__.py"
            "${aerokit_py_out}/__init__.py"
    )
    install(TARGETS _aerokit
        LIBRARY DESTINATION aerokit
        RUNTIME DESTINATION aerokit
    )
endif()

if(AEROKIT_BUILD_TESTS)
    enable_testing()
    add_executable(test_aerokit tests/test_aerokit.cpp)
    target_link_libraries(test_aerokit PRIVATE AeroKit::Core AeroKit::Tracking
        AeroKit::Estimation AeroKit::Guidance AeroKit::Comm)
    add_test(NAME test_aerokit COMMAND test_aerokit)

    foreach(test IN ITEMS test_guidance_core test_vision_tx_bridge test_vision_uart_parser)
        add_executable(${test} tests/${test}.cpp)
        target_include_directories(${test} PRIVATE src/cpp/core)
        if(test STREQUAL "test_guidance_core")
            target_link_libraries(${test} PRIVATE AeroKit::Tracking AeroKit::Estimation AeroKit::Guidance)
        else()
            target_link_libraries(${test} PRIVATE AeroKit::Comm)
        endif()
        add_test(NAME ${test} COMMAND ${test})
    endforeach()
    target_include_directories(test_vision_tx_bridge PRIVATE firmware/grove_vision_ai_v2)
endif()

if(AEROKIT_INSTALL_SDK AND NOT SKBUILD)
    include(GNUInstallDirs)
    include(CMakePackageConfigHelpers)

    install(TARGETS aerokit_core aerokit_Tracking aerokit_Estimation aerokit_Guidance aerokit_Comm
        EXPORT AeroKitTargets
        ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}"
        INCLUDES DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}"
    )
    install(DIRECTORY "${PROJECT_SOURCE_DIR}/include/aerokit"
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}"
    )
    install(EXPORT AeroKitTargets
        FILE AeroKitTargets.cmake
        NAMESPACE AeroKit::
        DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/AeroKit"
    )
    configure_package_config_file(
        "${PROJECT_SOURCE_DIR}/cmake/AeroKitConfig.cmake.in"
        "${CMAKE_CURRENT_BINARY_DIR}/AeroKitConfig.cmake"
        INSTALL_DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/AeroKit"
    )
    write_basic_package_version_file(
        "${CMAKE_CURRENT_BINARY_DIR}/AeroKitConfigVersion.cmake"
        VERSION "${PROJECT_VERSION}"
        COMPATIBILITY SameMajorVersion
    )
    install(FILES
        "${CMAKE_CURRENT_BINARY_DIR}/AeroKitConfig.cmake"
        "${CMAKE_CURRENT_BINARY_DIR}/AeroKitConfigVersion.cmake"
        DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/AeroKit"
    )
endif()
