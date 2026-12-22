cmake_minimum_required(VERSION 3.20)
project(auv_core LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(AUV_BUILD_TESTS "Build the C++ unit and parity tests" ON)

include(FetchContent)

# --- Eigen (header only): use an installed copy if there is one, otherwise download it -----------
find_package(Eigen3 3.3 QUIET NO_MODULE)
if(NOT Eigen3_FOUND)
  message(STATUS "Eigen3 not installed: downloading 3.4.0")
  FetchContent_Declare(eigen
    URL https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
  FetchContent_GetProperties(eigen)
  if(NOT eigen_POPULATED)
    FetchContent_Populate(eigen)
  endif()
  add_library(Eigen3::Eigen INTERFACE IMPORTED)
  target_include_directories(Eigen3::Eigen INTERFACE ${eigen_SOURCE_DIR})
endif()

# --- the control core ------------------------------------------------------------------------
add_library(auv_core STATIC
  cpp/src/allocator.cpp
  cpp/src/controller.cpp
  cpp/src/frames.cpp
  cpp/src/guidance.cpp
  cpp/src/heading_filter.cpp
  cpp/src/log.cpp)
set_target_properties(auv_core PROPERTIES POSITION_INDEPENDENT_CODE ON)  # linked into the Python module
target_include_directories(auv_core PUBLIC cpp/include)
target_link_libraries(auv_core PUBLIC Eigen3::Eigen)
if(MSVC)
  target_compile_options(auv_core PRIVATE /W4)
else()
  target_compile_options(auv_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

# --- tests -----------------------------------------------------------------------------------
if(AUV_BUILD_TESTS)
  enable_testing()
  find_package(GTest QUIET)
  if(NOT GTest_FOUND)
    FetchContent_Declare(googletest
      URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.zip
      DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)   # Windows/MSVC: match the runtime library
    FetchContent_MakeAvailable(googletest)
  endif()
  include(GoogleTest)

  # Unit tests: no Python needed.
  add_executable(auv_unit_tests cpp/tests/test_allocator.cpp cpp/tests/test_controller.cpp
    cpp/tests/test_frames.cpp cpp/tests/test_guidance.cpp
    cpp/tests/test_heading_filter.cpp
    cpp/tests/test_log.cpp)
  target_link_libraries(auv_unit_tests PRIVATE auv_core GTest::gtest_main)
  gtest_discover_tests(auv_unit_tests)

  # Parity tests: replay logs written by the Python simulator through the C++ code.
  # A fixture first asks Python to write the logs (tools/make_parity_traces.py).
  find_package(Python3 COMPONENTS Interpreter REQUIRED)
  add_test(NAME make_parity_traces
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/make_parity_traces.py ${CMAKE_BINARY_DIR}/traces)
  set_tests_properties(make_parity_traces PROPERTIES FIXTURES_SETUP parity_traces
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
  add_executable(auv_parity_tests cpp/tests/parity_allocator.cpp cpp/tests/parity_controller.cpp
    cpp/tests/parity_guidance.cpp)
  target_link_libraries(auv_parity_tests PRIVATE auv_core GTest::gtest_main)
  gtest_discover_tests(auv_parity_tests
    PROPERTIES FIXTURES_REQUIRED parity_traces ENVIRONMENT "AUV_TRACE_DIR=${CMAKE_BINARY_DIR}/traces")
endif()

# --- Python module (optional): auv/_auv_cpp ----------------------------------------------------
# cmake -S . -B build -DAUV_BUILD_PYTHON=ON -Dpybind11_DIR=$(python -m pybind11 --cmakedir)
option(AUV_BUILD_PYTHON "Build the pybind11 module auv/_auv_cpp" OFF)
if(AUV_BUILD_PYTHON)
  find_package(Python3 COMPONENTS Interpreter Development.Module REQUIRED)
  find_package(pybind11 CONFIG QUIET)
  if(NOT pybind11_FOUND)
    FetchContent_Declare(pybind11
      URL https://github.com/pybind/pybind11/archive/refs/tags/v2.13.6.tar.gz
      DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
    FetchContent_MakeAvailable(pybind11)
  endif()
  pybind11_add_module(_auv_cpp cpp/python/bindings.cpp)
  target_link_libraries(_auv_cpp PRIVATE auv_core)
  # Put the module next to the Python package so `from auv import _auv_cpp` works in place.
  set_target_properties(_auv_cpp PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/auv
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/auv)
  foreach(cfg IN LISTS CMAKE_CONFIGURATION_TYPES)
    string(TOUPPER ${cfg} CFG)
    set_target_properties(_auv_cpp PROPERTIES
      LIBRARY_OUTPUT_DIRECTORY_${CFG} ${CMAKE_SOURCE_DIR}/auv
      RUNTIME_OUTPUT_DIRECTORY_${CFG} ${CMAKE_SOURCE_DIR}/auv)
  endforeach()
endif()
