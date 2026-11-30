cmake_minimum_required(VERSION 3.16)
project(bepnp
  VERSION 0.1.0
  DESCRIPTION "Bias-eliminated PnP for stereo visual odometry (OpenGV wrapper)"
  LANGUAGES CXX)

# ---- Standard / options --------------------------------------------------
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(BEPNP_BUILD_TESTS "Build unit tests" ON)
option(BEPNP_BUILD_VIEWER "Build the live ImPlot performance viewer" ON)
option(BEPNP_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)
set(BEPNP_OPENGV_PROVIDER "submodule" CACHE STRING "OpenGV source: submodule | system")
set(BEPNP_OPENGV_DIR "${CMAKE_CURRENT_SOURCE_DIR}/extern/opengv"
    CACHE PATH "Path to the OpenGV submodule (provider=submodule)")

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(CompilerWarnings)

# ---- Dependencies --------------------------------------------------------
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

# OpenGV is a hard dependency (the uncertainty_gv sources need it).
if(BEPNP_OPENGV_PROVIDER STREQUAL "submodule")
  if(NOT EXISTS "${BEPNP_OPENGV_DIR}/CMakeLists.txt")
    message(FATAL_ERROR
      "OpenGV not found at ${BEPNP_OPENGV_DIR}.\n"
      "Run: git submodule update --init --recursive\n"
      "or pass -DBEPNP_OPENGV_DIR=<path to your opengv submodule>.")
  endif()
  set(BUILD_TESTS OFF CACHE BOOL "" FORCE)
  set(BUILD_PYTHON OFF CACHE BOOL "" FORCE)
  # OpenGV still declares cmake_minimum_required(VERSION 2.8...), which makes
  # recent CMake print a deprecation warning. It is harmless; hide it for this
  # subdirectory only (and let CMake >= 3.31 accept the old minimum).
  set(_bepnp_warn_deprecated "${CMAKE_WARN_DEPRECATED}")
  set(CMAKE_WARN_DEPRECATED OFF CACHE BOOL "" FORCE)
  set(CMAKE_POLICY_VERSION_MINIMUM 3.5)
  add_subdirectory(${BEPNP_OPENGV_DIR} ${CMAKE_BINARY_DIR}/extern/opengv EXCLUDE_FROM_ALL)
  if(_bepnp_warn_deprecated STREQUAL "")
    unset(CMAKE_WARN_DEPRECATED CACHE)
  else()
    set(CMAKE_WARN_DEPRECATED "${_bepnp_warn_deprecated}" CACHE BOOL "" FORCE)
  endif()
  unset(CMAKE_POLICY_VERSION_MINIMUM)
else()
  find_package(opengv CONFIG QUIET)
  if(NOT opengv_FOUND)
    find_package(OpenGV MODULE REQUIRED)
  endif()
endif()

# ---- Targets -------------------------------------------------------------
add_subdirectory(src)
if(BEPNP_BUILD_VIEWER)
  add_subdirectory(viewer)
endif()
add_subdirectory(apps)

if(BEPNP_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()