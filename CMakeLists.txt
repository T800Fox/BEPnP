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

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)  # for clang-tidy / editors

option(BEPNP_WITH_OPENGV "Build the OpenGV adapter / SAC targets" ON)
option(BEPNP_BUILD_TESTS "Build unit tests" ON)
option(BEPNP_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(CompilerWarnings)

# ---- Dependencies --------------------------------------------------------
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

if(BEPNP_WITH_OPENGV)
  # Prefer a config package (modern installs); fall back to cmake/FindOpenGV.cmake.
  find_package(opengv CONFIG QUIET)
  if(NOT opengv_FOUND)
    find_package(OpenGV MODULE REQUIRED)
  endif()
endif()


# ---- Targets -------------------------------------------------------------
add_subdirectory(src)
add_subdirectory(apps)

if(BEPNP_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
