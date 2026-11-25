# Locate an OpenGV source install (headers + static lib) and expose an
# imported target `opengv`. Honors CMAKE_PREFIX_PATH / OpenGV_ROOT.
find_path(OPENGV_INCLUDE_DIR
  NAMES opengv/types.hpp
  PATH_SUFFIXES include)

find_library(OPENGV_LIBRARY
  NAMES opengv
  PATH_SUFFIXES lib)

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(OpenGV
  REQUIRED_VARS OPENGV_LIBRARY OPENGV_INCLUDE_DIR)

if(OpenGV_FOUND AND NOT TARGET opengv)
  add_library(opengv UNKNOWN IMPORTED)
  set_target_properties(opengv PROPERTIES
    IMPORTED_LOCATION "${OPENGV_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${OPENGV_INCLUDE_DIR}")
  # OpenGV's public headers include Eigen.
  if(TARGET Eigen3::Eigen)
    set_target_properties(opengv PROPERTIES
      INTERFACE_LINK_LIBRARIES Eigen3::Eigen)
  endif()
endif()