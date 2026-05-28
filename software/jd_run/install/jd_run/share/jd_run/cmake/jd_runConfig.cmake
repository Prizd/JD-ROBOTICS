# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_jd_run_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED jd_run_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(jd_run_FOUND FALSE)
  elseif(NOT jd_run_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(jd_run_FOUND FALSE)
  endif()
  return()
endif()
set(_jd_run_CONFIG_INCLUDED TRUE)

# output package information
if(NOT jd_run_FIND_QUIETLY)
  message(STATUS "Found jd_run: 1.0.0 (${jd_run_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'jd_run' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT ${jd_run_DEPRECATED_QUIET})
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(jd_run_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${jd_run_DIR}/${_extra}")
endforeach()
