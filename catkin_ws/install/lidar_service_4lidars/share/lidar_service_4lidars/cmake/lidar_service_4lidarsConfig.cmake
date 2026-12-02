# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_lidar_service_4lidars_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED lidar_service_4lidars_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(lidar_service_4lidars_FOUND FALSE)
  elseif(NOT lidar_service_4lidars_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(lidar_service_4lidars_FOUND FALSE)
  endif()
  return()
endif()
set(_lidar_service_4lidars_CONFIG_INCLUDED TRUE)

# output package information
if(NOT lidar_service_4lidars_FIND_QUIETLY)
  message(STATUS "Found lidar_service_4lidars: 0.1.12 (${lidar_service_4lidars_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'lidar_service_4lidars' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT ${lidar_service_4lidars_DEPRECATED_QUIET})
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(lidar_service_4lidars_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${lidar_service_4lidars_DIR}/${_extra}")
endforeach()
