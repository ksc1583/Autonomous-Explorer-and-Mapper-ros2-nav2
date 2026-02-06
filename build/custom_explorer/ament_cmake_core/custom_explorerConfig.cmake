# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_custom_explorer_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED custom_explorer_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(custom_explorer_FOUND FALSE)
  elseif(NOT custom_explorer_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(custom_explorer_FOUND FALSE)
  endif()
  return()
endif()
set(_custom_explorer_CONFIG_INCLUDED TRUE)

# output package information
if(NOT custom_explorer_FIND_QUIETLY)
  message(STATUS "Found custom_explorer: 0.0.0 (${custom_explorer_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'custom_explorer' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT ${custom_explorer_DEPRECATED_QUIET})
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(custom_explorer_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${custom_explorer_DIR}/${_extra}")
endforeach()
