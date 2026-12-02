include(FindPackageHandleStandardArgs)

# Define search paths based on user input and environment variables
set(BSTISP_SEARCH_DIR ${BSTISP_ROOT} $ENV{BSTISP_INSTALL_DIR} $ENV{BSTISPROOT})
set(BSTISP_DEFAULT_SEARCH_DIR ${CMAKE_PREFIX_PATH})

# Find the include dir
find_path(
  BSTISP_INCLUDE_DIRS bst_isp_sdk_api.h
  HINTS ${BSTISP_SEARCH_DIR}
  PATHS ${BSTISP_DEFAULT_SEARCH_DIR}
  PATH_SUFFIXES include include/bst bst REQUIRED)

# Find the library
find_library(
  BSTISP_LIBRARY libbstisp.so
  HINTS ${BSTISP_SEARCH_DIR}
  PATHS ${BSTISP_DEFAULT_SEARCH_DIR}
  PATH_SUFFIXES lib REQUIRED)

find_library(
  BSTCV_GWARP_SCALER_LIBRARY libbstcv_gwarp_scaler.so
  HINTS ${BSTISP_SEARCH_DIR}
  PATHS ${BSTISP_DEFAULT_SEARCH_DIR}
  PATH_SUFFIXES lib REQUIRED)

if(BSTISP_LIBRARY AND EXISTS "${BSTISP_LIBRARY}")
  set(BSTISP_FOUND TRUE)
else()
  set(BSTISP_FOUND FALSE)
endif()

# Mark internal variables as advanced
mark_as_advanced(BSTISP_LIBRARY)

set(BSTISP_LIBRARIES "${BSTISP_LIBRARY}")
list(APPEND BSTISP_LIBRARIES ${BSTCV_GWARP_SCALER_LIBRARY})

find_package_handle_standard_args(BSTISP REQUIRED_VARS BSTISP_INCLUDE_DIRS
                                                       BSTISP_LIBRARIES)

mark_as_advanced(BSTISP_INCLUDE_DIRS BSTISP_LIBRARIES)
