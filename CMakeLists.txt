cmake_minimum_required(VERSION 3.22.1)

# ===================================================================
#      PROJECT SETUP
# ===================================================================
project(flexiv_drdk VERSION 1.3)

# Configure build type
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "CMake build type" FORCE)
endif()
set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS "Release" "Debug" "RelWithDebInfo" "MinSizeRel")

# Select the prebuilt library for this platform. DRDK is shipped as a self-contained shared library.
message(STATUS "OS: ${CMAKE_SYSTEM_NAME}")
message(STATUS "Processor: ${CMAKE_SYSTEM_PROCESSOR}")
if(${CMAKE_SYSTEM_NAME} MATCHES "Linux")
  if(${CMAKE_SYSTEM_PROCESSOR} MATCHES "x86_64")
    set(DRDK_LIB "libflexiv_drdk.x86_64-linux-gnu.so")
  elseif(${CMAKE_SYSTEM_PROCESSOR} MATCHES "aarch64")
    set(DRDK_LIB "libflexiv_drdk.aarch64-linux-gnu.so")
  else()
    message(FATAL_ERROR "Linux with ${CMAKE_SYSTEM_PROCESSOR} processor is currently not supported.")
  endif()
else()
    message(FATAL_ERROR "${CMAKE_SYSTEM_NAME} is currently not supported.")
endif()

# Also verify the downloaded prebuilt library against the release's GPG-signed checksum list
# (SHA256SUMS + SHA256SUMS.asc), using the release signing key committed in this repository, the
# same key that signs Flexiv RDK releases. Requires gpg. Set to OFF only where gpg is not available:
# the library is then checked against the checked-in lib/*.sha256 alone. See RELEASING.md.
option(FLEXIV_DRDK_VERIFY_SIGNATURE "Verify the GPG signature of the downloaded release assets" ON)
# Public key and fingerprint of the Flexiv RDK release signing key.
set(FLEXIV_DRDK_RELEASE_KEY_FILE ${CMAKE_CURRENT_SOURCE_DIR}/cmake/flexiv_release_key.asc)
set(FLEXIV_DRDK_RELEASE_KEY_FINGERPRINT "22E4F4B0C4FD48BCB2C45023D263875A7A675616")

# All assets of this version are downloaded from its GitHub release
set(DRDK_RELEASE_URL https://github.com/flexivrobotics/flexiv_drdk/releases/download/v${PROJECT_VERSION})

# Download a file of the release into the build directory. If [expected_hash] is not empty, the
# download is verified against it.
function(drdk_download_file asset_name expected_hash)
  set(asset_url ${DRDK_RELEASE_URL}/${asset_name})
  set(hash_args "")
  if(expected_hash)
    set(hash_args EXPECTED_HASH SHA256=${expected_hash})
  endif()
  message(STATUS "Downloading ${asset_url} ...")
  file(DOWNLOAD ${asset_url} ${CMAKE_CURRENT_BINARY_DIR}/${asset_name}
       SHOW_PROGRESS
       TLS_VERIFY ON
       ${hash_args}
       STATUS status)
  list(GET status 0 code)
  if(NOT code EQUAL 0)
    message(FATAL_ERROR "Download failed: ${status}")
  endif()
  message(STATUS "Download finished: ${asset_name}")
endfunction()

# Download the prebuilt library, verifying its SHA256 against the checked-in lib/<name>.sha256. The
# expected hash is kept in DRDK_LIB_SHA256, so that the install step can check the file again right
# before installing it (see FlexivInstallLibrary).
file(READ ${CMAKE_CURRENT_SOURCE_DIR}/lib/${DRDK_LIB}.sha256 DRDK_LIB_SHA256)
string(STRIP "${DRDK_LIB_SHA256}" DRDK_LIB_SHA256)
string(TOLOWER "${DRDK_LIB_SHA256}" DRDK_LIB_SHA256)
string(LENGTH "${DRDK_LIB_SHA256}" hash_length)
if(NOT DRDK_LIB_SHA256 MATCHES "^[0-9a-f]+$" OR NOT hash_length EQUAL 64)
  message(FATAL_ERROR "lib/${DRDK_LIB}.sha256 does not contain a valid SHA256")
endif()
drdk_download_file(${DRDK_LIB} ${DRDK_LIB_SHA256})

# Check the signed checksum list of the same release. Its files are downloaded without an expected
# hash because the GPG signature is what authenticates them.
if(FLEXIV_DRDK_VERIFY_SIGNATURE)
  include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/FlexivVerifyReleaseSignature.cmake)
  flexiv_check_release_key(${FLEXIV_DRDK_RELEASE_KEY_FILE} "${FLEXIV_DRDK_RELEASE_KEY_FINGERPRINT}" _)
  drdk_download_file(SHA256SUMS "")
  drdk_download_file(SHA256SUMS.asc "")
  flexiv_verify_release_signature(
    SUMS_FILE ${CMAKE_CURRENT_BINARY_DIR}/SHA256SUMS
    SIGNATURE_FILE ${CMAKE_CURRENT_BINARY_DIR}/SHA256SUMS.asc
    KEY_FILE ${FLEXIV_DRDK_RELEASE_KEY_FILE}
    FINGERPRINT ${FLEXIV_DRDK_RELEASE_KEY_FINGERPRINT}
    WORK_DIR ${CMAKE_CURRENT_BINARY_DIR}/release_signature
    ARTIFACTS ${CMAKE_CURRENT_BINARY_DIR}/${DRDK_LIB})
endif()

# ===================================================================
#      PROJECT DEPENDENCIES
# ===================================================================
# flexiv_rdk
find_package(flexiv_rdk REQUIRED)
message(STATUS "Found flexiv_rdk v${flexiv_rdk_VERSION}: ${flexiv_rdk_DIR}")

# ===================================================================
#      CREATE LIBRARY
# ===================================================================
# Create the library target with a dummy source. The dummy output is replaced at install time by
# the downloaded prebuilt shared library (see FlexivInstallLibrary).
add_library(${PROJECT_NAME} SHARED ${CMAKE_CURRENT_SOURCE_DIR}/lib/dummy.cpp)

# Create an alias of the target with flexiv namespace
add_library(flexiv::${PROJECT_NAME} ALIAS ${PROJECT_NAME})

# Set include directories
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Link to dependencies
# flexiv_rdk is the only remaining public dependency, because rdk:: types appear in the public
# flexiv::drdk API headers. Everything else is embedded in the shared library.
target_link_libraries(${PROJECT_NAME} PUBLIC
  flexiv::flexiv_rdk
)

# Use moderate compiler warning option
if(CMAKE_HOST_UNIX)
  target_compile_options(${PROJECT_NAME} PUBLIC -Wall -Wextra)
else()
  target_compile_options(${PROJECT_NAME} PUBLIC /W1)
endif()

# Install the library
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/FlexivInstallLibrary.cmake)
FlexivInstallLibrary()
