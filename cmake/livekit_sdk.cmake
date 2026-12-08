# Copyright 2025 Polymath Robotics, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

include(FetchContent)

if(POLICY CMP0135)
  cmake_policy(SET CMP0135 NEW)
endif()

set(LIVEKIT_SDK_VERSION "1.13.2")
set(
  LIVEKIT_SDK_BASE_URL
  "https://github.com/livekit/client-sdk-cpp/releases/download/v${LIVEKIT_SDK_VERSION}"
)

set(
  LIVEKIT_SDK_URL_OVERRIDE
  ""
  CACHE STRING
  "Optional full URL override for the LiveKit C++ SDK artifact."
)
set(
  LIVEKIT_SDK_SHA256_OVERRIDE
  ""
  CACHE STRING
  "Optional SHA256 override for a custom LiveKit C++ SDK artifact URL."
)

set(
  LIVEKIT_SDK_DISTRO
  ""
  CACHE STRING
  "Artifact distro to fetch for the LiveKit C++ SDK. Empty selects jammy for humble and noble otherwise."
)
set(
  LIVEKIT_SDK_ARCH
  ""
  CACHE STRING
  "Artifact architecture to fetch for the LiveKit C++ SDK. Empty selects from CMAKE_SYSTEM_PROCESSOR."
)

macro(livekit_ros2_bridge_configure_sdk)
  if(LIVEKIT_SDK_DISTRO)
    set(_sdk_distro "${LIVEKIT_SDK_DISTRO}")
  elseif("$ENV{ROS_DISTRO}" STREQUAL "humble")
    set(_sdk_distro "jammy")
  else()
    set(_sdk_distro "noble")
  endif()

  if(_sdk_distro STREQUAL "jammy")
    set(_sdk_ubuntu_version "22.04")

    set(_sdk_x64_sha256 "373aebcbcaa24e8a36baeed9403b3293eed9755eaeb29de5be31dd20cd36eef5")
    set(_sdk_arm64_sha256 "3b787d42a6946edfd895d7cebb1bad1a4878ec5ce040f660cb8041042714e306")
  elseif(_sdk_distro STREQUAL "noble")
    set(_sdk_ubuntu_version "24.04")

    set(_sdk_x64_sha256 "d98be95c69a344dc1730069fd6dd7663486f9f12fd9ceced4df7e46b5fa6211f")
    set(_sdk_arm64_sha256 "432b99fccc09fd4a91c7678f1991320256c1ca5f2c7a012360ec22ff18c71896")
  else()
    message(FATAL_ERROR "LIVEKIT_SDK_DISTRO must be 'jammy' or 'noble', got '${_sdk_distro}'.")
  endif()

  if(LIVEKIT_SDK_ARCH)
    set(_sdk_arch "${LIVEKIT_SDK_ARCH}")
  else()
    string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" _sdk_processor)
    if(_sdk_processor STREQUAL "x86_64" OR _sdk_processor STREQUAL "amd64")
      set(_sdk_arch "x64")
    elseif(_sdk_processor STREQUAL "aarch64" OR _sdk_processor STREQUAL "arm64")
      set(_sdk_arch "arm64")
    else()
      message(FATAL_ERROR "Unsupported LiveKit SDK architecture '${CMAKE_SYSTEM_PROCESSOR}'. Set LIVEKIT_SDK_ARCH.")
    endif()
  endif()

  if(_sdk_arch STREQUAL "x64")
    set(_sdk_sha256 "${_sdk_x64_sha256}")
  elseif(_sdk_arch STREQUAL "arm64")
    set(_sdk_sha256 "${_sdk_arm64_sha256}")
  else()
    message(FATAL_ERROR "LIVEKIT_SDK_ARCH must be 'x64' or 'arm64', got '${_sdk_arch}'.")
  endif()

  if(LIVEKIT_SDK_URL_OVERRIDE)
    set(_sdk_url "${LIVEKIT_SDK_URL_OVERRIDE}")
  else()
    set(_sdk_url "${LIVEKIT_SDK_BASE_URL}/livekit-sdk-ubuntu-${_sdk_ubuntu_version}-${_sdk_arch}-${LIVEKIT_SDK_VERSION}.tar.gz")
  endif()

  if(LIVEKIT_SDK_SHA256_OVERRIDE)
    set(_sdk_sha256 "${LIVEKIT_SDK_SHA256_OVERRIDE}")
  endif()

  message(STATUS "Using LiveKit C++ SDK ${LIVEKIT_SDK_VERSION} for ${_sdk_distro}/${_sdk_arch}: ${_sdk_url}")

  fetchcontent_declare(livekit_sdk
    URL "${_sdk_url}"
    URL_HASH SHA256=${_sdk_sha256}
  )
  # debhelper configures with FETCHCONTENT_FULLY_DISCONNECTED=ON, which would skip the download in Debian package builds.
  set(FETCHCONTENT_FULLY_DISCONNECTED OFF)
  fetchcontent_populate(livekit_sdk)
  unset(FETCHCONTENT_FULLY_DISCONNECTED)
  list(APPEND CMAKE_PREFIX_PATH "${livekit_sdk_SOURCE_DIR}")
  find_package(LiveKit REQUIRED)

  file(GLOB _sdk_libs "${livekit_sdk_SOURCE_DIR}/lib/*.so*")
  install(FILES ${_sdk_libs} DESTINATION lib)
endmacro()
