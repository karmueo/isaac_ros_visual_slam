# 构建仓库固定版本的 cuVSLAM，供 ROS 节点和离线程序链接。
# SPDX-License-Identifier: Apache-2.0

include(ExternalProject)

get_filename_component(CUVSLAM_SOURCE_DIR "${CMAKE_CURRENT_LIST_DIR}/../cuvslam" REALPATH)
if(NOT EXISTS "${CUVSLAM_SOURCE_DIR}/CMakeLists.txt")
  message(FATAL_ERROR
    "cuVSLAM source checkout missing at ${CUVSLAM_SOURCE_DIR}. "
    "Run `git submodule update --init --recursive cuvslam` from the repository root.")
endif()

get_filename_component(CUVSLAM_CUDA_ROOT "${CUDAToolkit_BIN_DIR}" DIRECTORY)
set(CUVSLAM_BUILD_TYPE Release)
if(CMAKE_BUILD_TYPE)
  set(CUVSLAM_BUILD_TYPE "${CMAKE_BUILD_TYPE}")
endif()

set(CUVSLAM_BINARY_DIR "${CMAKE_CURRENT_BINARY_DIR}/cuvslam")
set(CUVSLAM_LIBRARY "${CUVSLAM_BINARY_DIR}/bin/libcuvslam.so")
set(CUVSLAM_API_LAUNCHER "${CUVSLAM_BINARY_DIR}/bin/cuvslam_api_launcher")
set(CUVSLAM_BUILD_BYPRODUCTS "${CUVSLAM_LIBRARY}")
if(NOT DEFINED CUVSLAM_BUILD_TARGET)
  set(CUVSLAM_BUILD_TARGET cuvslam_api_launcher)
  list(APPEND CUVSLAM_BUILD_BYPRODUCTS "${CUVSLAM_API_LAUNCHER}")
endif()

externalproject_add(cuvslam_external
  SOURCE_DIR "${CUVSLAM_SOURCE_DIR}"
  BINARY_DIR "${CUVSLAM_BINARY_DIR}"
  CMAKE_ARGS
    -DCMAKE_BUILD_TYPE=${CUVSLAM_BUILD_TYPE}
    -DCMAKE_INSTALL_PREFIX=${CUVSLAM_BINARY_DIR}/install
    -DCUDAToolkit_ROOT=${CUVSLAM_CUDA_ROOT}
    -DCUVSLAM_BUILD_SHARED_LIB=ON
    -DUSE_CUDA=ON
    -DUSE_NVTX=${USE_NVTX}
    -DUSE_RERUN=OFF
    -DUSE_CERES=OFF
    -DUSE_CUNLS=OFF
  BUILD_COMMAND ${CMAKE_COMMAND} -E env
    GIT_CONFIG_COUNT=1
    GIT_CONFIG_KEY_0=safe.directory
    GIT_CONFIG_VALUE_0=${CUVSLAM_SOURCE_DIR}
    ${CMAKE_COMMAND} --build <BINARY_DIR> --target ${CUVSLAM_BUILD_TARGET}
  INSTALL_COMMAND ""
  BUILD_BYPRODUCTS ${CUVSLAM_BUILD_BYPRODUCTS}
)

add_library(cuvslam SHARED IMPORTED GLOBAL)
set_target_properties(cuvslam PROPERTIES
  IMPORTED_LOCATION "${CUVSLAM_LIBRARY}"
  INTERFACE_INCLUDE_DIRECTORIES "${CUVSLAM_SOURCE_DIR}/libs"
)
add_dependencies(cuvslam cuvslam_external)
