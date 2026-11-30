# ------------------------------------------------------------------------------
#        A Modular Optimization framework for Localization and mApping
#                               (MOLA)
#
# Copyright (C) 2018-2026, Jose Luis Blanco-Claraco
# All rights reserved.
# Released under GNU GPL v3. See LICENSE file
# ------------------------------------------------------------------------------

cmake_minimum_required(VERSION 3.22...3.31)  # Ubuntu 22.04+

if("$ENV{ROS_VERSION}" STREQUAL "2")
  set(DETECTED_ROS2 TRUE)
endif()

project(mola_map_partition LANGUAGES CXX)

# MOLA CMake scripts: "mola_xxx()"
find_package(mola_common REQUIRED)

find_package(mrpt_maps REQUIRED)
find_package(mrpt_viz REQUIRED)
find_package(mola_kernel REQUIRED)
find_package(mola_yaml REQUIRED)
find_package(mp2p_icp_filters REQUIRED)

# Optional: the replay tool can also replay a recorded mapper input
find_package(mola_mapper QUIET)

# -----------------------
# define lib:
set(LIB_SOURCES
  module/src/MapPartition.cpp
  module/src/PlacePartition.cpp
  module/src/PlaceVisualization.cpp
  module/src/register.cpp
)
set(LIB_PUBLIC_HEADERS
  module/include/mola_map_partition/MapPartition.h
  module/include/mola_map_partition/PlacePartition.h
  module/include/mola_map_partition/PlaceVisualization.h
)

mola_add_library(
  TARGET ${PROJECT_NAME}
  SOURCES ${LIB_SOURCES} ${LIB_PUBLIC_HEADERS}
  PUBLIC_LINK_LIBRARIES
    mrpt::mrpt_maps
    mrpt::mrpt_viz
    mola::mola_kernel
    mola::mola_yaml
    mola::mp2p_icp_filters
  CMAKE_DEPENDENCIES
    mola_kernel
    mola_yaml
    mrpt_maps
    mrpt_viz
    mp2p_icp_filters
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/module/include>
  $<INSTALL_INTERFACE:include>
  PRIVATE module/src
)
install(
  DIRECTORY module/include/
  DESTINATION ${CMAKE_INSTALL_PREFIX}/include
)

# Offline tool: the live partition over a recorded map, reproducibly
mola_add_executable(
  TARGET  mola-map-partition-replay
  SOURCES apps/mola-map-partition-replay.cpp
  LINK_LIBRARIES
    ${PROJECT_NAME}
)
if(mola_mapper_FOUND)
  target_link_libraries(mola-map-partition-replay mola::mola_mapper)
  target_compile_definitions(mola-map-partition-replay PRIVATE MOLA_MAP_PARTITION_HAS_MAPPER)
  message(STATUS "mola-map-partition-replay: with mola_mapper input replays")
endif()

install(
  DIRECTORY
    params
    mola-cli-launchs
  DESTINATION
    share/${PROJECT_NAME}
)
install(PROGRAMS tools/partition_metrics.py DESTINATION share/${PROJECT_NAME}/tools)
install(PROGRAMS scripts/mola-map-partition-dataset DESTINATION bin)

# -----------------------------------------------------------------------------
#  ROS2
# -----------------------------------------------------------------------------
if(DETECTED_ROS2)
  find_package(ament_cmake REQUIRED)
  if(BUILD_TESTING)
    add_subdirectory(test)
  endif()
  ament_package()
endif()
