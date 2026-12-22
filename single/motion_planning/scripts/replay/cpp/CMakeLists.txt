cmake_minimum_required(VERSION 3.15.0)
project(planner_replay CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release)
add_compile_options("-O3")

find_package(catkin REQUIRED COMPONENTS
  roscpp
  mrs_msgs
  mrs_lib
  std_srvs
  visualization_msgs
  voxblox_ros
  minkindr_conversions
  rrt_construction
  gain_evaluation
  cache_nodes
  )
find_package(Eigen3 REQUIRED)

set(PACKAGE ${CMAKE_CURRENT_SOURCE_DIR}/../../..)
set(PATCHED_PACKAGE ${PATCHED}/single/motion_planning)
set(PATCHED_TREE ${PATCHED}/core/rrt_construction)

include_directories(
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${PATCHED_PACKAGE}/include
  ${PATCHED_TREE}/include
  ${PACKAGE}/include
  ${EIGEN3_INCLUDE_DIR}
  ${catkin_INCLUDE_DIRS}
  )

add_library(replay_common SHARED
  planner_replay.cpp
  ${PATCHED_PACKAGE}/src/kino_reference.cpp
  ${PATCHED_TREE}/src/kino_rrt_star_kd.cpp
  ${PACKAGE}/src/planner_helpers.cpp
  )
add_library(KAEP_seams SHARED ${PATCHED_PACKAGE}/src/KAEP/KAEP.cpp)
add_library(KRH_NBVP_seams SHARED ${PATCHED_PACKAGE}/src/KRH_NBVP/KRH_NBVP.cpp)

add_executable(KAEP_replay kaep_replay.cpp)
add_executable(KRH_NBVP_replay krh_nbvp_replay.cpp)
target_link_libraries(replay_common ${catkin_LIBRARIES})
target_link_libraries(KAEP_replay KAEP_seams replay_common ${catkin_LIBRARIES})
target_link_libraries(KRH_NBVP_replay KRH_NBVP_seams replay_common ${catkin_LIBRARIES})
