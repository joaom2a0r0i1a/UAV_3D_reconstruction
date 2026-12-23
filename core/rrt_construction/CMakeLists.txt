cmake_minimum_required(VERSION 3.15.0)
project(rrt_construction)

# Enable parallel build
set(CMAKE_BUILD_PARALLEL_LEVEL 8)

# C++
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_compile_options("-O3")

find_package(catkin REQUIRED)

# Find Eigen3 package
find_package(Eigen3 REQUIRED)
set(Eigen_INCLUDE_DIRS ${EIGEN3_INCLUDE_DIRS})
set(Eigen_LIBRARIES ${EIGEN3_LIBRARIES})

# Define libraries
set(LIBRARIES
  tree_construction
  )

# Define Catkin package
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${LIBRARIES}
  DEPENDS Eigen
  )

 ## --------------------------------------------------------------
 ## |                            Build                           |
 ## --------------------------------------------------------------

# Set include directories
include_directories(
  include
  ${EIGEN3_INCLUDE_DIR}
  ${catkin_INCLUDE_DIRS}
  )

# RRT / KD-tree library
add_library(tree_construction
  src/kd_tree.cpp
  src/kino_mirror.cpp
  src/kino_model.cpp
  src/kino_rrt_star_kd.cpp
  src/rrt_star_kd.cpp
  )
add_dependencies(tree_construction ${catkin_EXPORTED_TARGETS} ${${PROJECT_NAME}_EXPORTED_TARGETS})
target_link_libraries(tree_construction ${catkin_LIBRARIES})

add_executable(kino_checks test/kino_checks.cpp)
target_link_libraries(kino_checks tree_construction pthread)

 ## --------------------------------------------------------------
 ## |                           Install                          |
 ## --------------------------------------------------------------

install(TARGETS ${LIBRARIES}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
  )

install(DIRECTORY include/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  )
