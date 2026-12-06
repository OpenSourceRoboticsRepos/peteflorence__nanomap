# Replication build (not upstream): ROS-free build of the NanoMap core + benchmark harness.
cmake_minimum_required(VERSION 3.10)
project(nanomap_replication CXX)
set(CMAKE_CXX_STANDARD 14)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(NANOMAP_SRC_DIR "${CMAKE_CURRENT_SOURCE_DIR}/.." CACHE PATH "NanoMap sources")
set(NANOFLANN_DIR "" CACHE PATH "dir containing nanoflann_two.hpp")

find_package(Eigen3 REQUIRED)
find_package(octomap REQUIRED)
find_package(dynamicEDT3D REQUIRED)
find_package(GTest)
find_path(PCL_INC pcl/point_cloud.h PATH_SUFFIXES pcl-1.10 pcl-1.8)

include_directories(${NANOMAP_SRC_DIR} ${NANOFLANN_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/stub_include
                    ${EIGEN3_INCLUDE_DIR} ${PCL_INC} ${OCTOMAP_INCLUDE_DIRS} ${DYNAMICEDT3D_INCLUDE_DIRS})

# Upstream core (the ROS-only nanomap_visualizer.cc is left out)
add_library(nanomap STATIC
  ${NANOMAP_SRC_DIR}/nanomap.cc
  ${NANOMAP_SRC_DIR}/pose_manager.cc
  ${NANOMAP_SRC_DIR}/structured_point_cloud_chain.cc
  ${NANOMAP_SRC_DIR}/fov_evaluator.cc)

add_executable(nanomap_bench bench/nanomap_bench.cpp)
target_link_libraries(nanomap_bench nanomap ${OCTOMAP_LIBRARIES} ${DYNAMICEDT3D_LIBRARIES})

if(GTEST_FOUND AND EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/bench/test_nanomap.cpp)
  add_executable(test_nanomap bench/test_nanomap.cpp)
  target_link_libraries(test_nanomap nanomap GTest::GTest pthread)
endif()
