cmake_minimum_required(VERSION 3.5)
project(ros_dq_operations)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(dq_operations REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(orocos_kdl REQUIRED)

include_directories(
  include
  ${EIGEN3_INCLUDE_DIR}
)

add_library(ros_dq_operations SHARED src/ros_dq_operations.cpp)
target_include_directories(ros_dq_operations PUBLIC include)
ament_target_dependencies(ros_dq_operations rclcpp dq_operations geometry_msgs tf2 tf2_ros tf2_eigen tf2_geometry_msgs Eigen3 orocos_kdl)

install(TARGETS ros_dq_operations
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include/
)

ament_package()

