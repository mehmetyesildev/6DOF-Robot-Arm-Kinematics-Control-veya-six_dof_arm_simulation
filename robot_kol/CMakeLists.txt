cmake_minimum_required(VERSION 2.8.3)
project(robot_kol)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  moveit_core
  moveit_ros_planning_interface
  geometric_shapes
  moveit_visual_tools
  robot_state_publisher
  xacro
  tf2_eigen
  tf2_geometry_msgs
)

# KDL kütüphanesi
find_package(orocos_kdl REQUIRED)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${orocos_kdl_INCLUDE_DIRS}  # KDL include dizini
  ${moveit_visual_tools_INCLUDE_DIRS}
)

# Executables
add_executable(cember_ciz_node src/cember_ciz.cpp)
target_link_libraries(cember_ciz_node
  ${catkin_LIBRARIES}
  ${moveit_visual_tools_LIBRARIES}
)

add_executable(soru6_node src/soru6.cpp)
target_link_libraries(soru6_node
  ${catkin_LIBRARIES}
  ${orocos_kdl_LIBRARIES}   # KDL kütüphanesini ekledik
)

# Install
install(TARGETS cember_ciz_node soru6_node
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

