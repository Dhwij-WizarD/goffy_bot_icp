cmake_minimum_required(VERSION 3.8)
project(goffy_bot_icp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(include)

add_executable(icp_mapper_node src/icp_mapper.cpp)
add_executable(teleop_twist_stamped_node src/teleop_twist_stamped.cpp)

set(COMMON_DEPS
  rclcpp
  geometry_msgs
  sensor_msgs
  nav_msgs
)

ament_target_dependencies(icp_mapper_node ${COMMON_DEPS} tf2 tf2_ros)
target_link_libraries(icp_mapper_node Eigen3::Eigen)

ament_target_dependencies(teleop_twist_stamped_node ${COMMON_DEPS})

install(TARGETS
  icp_mapper_node
  teleop_twist_stamped_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY
    launch
    urdf
    worlds
    config
    rviz
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

ament_package()
