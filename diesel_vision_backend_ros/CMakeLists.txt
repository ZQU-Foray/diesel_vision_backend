cmake_minimum_required(VERSION 3.8)
project(diesel_vision_backend_ros)

set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(diesel_vision_backend REQUIRED)
find_package(rclcpp QUIET)
find_package(rclcpp_components QUIET)
find_package(std_msgs QUIET)
find_package(geometry_msgs QUIET)
find_package(tf2 QUIET)
find_package(tf2_ros QUIET)
find_package(diesel_ros_interfaces_onboard QUIET)
find_package(Eigen3 QUIET)
find_path(AUTONOMY_INTENT_HEADER NAMES diesel_ros_interfaces_onboard/msg/autonomy_intent.hpp
    HINTS ${diesel_ros_interfaces_onboard_INCLUDE_DIRS}
          "${diesel_ros_interfaces_onboard_DIR}/../../../include/diesel_ros_interfaces_onboard")

if(rclcpp_FOUND AND rclcpp_components_FOUND AND std_msgs_FOUND AND geometry_msgs_FOUND
   AND tf2_FOUND AND tf2_ros_FOUND AND diesel_ros_interfaces_onboard_FOUND AND Eigen3_FOUND)
  add_library(vision_backend_component SHARED src/backend_node.cpp)
  target_link_libraries(vision_backend_component
      diesel_vision_backend::diesel_vision_backend Eigen3::Eigen)
  ament_target_dependencies(vision_backend_component
      rclcpp rclcpp_components std_msgs geometry_msgs tf2 tf2_ros diesel_ros_interfaces_onboard)
  if(AUTONOMY_INTENT_HEADER)
    target_compile_definitions(vision_backend_component PRIVATE DIESEL_VISION_HAS_AUTONOMY_INTENT=1)
    message(STATUS "diesel_vision_backend_ros: autonomy/intent support enabled")
  else()
    message(STATUS "diesel_vision_backend_ros: AutonomyIntent not installed, intent support disabled")
  endif()
  rclcpp_components_register_node(vision_backend_component
      PLUGIN "diesel_vision_backend_ros::VisionBackendNode"
      EXECUTABLE vision_backend_node)
  install(TARGETS vision_backend_component
      ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
else()
  message(STATUS "diesel_vision_backend_ros skipped: need rclcpp, tf2 and onboard msgs")
endif()
ament_package()
