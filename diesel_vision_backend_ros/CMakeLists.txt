cmake_minimum_required(VERSION 3.8)
project(diesel_vision_backend_ros)

set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(diesel_ros_interfaces_onboard REQUIRED)
find_package(diesel_vision_backend REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(vision_backend_component SHARED src/backend_node.cpp)
target_link_libraries(vision_backend_component
    diesel_vision_backend::diesel_vision_backend Eigen3::Eigen)
ament_target_dependencies(vision_backend_component
    rclcpp rclcpp_components std_msgs geometry_msgs tf2 tf2_ros diesel_ros_interfaces_onboard)
rclcpp_components_register_node(vision_backend_component
    PLUGIN "diesel_vision_backend_ros::VisionBackendNode"
    EXECUTABLE vision_backend_node)
install(TARGETS vision_backend_component
    ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_package()
