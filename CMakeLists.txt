cmake_minimum_required(VERSION 3.16)
project(diesel_vision_backend)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

option(DIESEL_VISION_BUILD_ROS_SHELL
    "Build optional ROS 2 backend shell (sentry only); explicitly set ON for sentry" OFF)

# 构建类型：未指定时默认 Release，与 CI（-DCMAKE_BUILD_TYPE=Release）保持一致。
# 原因：空 CMAKE_BUILD_TYPE 既不定义 NDEBUG 也不加 -O2，会让 test_native_control_loop /
# test_control_frame_adapter 里 #ifndef NDEBUG 的分支按「安全闸开启」期望下发控制帧，
# 而 CI 的 Release 走 #else 分支期望不下发 —— 同一份代码两套结果，属于可复现性问题。
# 需要调试时显式传 -DCMAKE_BUILD_TYPE=Debug，此时上述两条安全闸用例会红，属预期。
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  message(STATUS "CMAKE_BUILD_TYPE 未指定，默认 Release（与 CI 一致）；调试请用 -DCMAKE_BUILD_TYPE=Debug")
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
# 云台指令下发走平台链路层；本仓不引入 OpenCV / 推理运行时（硬实时后端）。
find_package(diesel_platform_core REQUIRED)

add_library(${PROJECT_NAME} SHARED
    src/armor/filter_friendly.cpp
    src/armor/aimer.cpp
    src/armor/target.cpp
    src/armor/tracker.cpp
    src/armor/sp_association.cpp
    src/armor/tracked_aim.cpp
    src/armor/world_aim_solver.cpp
    src/armor/aim_pipeline.cpp
    src/armor/fusion.cpp
    src/armor/world_snapshot.cpp
    src/armor/native_control_loop.cpp
    src/armor/control_frame_adapter.cpp
)

target_link_libraries(${PROJECT_NAME} PUBLIC
    Eigen3::Eigen
    diesel_platform::link
)

target_include_directories(${PROJECT_NAME} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

install(TARGETS ${PROJECT_NAME}
    EXPORT export_${PROJECT_NAME}
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_freshness_policy test/test_freshness_policy.cpp)
    target_link_libraries(test_freshness_policy ${PROJECT_NAME})

    ament_add_gtest(test_fusion test/test_fusion.cpp)
    target_link_libraries(test_fusion ${PROJECT_NAME})

    ament_add_gtest(test_world_snapshot test/test_world_snapshot.cpp)
    target_link_libraries(test_world_snapshot ${PROJECT_NAME})

    ament_add_gtest(test_target_type test/test_target_type.cpp)
    target_link_libraries(test_target_type ${PROJECT_NAME})

    ament_add_gtest(test_intent_policy test/test_intent_policy.cpp)
    target_link_libraries(test_intent_policy ${PROJECT_NAME})

    ament_add_gtest(test_aim_pipeline test/test_aim_pipeline.cpp)
    target_link_libraries(test_aim_pipeline ${PROJECT_NAME})
    ament_add_gtest(test_native_control_loop test/test_native_control_loop.cpp)
    target_link_libraries(test_native_control_loop ${PROJECT_NAME})
    ament_add_gtest(test_filter_friendly test/test_filter_friendly.cpp)
    target_link_libraries(test_filter_friendly ${PROJECT_NAME})

    ament_add_gtest(test_aimer test/test_aimer.cpp)
    target_link_libraries(test_aimer ${PROJECT_NAME})

    ament_add_gtest(test_target test/test_target.cpp)
    target_link_libraries(test_target ${PROJECT_NAME})

    ament_add_gtest(test_tracker test/test_tracker.cpp)
    target_link_libraries(test_tracker ${PROJECT_NAME})

    ament_add_gtest(test_sp_association test/test_sp_association.cpp)
    target_link_libraries(test_sp_association ${PROJECT_NAME})

    ament_add_gtest(test_tracked_aim test/test_tracked_aim.cpp)
    target_link_libraries(test_tracked_aim ${PROJECT_NAME})

    ament_add_gtest(test_world_aim_solver test/test_world_aim_solver.cpp)
    target_link_libraries(test_world_aim_solver ${PROJECT_NAME})

    ament_add_gtest(test_control_frame_adapter test/test_control_frame_adapter.cpp)
    target_link_libraries(test_control_frame_adapter ${PROJECT_NAME})
endif()

ament_export_dependencies(Eigen3 diesel_platform_core)

# ---- 跨前后端工具（可选，后端 L4 向下依赖 L3 前端） ----
# 联调桥 / 自动瞄准入口原先放在 diesel_vision_frontend（L3）里引用本仓（L4），
# 违反分层依赖方向；迁入本仓后依赖方向为 L4 -> L3，方向合法。
find_package(diesel_vision_frontend QUIET)
find_path(MVS_INCLUDE_DIR MvCameraControl.h HINTS /opt/MVS/include $ENV{MVS_HOME}/include)
find_library(MVS_LIBRARY MvCameraControl HINTS /opt/MVS/lib/64 $ENV{MVS_HOME}/lib/64)
if(diesel_vision_frontend_FOUND)
  get_target_property(_vision_frontend_link_libs
      diesel_vision_frontend::diesel_vision_frontend INTERFACE_LINK_LIBRARIES)
  set(_vision_frontend_onnx_dir "")
  foreach(_lib IN LISTS _vision_frontend_link_libs)
    if(_lib MATCHES "libonnxruntime\\.so")
      get_filename_component(_vision_frontend_onnx_dir "${_lib}" DIRECTORY)
    endif()
  endforeach()
  add_executable(diesel_vision_backend_bridge tools/backend_bridge.cpp)
  target_link_libraries(diesel_vision_backend_bridge PRIVATE
      ${PROJECT_NAME} diesel_vision_frontend::diesel_vision_frontend)
  target_compile_options(diesel_vision_backend_bridge PRIVATE -Wno-deprecated-declarations)
  set_target_properties(diesel_vision_backend_bridge PROPERTIES
      INSTALL_RPATH "${_vision_frontend_onnx_dir}")
  install(TARGETS diesel_vision_backend_bridge RUNTIME DESTINATION lib/${PROJECT_NAME})
else()
  message(STATUS "vision tools: 未找到 diesel_vision_frontend，跳过 backend_bridge/auto_aim")
endif()

if(diesel_vision_frontend_FOUND AND MVS_INCLUDE_DIR AND MVS_LIBRARY)
  add_executable(diesel_vision_backend_auto_aim tools/auto_aim.cpp)
  target_include_directories(diesel_vision_backend_auto_aim PRIVATE
      ${MVS_INCLUDE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/tools)
  target_link_libraries(diesel_vision_backend_auto_aim PRIVATE
      ${PROJECT_NAME} diesel_vision_frontend::diesel_vision_frontend ${MVS_LIBRARY})
  target_compile_options(diesel_vision_backend_auto_aim PRIVATE -Wno-deprecated-declarations)
  get_filename_component(_vision_autoaim_mvs_dir "${MVS_LIBRARY}" DIRECTORY)
  set_target_properties(diesel_vision_backend_auto_aim PROPERTIES
      INSTALL_RPATH "${_vision_autoaim_mvs_dir};${_vision_frontend_onnx_dir}"
      BUILD_RPATH "${_vision_autoaim_mvs_dir};${_vision_frontend_onnx_dir}")
  install(TARGETS diesel_vision_backend_auto_aim RUNTIME DESTINATION lib/${PROJECT_NAME})
endif()

# ROS 薄壳（可选）：核心库保持去 ROS；仅当 ROS 2 与 onboard 消息包可用时构建。
if(DIESEL_VISION_BUILD_ROS_SHELL)
  find_package(rclcpp QUIET)
  find_package(rclcpp_components QUIET)
  find_package(std_msgs QUIET)
  find_package(geometry_msgs QUIET)
  find_package(tf2 QUIET)
  find_package(tf2_ros QUIET)
  find_package(diesel_ros_interfaces_onboard QUIET)
  if(rclcpp_FOUND AND rclcpp_components_FOUND AND std_msgs_FOUND AND geometry_msgs_FOUND
     AND tf2_FOUND AND tf2_ros_FOUND AND diesel_ros_interfaces_onboard_FOUND)
    add_library(vision_backend_component SHARED ros/backend_node.cpp)
    target_include_directories(vision_backend_component PRIVATE ${EIGEN3_INCLUDE_DIR})
    target_link_libraries(vision_backend_component ${PROJECT_NAME})
    ament_target_dependencies(vision_backend_component
        rclcpp rclcpp_components std_msgs geometry_msgs tf2 tf2_ros diesel_ros_interfaces_onboard)
    rclcpp_components_register_node(vision_backend_component
        PLUGIN "diesel_vision_backend_ros::VisionBackendNode"
        EXECUTABLE vision_backend_node)
    install(TARGETS vision_backend_component
        ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
    message(STATUS "vision_backend ROS 薄壳已启用")
  else()
    message(STATUS "ROS 2 / onboard 消息包未找到：跳过 vision_backend ROS 薄壳")
  endif()
endif()

ament_package()