cmake_minimum_required(VERSION 3.16)
project(diesel_vision_backend)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
# 云台指令下发走平台链路层；本仓不引入 OpenCV / 推理运行时（硬实时后端）。
find_package(diesel_platform_core REQUIRED)

add_library(${PROJECT_NAME} SHARED
    src/arm/level_arm.cpp
    src/arm/motor_angle_mapping.cpp
    src/arm/target_angle_check.cpp
    src/arm/observation.cpp
    src/arm/motion_pipeline.cpp
    src/arm/route_plan.cpp
    src/arm/task_controller.cpp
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
    src/armor/mpc_planner.cpp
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

# MPC 驱动云台的台架探针：会真的动云台，只在显式运行时才动作。
add_executable(gimbal_mpc_sweep tools/gimbal_mpc_sweep.cpp)
target_link_libraries(gimbal_mpc_sweep PRIVATE ${PROJECT_NAME} diesel_platform::link)

# 仿真计算桥，不创建真实设备；演示执行器由工作区MuJoCo脚本提供。
add_executable(arm_motion_sim_bridge src/arm/motion_sim_bridge.cpp)
target_link_libraries(arm_motion_sim_bridge PRIVATE ${PROJECT_NAME})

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
    ament_add_gtest(test_arm_task_controller test/test_arm_task_controller.cpp)
    target_link_libraries(test_arm_task_controller ${PROJECT_NAME})
    ament_add_gtest(test_arm_motion_pipeline test/test_arm_motion_pipeline.cpp)
    target_link_libraries(test_arm_motion_pipeline ${PROJECT_NAME})
    add_executable(test_arm_geometry test/test_arm_geometry.cpp)
    target_link_libraries(test_arm_geometry PRIVATE ${PROJECT_NAME})
    add_test(NAME test_arm_geometry COMMAND test_arm_geometry)
    ament_add_gtest(test_motor_angle_mapping test/test_motor_angle_mapping.cpp)
    target_link_libraries(test_motor_angle_mapping ${PROJECT_NAME})
    ament_add_gtest(test_target_angle_check test/test_target_angle_check.cpp)
    target_link_libraries(test_target_angle_check ${PROJECT_NAME})
    ament_add_gtest(test_arm_observation test/test_arm_observation.cpp)
    target_link_libraries(test_arm_observation ${PROJECT_NAME})
    ament_add_gtest(test_freshness_policy test/test_freshness_policy.cpp)
    target_link_libraries(test_freshness_policy ${PROJECT_NAME})

    ament_add_gtest(test_fusion test/test_fusion.cpp)
    target_link_libraries(test_fusion ${PROJECT_NAME})

    ament_add_gtest(test_world_snapshot test/test_world_snapshot.cpp)
    target_link_libraries(test_world_snapshot ${PROJECT_NAME})

    ament_add_gtest(test_target_type test/test_target_type.cpp)
    target_link_libraries(test_target_type ${PROJECT_NAME})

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

    ament_add_gtest(test_mpc_planner test/test_mpc_planner.cpp)
    target_link_libraries(test_mpc_planner ${PROJECT_NAME})

    ament_add_gtest(test_control_frame_adapter test/test_control_frame_adapter.cpp)
    target_link_libraries(test_control_frame_adapter ${PROJECT_NAME})
endif()

ament_export_dependencies(Eigen3 diesel_platform_core)

ament_package()