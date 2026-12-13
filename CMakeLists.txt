cmake_minimum_required(VERSION 3.16)
project(diesel_vision_backend)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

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

ament_package()