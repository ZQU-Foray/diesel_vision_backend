#include <cmath>
#include <gtest/gtest.h>
#include <limits>

#include "diesel_vision_backend/armor/ballistics.hpp"
#include "diesel_vision_backend/armor/world_aim_solver.hpp"

using namespace diesel_vision_backend;

TEST(WorldAimSolverTest, DirectWorldAngleAndOrigin) {
    WorldAimRequest request;
    request.target.xyz = Eigen::Vector3d(4.17, 1.0, 0.5);
    request.target.vxyz.setZero();
    request.target.a = request.target.w = request.target.l = request.target.h = 0.0;
    request.target.r = 0.17;
    request.armor_id = 0;
    request.gimbal_origin_world = Eigen::Vector3d(1.0, 0.0, 0.0);
    const DirectWorldAimSolver solver;
    const auto result = solver.solve(request);
    ASSERT_TRUE(result.valid);
    EXPECT_NEAR(result.yaw_rad, std::atan2(1.0, 3.0), 1e-9);
    EXPECT_NEAR(result.pitch_rad, -std::atan2(0.5, std::sqrt(10.0)), 1e-9);
    request.bullet_speed_m_s = 20.0;
    EXPECT_DOUBLE_EQ(result.pitch_rad, solver.solve(request).pitch_rad); // 直瞄不偷做弹道
    request.armor_id = -1;
    EXPECT_FALSE(solver.solve(request).valid);
    request.armor_id = 0;
    request.observation_stamp_s = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(solver.solve(request).valid);
}

TEST(WorldAimSolverTest, BallisticWorldAimCompensatesGravity) {
    WorldAimRequest request;
    request.target = TargetState{
        Eigen::Vector3d(3.17, 0.0, 0.5), Eigen::Vector3d::Zero(), 0.0, 0.0, 0.17, 0.0, 0.0};
    request.armor_id = 0;
    request.gimbal_origin_world = Eigen::Vector3d::Zero();
    request.bullet_speed_m_s = 23.0;
    const auto result = BallisticWorldAimSolver().solve(request);
    ASSERT_TRUE(result.valid);
    EXPECT_EQ(result.selected_armor_id, 0);
    EXPECT_GT(result.flight_time_s, 0.0);
    EXPECT_NEAR(result.yaw_rad, 0.0, 1e-9);
    const auto expected = solve_trajectory(23.0, 3.0, 0.5);
    ASSERT_TRUE(expected.solvable);
    EXPECT_NEAR(result.pitch_rad, expected.pitch_rad, 1e-9);
    const auto direct = DirectWorldAimSolver().solve(request);
    ASSERT_TRUE(direct.valid);
    EXPECT_NE(result.pitch_rad, direct.pitch_rad);
}

TEST(WorldAimSolverTest, BallisticWorldAimIteratesForMovingTarget) {
    WorldAimRequest request;
    request.target = TargetState{
        Eigen::Vector3d(3.17, 0.0, 0.5), Eigen::Vector3d(-1.0, 0.0, 0.0), 0.0, 0.0, 0.17, 0.0, 0.0};
    request.armor_id = 0;
    request.bullet_speed_m_s = 23.0;
    const auto result = BallisticWorldAimSolver().solve(request);
    ASSERT_TRUE(result.valid);
    EXPECT_GT(result.flight_time_s, 0.0);
}

TEST(WorldAimSolverTest, BallisticWorldAimRejectsZeroBulletSpeed) {
    WorldAimRequest request;
    request.target = TargetState{
        Eigen::Vector3d(3.17, 0.0, 0.5), Eigen::Vector3d::Zero(), 0.0, 0.0, 0.17, 0.0, 0.0};
    request.armor_id = 0;
    request.bullet_speed_m_s = 0.0;
    EXPECT_FALSE(BallisticWorldAimSolver().solve(request).valid);
}

TEST(WorldAimSolverTest, TeammateImplementationCanBeTestedWithoutHardware) {
    class TestSolver final : public WorldAimSolver {
      public:
        WorldAimResult solve(const WorldAimRequest&) const override {
            return {0.1, -0.2, true}; // 只验证替换边界 不是弹道实现
        }
    } solver;
    const WorldAimSolver& interface = solver;
    EXPECT_DOUBLE_EQ(interface.solve(WorldAimRequest{}).yaw_rad, 0.1);
}
