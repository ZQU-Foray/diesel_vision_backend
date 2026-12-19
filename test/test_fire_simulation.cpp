#include <gtest/gtest.h>

#include <cmath>

#include "diesel_vision_backend/armor/ballistics.hpp"
#include "diesel_vision_backend/armor/shooter.hpp"
#include "diesel_vision_backend/armor/tracked_aim.hpp"
#include "diesel_vision_backend/armor/world_aim_solver.hpp"

using namespace diesel_vision_backend;

namespace {

constexpr double kGravity = 9.7833;
constexpr double kBulletSpeed = 23.0;

TargetState target_state() {
    TargetState s;
    s.xyz = Eigen::Vector3d(3.17, 1.0, 0.5);
    s.vxyz = Eigen::Vector3d::Zero();
    s.a = 0.0;
    s.w = 0.0;
    s.r = 0.17;
    s.l = 0.0;
    s.h = 0.0;
    return s;
}

} // namespace

TEST(FireSimulation, BallisticBulletReachesPredictedPlate) {
    const TargetState state = target_state();
    WorldAimRequest request;
    request.target = state;
    request.armor_id = 0;
    request.bullet_speed_m_s = kBulletSpeed;
    const auto aim = BallisticWorldAimSolver().solve(request);
    ASSERT_TRUE(aim.valid);
    ASSERT_GT(aim.flight_time_s, 0.0);

    const double t = aim.flight_time_s;
    const double pitch_up = -aim.pitch_rad;
    const double horizontal_speed = kBulletSpeed * std::cos(pitch_up);
    const Eigen::Vector3d bullet(horizontal_speed * std::cos(aim.yaw_rad) * t,
                                 horizontal_speed * std::sin(aim.yaw_rad) * t,
                                 kBulletSpeed * std::sin(pitch_up) * t - 0.5 * kGravity * t * t);
    const Eigen::Vector3d plate = predict_tracked_armor(state, aim.selected_armor_id, t);
    EXPECT_LT((bullet - plate).norm(), 1e-6);
}

TEST(FireSimulation, ShooterWaitsUntilGimbalAligned) {
    const TargetState state = target_state();
    WorldAimRequest request;
    request.target = state;
    request.armor_id = 0;
    request.bullet_speed_m_s = kBulletSpeed;
    const auto aim = BallisticWorldAimSolver().solve(request);
    ASSERT_TRUE(aim.valid);

    ShooterConfig config;
    config.auto_fire = true;
    Shooter shooter{config};
    ShooterInput input;
    input.track_state = TrackerState::Tracking;
    input.aim_valid = aim.valid;
    input.aim_yaw_rad = aim.yaw_rad;
    input.gimbal_feedback_valid = true;
    input.target_distance_m = std::hypot(state.xyz.x(), state.xyz.y());
    input.fire_authorized = true;

    // 云台从当前 0 逐渐转向命令角；只有进入容差后才允许发射。
    input.gimbal_yaw_rad = 0.0;
    EXPECT_FALSE(shooter.evaluate(input).fire_request); // 第一条命令先记录
    bool fired = false;
    for (int i = 1; i <= 20; ++i) {
        input.gimbal_yaw_rad = aim.yaw_rad * static_cast<double>(i) / 20.0;
        const auto decision = shooter.evaluate(input);
        if (decision.fire_request) {
            fired = true;
            EXPECT_EQ(decision.reason, ShootReason::Ready);
            break;
        }
        EXPECT_EQ(decision.reason, ShootReason::GimbalNotAligned);
    }
    EXPECT_TRUE(fired);
}
