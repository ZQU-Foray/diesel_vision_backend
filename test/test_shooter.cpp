#include <gtest/gtest.h>

#include <cmath>

#include "diesel_vision_backend/armor/shooter.hpp"

using namespace diesel_vision_backend;

namespace {

constexpr double kDeg = M_PI / 180.0;

ShooterConfig enabled_config() {
    ShooterConfig c;
    c.auto_fire = true;
    return c;
}

ShooterInput ready_input() {
    ShooterInput i;
    i.track_state = TrackerState::Tracking;
    i.aim_valid = true;
    i.aim_yaw_rad = 0.2;
    i.gimbal_yaw_rad = 0.2;
    i.gimbal_feedback_valid = true;
    i.target_distance_m = 1.0;
    i.fire_authorized = true;
    return i;
}

} // namespace

TEST(Shooter, DefaultsToAutoFireDisabled) {
    Shooter shooter{ShooterConfig{}};
    const auto d = shooter.evaluate(ready_input());
    EXPECT_FALSE(d.fire_request);
    EXPECT_EQ(d.reason, ShootReason::AutoFireDisabled);
}

TEST(Shooter, FirstCommandCannotFireThenAlignedCommandCan) {
    Shooter shooter{enabled_config()};
    const auto in = ready_input();
    const auto first = shooter.evaluate(in);
    EXPECT_FALSE(first.fire_request);
    EXPECT_EQ(first.reason, ShootReason::NoPreviousCommand);
    const auto second = shooter.evaluate(in);
    EXPECT_TRUE(second.fire_request);
    EXPECT_EQ(second.reason, ShootReason::Ready);
    EXPECT_NEAR(second.tolerance_rad, 3.0 * kDeg, 1e-12);
}

TEST(Shooter, RequiresSafetyPermission) {
    Shooter shooter{enabled_config()};
    auto in = ready_input();
    in.fire_authorized = false;
    const auto denied = shooter.evaluate(in);
    EXPECT_FALSE(denied.fire_request);
    EXPECT_EQ(denied.reason, ShootReason::SafetyDenied);
}

TEST(Shooter, DistanceSelectsToleranceForGimbalAlignment) {
    Shooter shooter{enabled_config()};
    auto in = ready_input();
    (void)shooter.evaluate(in); // 记录上一条指令
    in.gimbal_yaw_rad = in.aim_yaw_rad + 2.5 * kDeg;
    in.target_distance_m = 1.0;
    const auto near = shooter.evaluate(in);
    EXPECT_TRUE(near.fire_request);
    EXPECT_EQ(near.reason, ShootReason::Ready);
    EXPECT_NEAR(near.tolerance_rad, 3.0 * kDeg, 1e-12);
    in.target_distance_m = 3.0;
    const auto far = shooter.evaluate(in);
    EXPECT_FALSE(far.fire_request);
    EXPECT_EQ(far.reason, ShootReason::GimbalNotAligned);
    EXPECT_NEAR(far.tolerance_rad, 1.0 * kDeg, 1e-12);
}

TEST(Shooter, RequiresPitchAlignmentAtDistance) {
    Shooter shooter{enabled_config()};
    auto in = ready_input();
    in.target_distance_m = 5.0;
    in.aim_pitch_rad = 0.05;
    in.gimbal_pitch_rad = 0.05;
    (void)shooter.evaluate(in);
    in.gimbal_pitch_rad = 0.05 + 1.5 * kDeg;
    const auto misaligned = shooter.evaluate(in);
    EXPECT_FALSE(misaligned.fire_request);
    EXPECT_EQ(misaligned.reason, ShootReason::GimbalNotAligned);
    in.gimbal_pitch_rad = 0.05;
    EXPECT_TRUE(shooter.evaluate(in).fire_request);
}

TEST(Shooter, RejectsYawJump) {
    Shooter shooter{enabled_config()};
    auto in = ready_input();
    (void)shooter.evaluate(in);
    in.aim_yaw_rad += 0.2; // 约 11.5°，超过 2×3°
    in.gimbal_yaw_rad = in.aim_yaw_rad;
    const auto d = shooter.evaluate(in);
    EXPECT_FALSE(d.fire_request);
    EXPECT_EQ(d.reason, ShootReason::YawJump);
}

TEST(Shooter, RejectsInvalidTargetAndFeedback) {
    Shooter shooter{enabled_config()};
    auto in = ready_input();
    in.track_state = TrackerState::TempLost;
    EXPECT_EQ(shooter.evaluate(in).reason, ShootReason::NotTracking);
    in = ready_input();
    in.aim_valid = false;
    EXPECT_EQ(shooter.evaluate(in).reason, ShootReason::AimInvalid);
    in = ready_input();
    in.gimbal_feedback_valid = false;
    EXPECT_EQ(shooter.evaluate(in).reason, ShootReason::GimbalFeedbackInvalid);
    in = ready_input();
    in.target_distance_m = 0.0;
    EXPECT_EQ(shooter.evaluate(in).reason, ShootReason::InvalidDistance);
}

TEST(Shooter, ResetsStateAfterLosingTracking) {
    Shooter shooter{enabled_config()};
    auto in = ready_input();
    (void)shooter.evaluate(in);
    in.track_state = TrackerState::Lost;
    (void)shooter.evaluate(in);
    in = ready_input();
    EXPECT_EQ(shooter.evaluate(in).reason, ShootReason::NoPreviousCommand);
}
