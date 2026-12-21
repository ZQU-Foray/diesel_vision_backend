#include "diesel_vision_backend/armor/shooter.hpp"

#include <cmath>

namespace diesel_vision_backend {
namespace {

double angle_diff(double a, double b) {
    return std::remainder(a - b, 2.0 * M_PI);
}

} // namespace

Shooter::Shooter(ShooterConfig config) : config_(config) {
}

void Shooter::reset() {
    has_last_command_ = false;
    last_command_yaw_rad_ = 0.0;
}

ShootDecision Shooter::evaluate(const ShooterInput& input) {
    ShootDecision out;
    out.distance_m = input.target_distance_m;

    const bool aim_usable = input.track_state == TrackerState::Tracking && input.aim_valid &&
                            std::isfinite(input.aim_yaw_rad);
    const bool record_command = aim_usable;
    auto finish = [&](ShootReason reason) {
        out.reason = reason;
        if (record_command) {
            last_command_yaw_rad_ = input.aim_yaw_rad;
            has_last_command_ = true;
        } else {
            has_last_command_ = false;
        }
        return out;
    };

    if (!config_.auto_fire)
        return finish(ShootReason::AutoFireDisabled);
    if (!input.fire_authorized)
        return finish(ShootReason::SafetyDenied);
    if (input.track_state != TrackerState::Tracking)
        return finish(ShootReason::NotTracking);
    if (!input.aim_valid || !std::isfinite(input.aim_yaw_rad) ||
        !std::isfinite(input.aim_pitch_rad))
        return finish(ShootReason::AimInvalid);
    if (!input.gimbal_feedback_valid || !std::isfinite(input.gimbal_yaw_rad) ||
        !std::isfinite(input.gimbal_pitch_rad))
        return finish(ShootReason::GimbalFeedbackInvalid);
    if (!std::isfinite(input.target_distance_m) || !(input.target_distance_m > 0.0))
        return finish(ShootReason::InvalidDistance);

    const double tolerance = input.target_distance_m > config_.judge_distance_m
                                 ? config_.second_tolerance_rad
                                 : config_.first_tolerance_rad;
    out.tolerance_rad = tolerance;
    if (!std::isfinite(tolerance) || !(tolerance > 0.0))
        return finish(ShootReason::InvalidDistance);
    if (!has_last_command_)
        return finish(ShootReason::NoPreviousCommand);
    if (std::abs(angle_diff(input.aim_yaw_rad, last_command_yaw_rad_)) > 2.0 * tolerance)
        return finish(ShootReason::YawJump);
    if (std::abs(angle_diff(input.gimbal_yaw_rad, last_command_yaw_rad_)) > tolerance)
        return finish(ShootReason::GimbalNotAligned);
    // 远距离只查 yaw 会让俯仰没跟上的子弹打飞；5 m 场景实测需要同时收口 pitch。
    if (std::abs(input.gimbal_pitch_rad - input.aim_pitch_rad) > tolerance)
        return finish(ShootReason::GimbalNotAligned);

    out.fire_request = true;
    out.reason = ShootReason::Ready;
    return finish(ShootReason::Ready);
}

} // namespace diesel_vision_backend
