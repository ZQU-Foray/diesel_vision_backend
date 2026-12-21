#ifndef DIESEL_VISION_BACKEND_ARMOR_SHOOTER_HPP
#define DIESEL_VISION_BACKEND_ARMOR_SHOOTER_HPP

#include "diesel_vision_backend/armor/tracker.hpp"

namespace diesel_vision_backend {

/// 发射判定参数；容差为弧度，距离为米。
struct ShooterConfig {
    double first_tolerance_rad = 3.0 * 3.14159265358979323846 / 180.0;
    double second_tolerance_rad = 1.0 * 3.14159265358979323846 / 180.0;
    double judge_distance_m = 2.0;
    bool auto_fire = false; ///< 由装配层显式开启；默认关闭
};

enum class ShootReason {
    None,
    Ready,
    AutoFireDisabled,
    SafetyDenied,
    NotTracking,
    AimInvalid,
    GimbalFeedbackInvalid,
    InvalidDistance,
    NoPreviousCommand,
    YawJump,
    GimbalNotAligned,
};

struct ShooterInput {
    TrackerState track_state = TrackerState::Lost;
    bool aim_valid = false;
    double aim_yaw_rad = 0.0;
    double aim_pitch_rad = 0.0;
    double gimbal_yaw_rad = 0.0;
    double gimbal_pitch_rad = 0.0;
    bool gimbal_feedback_valid = false;
    double target_distance_m = 0.0;
    bool fire_authorized = false; ///< 安全门许可；视觉不自授权
};

struct ShootDecision {
    bool fire_request = false;
    ShootReason reason = ShootReason::None;
    double tolerance_rad = 0.0;
    double distance_m = 0.0;
};

/// 纯逻辑发射判定；只产生 fire_request，不发送硬件控制，也不授予开火权限。
class Shooter {
  public:
    explicit Shooter(ShooterConfig config);
    ShootDecision evaluate(const ShooterInput& input);
    void reset();

  private:
    ShooterConfig config_;
    bool has_last_command_ = false;
    double last_command_yaw_rad_ = 0.0;
};

} // namespace diesel_vision_backend

#endif // DIESEL_VISION_BACKEND_ARMOR_SHOOTER_HPP
