#ifndef DIESEL_VISION_BACKEND_ARMOR_BALLISTICS_HPP
#define DIESEL_VISION_BACKEND_ARMOR_BALLISTICS_HPP

namespace diesel_vision_backend {

/// 抛体弹道解算结果（忽略空气阻力）。
struct TrajectorySolution {
    bool solvable = false;      ///< false 时其余字段无意义
    double pitch_rad = 0.0;     ///< 俯仰角，向下为正（全队约定），单位 rad
    double flight_time_s = 0.0; ///< 弹丸飞行时间，单位 s
};

/// 在给定弹速、水平距离和高度差下求飞行时间较短的弹道。
/// @param bullet_speed_m_s 弹速，m/s，必须有限且 > 0
/// @param horizontal_distance_m 目标与发射点的水平距离，m，必须有限且 > 1e-6
/// @param height_diff_m 目标高度减发射点高度，m，向上为正
/// 返回的 pitch 统一按全队约定向下为正；输入非法、水平距离退化或弹道不可达时返回 solvable=false。
TrajectorySolution solve_trajectory(double bullet_speed_m_s, double horizontal_distance_m,
                                    double height_diff_m);

} // namespace diesel_vision_backend

#endif // DIESEL_VISION_BACKEND_ARMOR_BALLISTICS_HPP
