#include "diesel_vision_backend/armor/ballistics.hpp"

#include <cmath>

namespace diesel_vision_backend {
namespace {

constexpr double kGravity = 9.7833;
constexpr double kMinHorizontalDistanceM = 1e-6;

} // namespace

TrajectorySolution solve_trajectory(double bullet_speed_m_s, double horizontal_distance_m,
                                    double height_diff_m) {
    if (!std::isfinite(bullet_speed_m_s) || !(bullet_speed_m_s > 0.0) ||
        !std::isfinite(horizontal_distance_m) ||
        !(horizontal_distance_m > kMinHorizontalDistanceM) || !std::isfinite(height_diff_m))
        return {};

    // 由 z = d*tan(theta) - g*d^2/(2*v^2*cos^2(theta))、cos^2=1/(1+tan^2) 得
    // a*tan^2(theta) - d*tan(theta) + (a + h) = 0，其中 a = g*d^2/(2*v^2)。
    const double a = kGravity * horizontal_distance_m * horizontal_distance_m /
                     (2.0 * bullet_speed_m_s * bullet_speed_m_s);
    const double b = -horizontal_distance_m;
    const double c = a + height_diff_m;
    const double discriminant = b * b - 4.0 * a * c;
    if (!std::isfinite(discriminant) || discriminant < 0.0)
        return {};

    const double root = std::sqrt(discriminant);
    const double pitch1 = std::atan((-b + root) / (2.0 * a));
    const double pitch2 = std::atan((-b - root) / (2.0 * a));
    const double time1 = horizontal_distance_m / (bullet_speed_m_s * std::cos(pitch1));
    const double time2 = horizontal_distance_m / (bullet_speed_m_s * std::cos(pitch2));
    if (!std::isfinite(time1) || !(time1 > 0.0) || !std::isfinite(time2) || !(time2 > 0.0))
        return {};

    TrajectorySolution result;
    result.solvable = true;
    if (time1 <= time2) {
        result.pitch_up_rad = pitch1;
        result.flight_time_s = time1;
    } else {
        result.pitch_up_rad = pitch2;
        result.flight_time_s = time2;
    }
    return result;
}

} // namespace diesel_vision_backend
