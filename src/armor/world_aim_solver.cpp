#include "diesel_vision_backend/armor/world_aim_solver.hpp"

#include <cmath>

#include "diesel_vision_backend/armor/aimer.hpp"
#include "diesel_vision_backend/armor/ballistics.hpp"
#include "diesel_vision_backend/armor/tracked_aim.hpp"

namespace diesel_vision_backend {

WorldAimResult DirectWorldAimSolver::solve(const WorldAimRequest& request) const {
    if (!std::isfinite(request.observation_stamp_s) || request.observation_stamp_s < 0.0 ||
        !request.gimbal_origin_world.allFinite()) {
        return {};
    }
    const Eigen::Vector3d position =
        predict_tracked_armor(request.target, request.armor_id, request.prediction_s);
    if (!position.allFinite()) {
        return {};
    }
    // 这里方向仍在世界系 复用直瞄公式 得到的就是世界系角度
    // 传0明确不使用弹速 不把队友的弹道逻辑塞进跟踪器
    const auto command = aim_at(position - request.gimbal_origin_world, 0.0);
    WorldAimResult result{command.yaw, command.pitch, command.valid};
    if (command.valid)
        result.selected_armor_id = request.armor_id;
    return result;
}

WorldAimResult BallisticWorldAimSolver::solve(const WorldAimRequest& request) const {
    if (!std::isfinite(request.observation_stamp_s) || request.observation_stamp_s < 0.0 ||
        !std::isfinite(request.prediction_s) || request.prediction_s < 0.0 ||
        !request.gimbal_origin_world.allFinite() || !std::isfinite(request.bullet_speed_m_s) ||
        !(request.bullet_speed_m_s > 0.0))
        return {};

    int previous = (request.armor_id >= 0 && request.armor_id < 4) ? request.armor_id : -1;
    double flight_time_s = 0.0;
    WorldAimResult output;
    bool converged = false;
    for (int iteration = 0; iteration < 10; ++iteration) {
        const double predict_s = request.prediction_s + flight_time_s;
        if (!std::isfinite(predict_s) || predict_s > 1.0)
            return {};
        const auto selection =
            select_aim_armor(request.target, request.gimbal_origin_world, predict_s, previous);
        if (!selection.valid())
            return {};
        const Eigen::Vector3d point =
            predict_tracked_armor(request.target, selection.armor_id, predict_s);
        if (!point.allFinite())
            return {};
        const Eigen::Vector3d relative = point - request.gimbal_origin_world;
        const double distance = std::hypot(relative.x(), relative.y());
        const auto trajectory = solve_trajectory(request.bullet_speed_m_s, distance, relative.z());
        if (!trajectory.solvable)
            return {};

        previous = selection.armor_id;
        output.yaw_rad = std::atan2(relative.y(), relative.x());
        output.pitch_rad = trajectory.pitch_rad;
        output.selected_armor_id = selection.armor_id;
        output.flight_time_s = trajectory.flight_time_s;
        if (std::abs(trajectory.flight_time_s - flight_time_s) < 0.001) {
            converged = true;
            break;
        }
        flight_time_s = trajectory.flight_time_s;
    }
    if (!converged || !std::isfinite(output.yaw_rad) || !std::isfinite(output.pitch_rad) ||
        std::abs(output.pitch_rad) >= 70.0 * M_PI / 180.0)
        return {};
    output.valid = true;
    return output;
}

} // namespace diesel_vision_backend
