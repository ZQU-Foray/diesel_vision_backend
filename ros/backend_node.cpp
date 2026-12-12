// 哨兵视觉 ROS2 壳（适配层）—— 薄壳，算法核心仍是纯 C++ 后端（设计 §7.5 去
// ROS）。 职责：订阅前端 ObservationArray → 调后端 AimPipeline → 发布
// WorldSnapshot 给决策/导航。 本壳不做检测/PnP（那是前端），只做「协议消息 ↔
// 后端 POD」翻译与 ROS 收发。
//
// 关键口径（审计整改）：
//  X-2 时间戳：WorldSnapshot.stamp 用绝对时间（ROS time），不再用后端单调秒。
//      做法：管线 now 与观测 stamp 都用绝对 ROS
//      时间，新鲜度差值仍正确，输出即绝对时间。
//  X-6 id/class：TrackedTarget.id 由壳按「单目标固定 id」分配（仓内唯一、
//      单调递增、0–254 循环、255 保留）；target_class 单目标均为 Armor。
//      后端 SnapshotTrack 尚未提供稳定轨号/类别，补齐后改为透传。
//  X-7 兵种：Observation.msg 无 target_type 字段，后端壳不再拿类别冒充兵种，
//      一律填 -1（未知），待 interfaces 补字段。
//  X-8 missed_frames：透传跟踪器连续未命中帧数（无 tracked 时填 0）；
//      age_s 核心未提供，暂填 0（TODO）。
//  X-9 pose_valid：协议 Observation.msg 暂无该字段，壳按协议「未解算时 xyz_camera
//      三分量均填 NaN」推断；interfaces 补字段后改为直接透传（见 on_obs 内 TODO）。
//  X-5 IFF：契约尚无 enemy_confirmed 字段，敌我确认暂缺，待 interfaces
//  冻结补字段。 姿态：实车应订阅 IMU
//  做图像—姿态时间对齐；壳暂用单位四元数（云台固定假设）。
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "diesel_vision_backend/armor/aim_pipeline.hpp"
#include "diesel_vision_backend/armor/observation.hpp"
#include "diesel_vision_backend/armor/world_snapshot.hpp"

#include "diesel_interfaces/msg/observation_array.hpp"
#include "diesel_interfaces/msg/world_snapshot.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

namespace be = diesel_vision_backend;

namespace diesel_vision_backend_ros {
namespace msg = diesel_interfaces::msg;

namespace {

/// 关联诊断原因的可读名（核心层只给枚举，不给字符串）
const char* assoc_reason_name(be::AssociationDiagnostics::Reason reason) {
    switch (reason) {
    case be::AssociationDiagnostics::Reason::None:
        return "NONE";
    case be::AssociationDiagnostics::Reason::Initialized:
        return "INITIALIZED";
    case be::AssociationDiagnostics::Reason::Matched:
        return "MATCHED";
    case be::AssociationDiagnostics::Reason::Empty:
        return "EMPTY";
    case be::AssociationDiagnostics::Reason::Invalid:
        return "INVALID";
    case be::AssociationDiagnostics::Reason::RobotId:
        return "ROBOT_ID";
    case be::AssociationDiagnostics::Reason::YawGate:
        return "YAW_GATE";
    case be::AssociationDiagnostics::Reason::DistanceGate:
        return "DISTANCE_GATE";
    case be::AssociationDiagnostics::Reason::TimeGap:
        return "TIME_GAP";
    case be::AssociationDiagnostics::Reason::BearingGate:
        return "BEARING_GATE";
    case be::AssociationDiagnostics::Reason::DepthGate:
        return "DEPTH_GATE";
    case be::AssociationDiagnostics::Reason::RadiusOutOfRange:
        return "RADIUS_OUT_OF_RANGE";
    case be::AssociationDiagnostics::Reason::NisDiverged:
        return "NIS_DIVERGED";
    }
    return "UNKNOWN";
}

/// 轨迹状态可读名（Lost/Detecting/Tracking/TempLost）
const char* tracker_state_name(be::TrackerState state) {
    switch (state) {
    case be::TrackerState::Lost:
        return "LOST";
    case be::TrackerState::Detecting:
        return "DETECTING";
    case be::TrackerState::Tracking:
        return "TRACKING";
    case be::TrackerState::TempLost:
        return "TEMP_LOST";
    }
    return "UNKNOWN";
}

} // namespace

class VisionBackendNode : public rclcpp::Node {
  public:
    explicit VisionBackendNode(const rclcpp::NodeOptions& options)
        : Node("vision_backend", options) {
        // 手眼外参应由装配根注入真实标定；壳默认单位阵（相机系=云台系），仅用于打通链路。
        be::HandEyeCalibration handeye;
        be::AimPipelineConfig cfg;
        cfg.backend = be::AimBackend::TrackerEkf;
        cfg.tracker = be::runtime_tracker_config(0.092, 0.25);
        pipeline_ = std::make_unique<be::AimPipeline>(handeye, cfg);

        // QoS：观测用 sensor_data（best_effort 小队列），快照用 reliable
        // 保证决策拿到。
        sub_ = create_subscription<msg::ObservationArray>(
            "vision/observations", rclcpp::SensorDataQoS(),
            [this](msg::ObservationArray::SharedPtr m) { on_obs(*m); });
        pub_ = create_publisher<msg::WorldSnapshot>("vision/world_snapshot",
                                                    rclcpp::QoS(10).reliable());
        RCLCPP_INFO(get_logger(), "vision_backend shell up: obs->world_snapshot");
    }

  private:
    void on_obs(const msg::ObservationArray& m) {
        // 绝对时间（秒）：观测与 now 同源 ROS
        // time，新鲜度差值正确，输出即绝对时间（X-2）。
        const double frame_stamp = rclcpp::Time(m.stamp).seconds();
        const double now = this->now().seconds();
        std::vector<be::Observation> obs;
        obs.reserve(m.observations.size());
        for (const auto& o : m.observations) {
            be::Observation b;
            b.stamp_s = rclcpp::Time(o.stamp).seconds();
            b.target_class = static_cast<be::TargetClass>(o.target_class);
            b.source = static_cast<be::ObservationSource>(o.source);
            b.armor_id = o.armor_id;
            // 协议 Observation.msg 暂无兵种字段（无 target_type），不得拿类别冒充；
            // 契约补字段前一律填 -1（未知）。TODO(interfaces): 补兵种字段后改为透传。
            b.target_type = -1;
            b.xyz_camera = Eigen::Vector3d(o.xyz_camera[0], o.xyz_camera[1], o.xyz_camera[2]);
            b.normal_camera =
                Eigen::Vector3d(o.normal_camera[0], o.normal_camera[1], o.normal_camera[2]);
            // 协议 Observation.msg 暂无 pose_valid 字段，但协议规定「未解算时
            // xyz_camera 三分量均填 NaN」，故按此推断位置可用性：三分量全有限即位置可用。
            // TODO(interfaces): 协议补 pose_valid 字段后改为直接透传 o.pose_valid。
            b.pose_valid = std::isfinite(o.xyz_camera[0]) && std::isfinite(o.xyz_camera[1]) &&
                           std::isfinite(o.xyz_camera[2]);
            b.normal_valid = o.normal_valid;
            b.confidence = o.confidence;
            b.reprojection_error = o.reprojection_error;
            obs.push_back(b);
        }
        // 单位姿态（云台固定假设）；实车由 IMU 订阅替换。
        const std::vector<be::AttitudeSample> hist{
            {frame_stamp - 0.005, Eigen::Quaterniond::Identity()},
            {frame_stamp + 0.005, Eigen::Quaterniond::Identity()}};
        const auto result = pipeline_->process_observations(obs, frame_stamp, now, hist);

        // 诊断日志（只读，不改变任何控制输出）：每帧 DEBUG 记下输入/融合/跟踪口径，
        // invalid 时另打 2 秒节流的 WARN，便于现场判断是"没观测/融合丢光/新鲜度拒帧/
        // 关联门限拒帧"哪一段。核心层没有标量 NIS 值字段，NIS 只能从
        // AssociationDiagnostics::reason=NIS_DIVERGED 与各门限计数间接看出（core TODO）。
        const double frame_age_ms = (now - frame_stamp) * 1.0e3;
        const int track_count = static_cast<int>(result.snapshot.tracks.size());
        if (result.tracked.has_value()) {
            const be::TrackerResult& tracked = *result.tracked;
            const be::AssociationDiagnostics& diag = tracked.diagnostics;
            RCLCPP_DEBUG(get_logger(),
                         "obs in=%zu valid=%d reason='%s' stale=%d(%s) fused=%d dropped=%d "
                         "merged=%d tracks=%d selected=%d world_obs=%d age=%.2fms "
                         "state=%d(%s) predicted_only=%d missed=%d armor_id=%d diag=%s "
                         "invalid=%d robot_id=%d yaw_gate=%d dist_gate=%d bearing_gate=%d "
                         "depth_gate=%d secondary=%d dt=%.4fs nearest_dist=%.2fm "
                         "nearest_yaw=%.4frad pos_residual=%.3fm",
                         obs.size(), static_cast<int>(result.valid), result.reason.c_str(),
                         static_cast<int>(result.stale), be::stale_name(result.stale),
                         result.fused_count, result.fused_dropped, result.fused_merged, track_count,
                         result.selected_plate, result.world_observation_count, frame_age_ms,
                         static_cast<int>(tracked.state), tracker_state_name(tracked.state),
                         static_cast<int>(tracked.predicted_only), tracked.missed_frames,
                         tracked.associated_armor_id, assoc_reason_name(diag.reason),
                         diag.invalid_count, diag.robot_id_mismatch_count, diag.yaw_gate_count,
                         diag.distance_gate_count, diag.bearing_gate_count, diag.depth_gate_count,
                         diag.secondary_update_count, diag.dt_s, diag.nearest_distance_m,
                         diag.nearest_yaw_error_rad, diag.primary_position_residual_m);
        } else {
            RCLCPP_DEBUG(get_logger(),
                         "obs in=%zu valid=%d reason='%s' stale=%d(%s) fused=%d dropped=%d "
                         "merged=%d tracks=%d selected=%d world_obs=%d age=%.2fms tracked=none",
                         obs.size(), static_cast<int>(result.valid), result.reason.c_str(),
                         static_cast<int>(result.stale), be::stale_name(result.stale),
                         result.fused_count, result.fused_dropped, result.fused_merged, track_count,
                         result.selected_plate, result.world_observation_count, frame_age_ms);
        }
        if (!result.valid) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "invalid: reason='%s' stale=%d(%s) fused=%d dropped=%d merged=%d "
                                 "tracks=%d world_obs=%d age=%.2fms",
                                 result.reason.c_str(), static_cast<int>(result.stale),
                                 be::stale_name(result.stale), result.fused_count,
                                 result.fused_dropped, result.fused_merged, track_count,
                                 result.world_observation_count, frame_age_ms);
        }

        msg::WorldSnapshot w;
        w.stamp = m.stamp;  // 绝对时间透传（X-2）
        w.frame_id = "map"; // REP-105 世界系；装配根可 remap
        // 轨号契约：仓内唯一且单调递增，0–254 循环使用，255 保留表示无效。
        // 跟踪器（SnapshotTrack）暂未提供稳定 id，本壳按「单目标固定 id」实现：
        // 轨迹首次出现分配一个新号并整条轨迹复用；轨迹消失后再次出现视为新轨迹，
        // 换下一个号。TODO(backend): SnapshotTrack 带稳定 id 后改为透传。
        uint8_t track_id = 0;
        if (result.snapshot.tracks.empty()) {
            track_active_ = false;
        } else {
            if (!track_active_) {
                track_active_ = true;
                current_track_id_ = next_track_id_;
                next_track_id_ = static_cast<uint8_t>((next_track_id_ + 1U) % 255U);
            }
            track_id = current_track_id_;
        }
        // 单目标跟踪每帧至多 1 条轨迹，missed_frames 取跟踪器口径；无 tracked 时填 0。
        const uint16_t missed_frames = result.tracked.has_value()
                                           ? static_cast<uint16_t>(result.tracked->missed_frames)
                                           : static_cast<uint16_t>(0);
        for (const auto& t : result.snapshot.tracks) {
            msg::TrackedTarget tt;
            tt.id = track_id;    // 单目标固定 id（多目标需按轨迹映射，TODO）
            tt.target_class = 0; // 单目标均为 Armor
            tt.xyz_world = {float(t.xyz_world.x()), float(t.xyz_world.y()), float(t.xyz_world.z())};
            tt.velocity_world = {float(t.velocity_world.x()), float(t.velocity_world.y()),
                                 float(t.velocity_world.z())};
            tt.armor_id = t.armor_id;
            tt.confidence = float(t.confidence);
            // TODO(backend): 核心 SnapshotTrack 未提供轨迹时长，暂填 0（0 表示刚建立）。
            tt.age_s = 0.0F;
            tt.missed_frames = missed_frames; // 透传跟踪器连续未命中帧数
            tt.state = uint8_t(t.state);
            w.tracks.push_back(tt);
        }
        // 契约：WorldSnapshot.tracks 按 confidence 降序、同值按 id 升序。当前单目标
        // 至多 1 条轨迹，排序属契约对齐（不改变现有输出顺序）。
        std::sort(w.tracks.begin(), w.tracks.end(),
                  [](const msg::TrackedTarget& a, const msg::TrackedTarget& b) {
                      if (a.confidence != b.confidence) {
                          return a.confidence > b.confidence;
                      }
                      return a.id < b.id;
                  });
        pub_->publish(w);
    }

    /// 轨号分配状态：next 为待分配的下一个号（0–254 循环，255 保留）。
    std::uint8_t next_track_id_ = 0;
    std::uint8_t current_track_id_ = 0;
    bool track_active_ = false;
    std::unique_ptr<be::AimPipeline> pipeline_;
    rclcpp::Subscription<msg::ObservationArray>::SharedPtr sub_;
    rclcpp::Publisher<msg::WorldSnapshot>::SharedPtr pub_;
};

} // namespace diesel_vision_backend_ros

RCLCPP_COMPONENTS_REGISTER_NODE(diesel_vision_backend_ros::VisionBackendNode)
