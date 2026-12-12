// 哨兵视觉 ROS2 壳（适配层）—— 薄壳，算法核心仍是纯 C++ 后端（设计 §7.5 去
// ROS）。 职责：订阅前端 ObservationArray → 调后端 AimPipeline → 发布
// WorldSnapshot 给决策/导航。 本壳不做检测/PnP（那是前端），只做「协议消息 ↔
// 后端 POD」翻译与 ROS 收发。
//
// 关键口径（审计整改）：
//  X-2 时间戳：WorldSnapshot.stamp 用绝对时间（ROS time），不再用后端单调秒。
//      做法：管线 now 与观测 stamp 都用绝对 ROS
//      时间，新鲜度差值仍正确，输出即绝对时间。
//  X-6 id/class：TrackedTarget.id 暂由壳单调分配、target_class 暂填 Armor；
//      后端 SnapshotTrack 尚未提供稳定轨号/类别，待后端补齐后改为透传。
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
#include <memory>
#include <vector>

namespace be = diesel_vision_backend;

namespace diesel_vision_backend_ros {
namespace msg = diesel_interfaces::msg;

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
            b.target_type = o.target_class; // 壳暂以类别代兵种；前端兵种字段待契约细化
            b.xyz_camera = Eigen::Vector3d(o.xyz_camera[0], o.xyz_camera[1], o.xyz_camera[2]);
            b.normal_camera =
                Eigen::Vector3d(o.normal_camera[0], o.normal_camera[1], o.normal_camera[2]);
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

        msg::WorldSnapshot w;
        w.stamp = m.stamp;  // 绝对时间透传（X-2）
        w.frame_id = "map"; // REP-105 世界系；装配根可 remap
        uint8_t id = 0;
        for (const auto& t : result.snapshot.tracks) {
            msg::TrackedTarget tt;
            tt.id = id++;        //  provisional：壳单调分配轨号，待后端提供稳定 id
            tt.target_class = 0; // provisional：Armor，待后端 SnapshotTrack 带类别
            tt.xyz_world = {float(t.xyz_world.x()), float(t.xyz_world.y()), float(t.xyz_world.z())};
            tt.velocity_world = {float(t.velocity_world.x()), float(t.velocity_world.y()),
                                 float(t.velocity_world.z())};
            tt.armor_id = t.armor_id;
            tt.confidence = float(t.confidence);
            tt.age_s = 0.0F;      // provisional：待后端提供轨迹时长
            tt.missed_frames = 0; // provisional：待后端提供连续丢帧数
            tt.state = uint8_t(t.state);
            w.tracks.push_back(tt);
        }
        pub_->publish(w);
    }

    std::unique_ptr<be::AimPipeline> pipeline_;
    rclcpp::Subscription<msg::ObservationArray>::SharedPtr sub_;
    rclcpp::Publisher<msg::WorldSnapshot>::SharedPtr pub_;
};

} // namespace diesel_vision_backend_ros

RCLCPP_COMPONENTS_REGISTER_NODE(diesel_vision_backend_ros::VisionBackendNode)
