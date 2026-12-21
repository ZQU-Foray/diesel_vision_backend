// 哨兵视觉后端 ROS2 薄壳（可选）：订阅 VisionObservationArray，调 AimPipeline，
// 发布 VisionTargetArray 给决策。算法核心仍是纯 C++，不依赖 ROS。
//
// 契约：#21 最终定稿。
// - 话题 vision/observations（SensorDataQoS）→ 内部 Observation（目标场）
// - 话题 vision/targets（QoS(10) reliable, VOLATILE）→ VisionTargetArray
// - ROS 枚举 fail-closed: target_type 0 UNKNOWN/1 SENTRY/2 INFANTRY/3 HEAVY；
//   armor_color 0 UNKNOWN/1 RED/2 BLUE；track_state 保持 0/1/2/3。
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "diesel_vision_backend/armor/aim_pipeline.hpp"
#include "diesel_vision_backend/armor/observation.hpp"
#include "diesel_vision_backend/armor/world_snapshot.hpp"

#include "diesel_ros_interfaces_onboard/msg/autonomy_intent.hpp"
#include "diesel_ros_interfaces_onboard/msg/vision_observation_array.hpp"
#include "diesel_ros_interfaces_onboard/msg/vision_target.hpp"
#include "diesel_ros_interfaces_onboard/msg/vision_target_array.hpp"

#include <Eigen/Geometry>

#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <vector>

namespace be = diesel_vision_backend;

namespace diesel_vision_backend_ros {
namespace msg = diesel_ros_interfaces_onboard::msg;

namespace {

int target_type_from_wire(std::uint8_t value) {
    switch (value) {
    case 1:
        return 0; // SENTRY
    case 2:
        return 1; // INFANTRY
    case 3:
        return 2; // HEAVY
    default:
        return -1; // UNKNOWN
    }
}

std::uint8_t target_type_to_wire(int value) {
    switch (value) {
    case 0:
        return 1;
    case 1:
        return 2;
    case 2:
        return 3;
    default:
        return 0;
    }
}

be::ArmorColor armor_color_from_wire(std::uint8_t value) {
    switch (value) {
    case 1:
        return be::ArmorColor::Red;
    case 2:
        return be::ArmorColor::Blue;
    default:
        return be::ArmorColor::Unknown;
    }
}

std::uint8_t armor_color_to_wire(be::ArmorColor value) {
    switch (value) {
    case be::ArmorColor::Red:
        return 1;
    case be::ArmorColor::Blue:
        return 2;
    default:
        return 0;
    }
}

be::TargetClass target_class_from_wire(std::uint8_t value) {
    if (value <= static_cast<std::uint8_t>(be::TargetClass::Unknown))
        return static_cast<be::TargetClass>(value);
    return be::TargetClass::Unknown;
}

double finite_or_nan(double value) {
    return std::isfinite(value) ? value : std::numeric_limits<double>::quiet_NaN();
}

} // namespace

class VisionBackendNode : public rclcpp::Node {
  public:
    explicit VisionBackendNode(const rclcpp::NodeOptions& options)
        : Node("vision_backend", options) {
        // 手眼外参由装配根注入；壳默认单位阵，仅用于打通链路。
        be::HandEyeCalibration handeye;
        be::AimPipelineConfig cfg;
        cfg.backend = be::AimBackend::TrackerEkf;
        cfg.tracker = be::runtime_tracker_config(0.092, 0.25);
        pipeline_ = std::make_unique<be::AimPipeline>(handeye, cfg);

        sub_ = create_subscription<msg::VisionObservationArray>(
            "vision/observations", rclcpp::SensorDataQoS(),
            [this](msg::VisionObservationArray::SharedPtr m) { on_obs(*m); });
        pub_ =
            create_publisher<msg::VisionTargetArray>("vision/targets", rclcpp::QoS(10).reliable());
        intent_sub_ = create_subscription<msg::AutonomyIntent>(
            "autonomy/intent", rclcpp::QoS(10).reliable(),
            [this](msg::AutonomyIntent::SharedPtr m) { on_intent(*m); });
        RCLCPP_INFO(get_logger(), "vision_backend shell up: observations -> targets");
    }

  private:
    struct IntentPolicy {
        bool valid = false;
        double stamp_s = 0.0;
        std::uint8_t aim_policy = 0;
        std::uint8_t fire_policy = 0;
        std::uint32_t preferred_target_id = 0;
        std::uint8_t hurt_armor_hint = 255;
    };

    void on_intent(const msg::AutonomyIntent& m) {
        // 意图是决策给出的高层偏好；视觉只记录下来，当前单目标/无火控链路暂不改变行为。
        policy_.stamp_s = rclcpp::Time(m.header.stamp).seconds();
        policy_.aim_policy = m.aim_policy;
        policy_.fire_policy = m.fire_policy;
        policy_.preferred_target_id = m.preferred_target_id;
        policy_.hurt_armor_hint = m.hurt_armor_hint;
        if (!policy_.valid) {
            RCLCPP_INFO(get_logger(), "autonomy intent: aim=%u fire=%u preferred=%u hurt=%u",
                        static_cast<unsigned>(policy_.aim_policy),
                        static_cast<unsigned>(policy_.fire_policy),
                        static_cast<unsigned>(policy_.preferred_target_id),
                        static_cast<unsigned>(policy_.hurt_armor_hint));
        }
        policy_.valid = true;
    }

    void on_obs(const msg::VisionObservationArray& m) {
        if (m.source > 1) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "invalid observation source=%u",
                                 static_cast<unsigned>(m.source));
            return;
        }
        const double frame_stamp = rclcpp::Time(m.header.stamp).seconds();
        const double now = this->now().seconds();
        const be::ObservationSource source =
            m.source == 1 ? be::ObservationSource::AllyShared : be::ObservationSource::OwnCamera;

        std::vector<be::Observation> observations;
        observations.reserve(m.observations.size());
        for (const auto& o : m.observations) {
            be::Observation b;
            b.stamp_s = frame_stamp;
            b.target_class = target_class_from_wire(o.target_class);
            b.source = source;
            b.xyz_camera = Eigen::Vector3d(o.xyz_camera.x, o.xyz_camera.y, o.xyz_camera.z);
            b.normal_camera =
                Eigen::Vector3d(o.normal_camera.x, o.normal_camera.y, o.normal_camera.z);
            b.armor_id = o.armor_id;
            b.normal_valid = o.normal_valid;
            b.pose_valid = o.pose_valid;
            b.confidence = o.confidence;
            b.reprojection_error = o.reprojection_error;
            b.target_type = target_type_from_wire(o.target_type);
            b.armor_color = armor_color_from_wire(o.armor_color);
            observations.push_back(b);
        }

        // 实车应由 IMU/云台反馈提供姿态时间线；当前壳先用单位四元数打通链路。
        const std::vector<be::AttitudeSample> history{
            {frame_stamp - 0.005, Eigen::Quaterniond::Identity()},
            {frame_stamp + 0.005, Eigen::Quaterniond::Identity()}};
        const auto result =
            pipeline_->process_observations(observations, frame_stamp, now, history);

        msg::VisionTargetArray out;
        out.header.stamp = m.header.stamp; // 源观测时间，不用发布时间刷新
        out.header.frame_id = "map";
        for (const auto& t : result.snapshot.tracks) {
            if (t.state == static_cast<int>(be::TrackerState::Lost))
                continue;
            msg::VisionTarget target;
            target.track_id = t.track_id;
            target.target_type = target_type_to_wire(t.target_type);
            target.armor_color = armor_color_to_wire(t.armor_color);
            target.position.x = finite_or_nan(t.xyz_world.x());
            target.position.y = finite_or_nan(t.xyz_world.y());
            target.position.z = finite_or_nan(t.xyz_world.z());
            target.velocity.x = finite_or_nan(t.velocity_world.x());
            target.velocity.y = finite_or_nan(t.velocity_world.y());
            target.velocity.z = finite_or_nan(t.velocity_world.z());
            target.confidence = static_cast<float>(t.confidence);
            target.track_state = static_cast<std::uint8_t>(t.state);
            out.targets.push_back(target);
        }
        pub_->publish(out);
    }

    IntentPolicy policy_;
    std::unique_ptr<be::AimPipeline> pipeline_;
    rclcpp::Subscription<msg::VisionObservationArray>::SharedPtr sub_;
    rclcpp::Subscription<msg::AutonomyIntent>::SharedPtr intent_sub_;
    rclcpp::Publisher<msg::VisionTargetArray>::SharedPtr pub_;
};

} // namespace diesel_vision_backend_ros

RCLCPP_COMPONENTS_REGISTER_NODE(diesel_vision_backend_ros::VisionBackendNode)
