// 视觉后端 ROS2 薄壳（可选）：订阅 VisionObservationArray，调 AimPipeline，
// 发布 VisionTargetArray 给决策。算法核心仍是纯 C++，不依赖 ROS。
// vehicle=sentry 时额外订阅并消费 autonomy/intent；infantry/heavy 只消费观测。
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
#include <algorithm>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace be = diesel_vision_backend;

namespace diesel_vision_backend_ros {
namespace msg = diesel_ros_interfaces_onboard::msg;

namespace {

int target_type_from_wire(std::uint8_t value) {
    switch (value) {
    case msg::VisionObservation::TARGET_TYPE_SENTRY:
        return 0;
    case msg::VisionObservation::TARGET_TYPE_INFANTRY:
        return 1;
    case msg::VisionObservation::TARGET_TYPE_HEAVY:
        return 2;
    default:
        return -1;
    }
}

std::uint8_t target_type_to_wire(int value) {
    switch (value) {
    case 0:
        return msg::VisionTarget::TARGET_TYPE_SENTRY;
    case 1:
        return msg::VisionTarget::TARGET_TYPE_INFANTRY;
    case 2:
        return msg::VisionTarget::TARGET_TYPE_HEAVY;
    default:
        return msg::VisionTarget::TARGET_TYPE_UNKNOWN;
    }
}

be::ArmorColor armor_color_from_wire(std::uint8_t value) {
    switch (value) {
    case msg::VisionObservation::ARMOR_COLOR_RED:
        return be::ArmorColor::Red;
    case msg::VisionObservation::ARMOR_COLOR_BLUE:
        return be::ArmorColor::Blue;
    default:
        return be::ArmorColor::Unknown;
    }
}

std::uint8_t armor_color_to_wire(be::ArmorColor value) {
    switch (value) {
    case be::ArmorColor::Red:
        return msg::VisionTarget::ARMOR_COLOR_RED;
    case be::ArmorColor::Blue:
        return msg::VisionTarget::ARMOR_COLOR_BLUE;
    default:
        return msg::VisionTarget::ARMOR_COLOR_UNKNOWN;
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
        vehicle_ = declare_parameter<std::string>("vehicle", "sentry");
        if (vehicle_ != "sentry" && vehicle_ != "infantry" && vehicle_ != "heavy") {
            RCLCPP_ERROR(get_logger(), "unsupported vehicle '%s'", vehicle_.c_str());
            throw std::runtime_error("vehicle must be sentry/infantry/heavy");
        }
        sentry_ = vehicle_ == "sentry";
        // 手眼外参由装配根注入；壳默认单位阵，仅用于打通链路。
        be::HandEyeCalibration handeye;
        be::AimPipelineConfig cfg;
        cfg.backend = be::AimBackend::TrackerEkf;
        cfg.tracker = be::runtime_tracker_config(0.092, 0.25);
        pipeline_ = std::make_unique<be::AimPipeline>(handeye, cfg);
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        sub_ = create_subscription<msg::VisionObservationArray>(
            "vision/observations", rclcpp::SensorDataQoS(),
            [this](msg::VisionObservationArray::SharedPtr m) { on_obs(*m); });
        pub_ =
            create_publisher<msg::VisionTargetArray>("vision/targets", rclcpp::QoS(10).reliable());
        // 只有哨兵订阅决策意图；步兵/重装只消费 vision/observations。
        if (sentry_) {
            intent_sub_ = create_subscription<msg::AutonomyIntent>(
                "autonomy/intent", rclcpp::QoS(10).reliable(),
                [this](msg::AutonomyIntent::SharedPtr m) { on_intent(*m); });
        }
        RCLCPP_INFO(get_logger(), "vision_backend shell up: vehicle=%s intent=%s", vehicle_.c_str(),
                    sentry_ ? "on" : "off");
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

        // 当前薄壳的 handeye/attitude 是单位值，AimPipeline 的 world 实际等于输入
        // 原观测坐标系（前端为 camera_optical_frame）。用 TF map <- source_frame
        // 把目标位置/速度转成真正的 map 坐标；拿不到变换时发布空目标，绝不伪造 map。
        const std::string source_frame =
            m.header.frame_id.empty() ? "camera_optical_frame" : m.header.frame_id;
        geometry_msgs::msg::TransformStamped map_from_source;
        try {
            map_from_source =
                tf_buffer_->lookupTransform("map", source_frame, rclcpp::Time(m.header.stamp),
                                            rclcpp::Duration::from_nanoseconds(0));
        } catch (const tf2::TransformException& ex) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "map transform unavailable for %s: %s", source_frame.c_str(),
                                 ex.what());
            msg::VisionTargetArray empty;
            empty.header.stamp = m.header.stamp;
            empty.header.frame_id = "map";
            pub_->publish(empty);
            return;
        }
        const auto& transform = map_from_source.transform;
        Eigen::Quaterniond map_from_source_rotation(transform.rotation.w, transform.rotation.x,
                                                    transform.rotation.y, transform.rotation.z);
        if (!map_from_source_rotation.coeffs().allFinite() ||
            map_from_source_rotation.norm() < 1e-6) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "invalid map transform for %s",
                                 source_frame.c_str());
            msg::VisionTargetArray empty;
            empty.header.stamp = m.header.stamp;
            empty.header.frame_id = "map";
            pub_->publish(empty);
            return;
        }
        map_from_source_rotation.normalize();
        const Eigen::Vector3d map_from_source_translation(
            transform.translation.x, transform.translation.y, transform.translation.z);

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
            const Eigen::Vector3d position_map =
                map_from_source_rotation * t.xyz_world + map_from_source_translation;
            const Eigen::Vector3d velocity_map = map_from_source_rotation * t.velocity_world;
            target.position.x = finite_or_nan(position_map.x());
            target.position.y = finite_or_nan(position_map.y());
            target.position.z = finite_or_nan(position_map.z());
            target.velocity.x = finite_or_nan(velocity_map.x());
            target.velocity.y = finite_or_nan(velocity_map.y());
            target.velocity.z = finite_or_nan(velocity_map.z());
            target.confidence = static_cast<float>(t.confidence);
            target.track_state = static_cast<std::uint8_t>(t.state);
            out.targets.push_back(target);
        }
        // 哨兵消费决策给出的 preferred_target_id；未指定(0)时保留全部目标。
        // 单目标跟踪器下最多只有一条，但这里按契约实现，后续多目标时直接生效。
        if (sentry_ && policy_.valid &&
            policy_.preferred_target_id != msg::AutonomyIntent::TARGET_ID_UNSPECIFIED) {
            out.targets.erase(std::remove_if(out.targets.begin(), out.targets.end(),
                                             [this](const msg::VisionTarget& target) {
                                                 return target.track_id !=
                                                        policy_.preferred_target_id;
                                             }),
                              out.targets.end());
        }
        pub_->publish(out);
    }

    std::string vehicle_;
    bool sentry_ = false;
    IntentPolicy policy_;
    std::unique_ptr<be::AimPipeline> pipeline_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Subscription<msg::VisionObservationArray>::SharedPtr sub_;
    rclcpp::Subscription<msg::AutonomyIntent>::SharedPtr intent_sub_;
    rclcpp::Publisher<msg::VisionTargetArray>::SharedPtr pub_;
};

} // namespace diesel_vision_backend_ros

RCLCPP_COMPONENTS_REGISTER_NODE(diesel_vision_backend_ros::VisionBackendNode)
