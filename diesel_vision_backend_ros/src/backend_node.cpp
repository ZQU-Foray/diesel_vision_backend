// 视觉后端 ROS2 薄壳（可选）：订阅 VisionObservationArray，调 AimPipeline，
// 发布 VisionTargetArray 给决策。算法核心仍是纯 C++，不依赖 ROS。
// vehicle=sentry 且接口包提供 AutonomyIntent 时额外订阅并消费 autonomy/intent；
// infantry/heavy 只消费观测。
//
// 契约：#21 最终定稿。
// - 话题 vision/observations（SensorDataQoS）→ 内部 Observation（目标场）
// - 话题 vision/targets（QoS(10) reliable, VOLATILE）→ VisionTargetArray
// - ROS 枚举 fail-closed: target_type 0 UNKNOWN/1 SENTRY/2 INFANTRY/3 HEAVY；
//   armor_color 0 UNKNOWN/1 RED/2 BLUE；track_state 保持 0/1/2/3。
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "diesel_vision_backend/armor/aim_pipeline.hpp"
#include "diesel_vision_backend/armor/intent_policy.hpp"
#include "diesel_vision_backend/armor/observation.hpp"
#include "diesel_vision_backend/armor/world_snapshot.hpp"

#ifdef DIESEL_VISION_HAS_AUTONOMY_INTENT
#include "diesel_ros_interfaces_onboard/msg/autonomy_intent.hpp"
#endif
#include "diesel_ros_interfaces_onboard/msg/vision_observation.hpp"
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
    if (value == msg::VisionObservation::TARGET_CLASS_ARMOR)
        return be::TargetClass::Armor;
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

        // 参数默认值保持原壳的初始标定/台架值；换车、换相机或重标定后由
        // 装配根通过 ROS 参数覆盖，不在代码里改常量。
        const double tracker_radius_m = declare_parameter<double>("tracker_radius_m", 0.092);
        const double tracker_association_gate_m =
            declare_parameter<double>("tracker_association_gate_m", 0.25);
        const auto handeye_rotation_param = declare_parameter<std::vector<double>>(
            "handeye_rotation", {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0});
        const auto handeye_translation_param =
            declare_parameter<std::vector<double>>("handeye_translation_m", {0.0, 0.0, 0.0});
        const double max_frame_age_s = declare_parameter<double>("freshness_max_frame_age_s", 0.06);
        const double max_attitude_gap_s =
            declare_parameter<double>("freshness_max_attitude_gap_s", 0.03);
        const double max_command_age_s =
            declare_parameter<double>("freshness_max_command_age_s", 0.055);
        const double attitude_time_offset_s =
            declare_parameter<double>("freshness_attitude_time_offset_s", 0.0);
        const double max_attitude_receive_age_ms =
            declare_parameter<double>("freshness_max_attitude_receive_age_ms", 100.0);
        output_source_frame_ = declare_parameter<std::string>("output_source_frame", "");
        const auto attitude_param = declare_parameter<std::vector<double>>(
            "gimbal_to_world_quaternion_wxyz", {1.0, 0.0, 0.0, 0.0});
        field_center_x_m_ = declare_parameter<double>("field_center_x_m", 0.0);
        field_center_y_m_ = declare_parameter<double>("field_center_y_m", 0.0);
        autonomy_intent_timeout_s_ = declare_parameter<double>("autonomy_intent_timeout_s", 0.5);
        tf_lookup_timeout_ms_ = declare_parameter<double>("tf_lookup_timeout_ms", 30.0);
        robot_base_frame_ = declare_parameter<std::string>("robot_base_frame", "base_link");

        if (handeye_rotation_param.size() != 9 || handeye_translation_param.size() != 3) {
            throw std::runtime_error(
                "handeye_rotation needs 9 values; handeye_translation_m needs 3");
        }
        Eigen::Matrix3d handeye_rotation;
        for (int i = 0; i < 9; ++i)
            handeye_rotation(i / 3, i % 3) = handeye_rotation_param[static_cast<std::size_t>(i)];
        Eigen::Vector3d handeye_translation(handeye_translation_param[0],
                                            handeye_translation_param[1],
                                            handeye_translation_param[2]);
        if (attitude_param.size() != 4 || !std::isfinite(field_center_x_m_) ||
            !std::isfinite(field_center_y_m_) || !std::isfinite(autonomy_intent_timeout_s_) ||
            autonomy_intent_timeout_s_ <= 0.0 || !std::isfinite(tf_lookup_timeout_ms_) ||
            tf_lookup_timeout_ms_ <= 0.0) {
            throw std::runtime_error(
                "attitude/field center/intent timeout/TF timeout parameters invalid");
        }
        attitude_ = Eigen::Quaterniond(attitude_param[0], attitude_param[1], attitude_param[2],
                                       attitude_param[3]);
        if (!attitude_.coeffs().allFinite() || attitude_.norm() < 1e-6)
            throw std::runtime_error("invalid gimbal_to_world_quaternion_wxyz");
        attitude_.normalize();
        const bool handeye_is_identity =
            handeye_rotation.isApprox(Eigen::Matrix3d::Identity(), 1e-6) &&
            handeye_translation.isZero(1e-9);
        if ((!handeye_is_identity || !attitude_.isApprox(Eigen::Quaterniond::Identity(), 1e-6)) &&
            output_source_frame_.empty()) {
            throw std::runtime_error(
                "output_source_frame must be set when handeye or attitude is not identity");
        }
        if (!handeye_rotation.allFinite() || !handeye_translation.allFinite() ||
            !(handeye_rotation.transpose() * handeye_rotation)
                 .isApprox(Eigen::Matrix3d::Identity(), 1e-2) ||
            std::abs(handeye_rotation.determinant() - 1.0) > 1e-2) {
            throw std::runtime_error("handeye_rotation must be a proper rotation matrix");
        }
        if (!std::isfinite(max_frame_age_s) || max_frame_age_s <= 0.0 ||
            !std::isfinite(max_attitude_gap_s) || max_attitude_gap_s <= 0.0 ||
            !std::isfinite(max_command_age_s) || max_command_age_s <= 0.0 ||
            !std::isfinite(max_attitude_receive_age_ms) || max_attitude_receive_age_ms <= 0.0 ||
            !be::valid_attitude_offset(attitude_time_offset_s) ||
            max_command_age_s > max_frame_age_s) {
            throw std::runtime_error("invalid freshness parameters");
        }
        be::HandEyeCalibration handeye;
        handeye.rotation = handeye_rotation;
        handeye.translation_m = handeye_translation;
        be::AimPipelineConfig cfg;
        cfg.backend = be::AimBackend::TrackerEkf;
        cfg.tracker = be::runtime_tracker_config(tracker_radius_m, tracker_association_gate_m);
        cfg.freshness.max_frame_age_s = max_frame_age_s;
        cfg.freshness.max_attitude_gap_s = max_attitude_gap_s;
        cfg.freshness.max_command_age_s = max_command_age_s;
        cfg.freshness.attitude_time_offset_s = attitude_time_offset_s;
        cfg.freshness.max_attitude_receive_age_ms = max_attitude_receive_age_ms;
        pipeline_ = std::make_unique<be::AimPipeline>(handeye, cfg);
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        sub_ = create_subscription<msg::VisionObservationArray>(
            "vision/observations", rclcpp::SensorDataQoS(),
            [this](msg::VisionObservationArray::SharedPtr m) { on_obs(*m); });
        pub_ =
            create_publisher<msg::VisionTargetArray>("vision/targets", rclcpp::QoS(10).reliable());
        // 只有哨兵订阅决策意图；步兵/重装只消费 vision/observations。
#ifdef DIESEL_VISION_HAS_AUTONOMY_INTENT
        if (sentry_) {
            intent_sub_ = create_subscription<msg::AutonomyIntent>(
                "autonomy/intent", rclcpp::QoS(10).reliable(),
                [this](msg::AutonomyIntent::SharedPtr m) { on_intent(*m); });
        }
        const char* intent_state = sentry_ ? "on" : "off";
#else
        const char* intent_state = "unavailable";
#endif
        RCLCPP_INFO(get_logger(),
                    "vision_backend shell up: vehicle=%s intent=%s radius=%.4fm gate=%.3fm",
                    vehicle_.c_str(), intent_state, tracker_radius_m, tracker_association_gate_m);
        RCLCPP_INFO(
            get_logger(),
            "freshness frame=%.3fs gap=%.3fs cmd=%.3fs offset=%.4fs recv=%.1fms "
            "handeye=%s attitude=%s output_source_frame=%s",
            max_frame_age_s, max_attitude_gap_s, max_command_age_s, attitude_time_offset_s,
            max_attitude_receive_age_ms,
            handeye_rotation.isApprox(Eigen::Matrix3d::Identity(), 1e-6) &&
                    handeye_translation.isZero(1e-9)
                ? "identity"
                : "configured",
            attitude_.isApprox(Eigen::Quaterniond::Identity(), 1e-6) ? "identity" : "configured",
            output_source_frame_.empty() ? "(observation header)" : output_source_frame_.c_str());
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

#ifdef DIESEL_VISION_HAS_AUTONOMY_INTENT
    void on_intent(const msg::AutonomyIntent& m) {
        const double stamp_s = rclcpp::Time(m.header.stamp).seconds();
        if (!std::isfinite(stamp_s)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "ignore autonomy intent with non-finite stamp");
            return;
        }
        if (policy_.valid && stamp_s < policy_.stamp_s) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "ignore out-of-order autonomy intent");
            return;
        }
        policy_.stamp_s = stamp_s;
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
#endif

    void on_obs(const msg::VisionObservationArray& m) {
        if (m.source > 1) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "invalid observation source=%u",
                                 static_cast<unsigned>(m.source));
            return;
        }
        const double frame_stamp = rclcpp::Time(m.header.stamp).seconds();
        const double now = this->now().seconds();
        if (sentry_ && policy_.valid &&
            be::intent_expired(policy_.stamp_s, now, autonomy_intent_timeout_s_)) {
            policy_ = IntentPolicy{};
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "autonomy intent expired; fall back to no preference");
        }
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
        const std::vector<be::AttitudeSample> history{{frame_stamp - 0.005, attitude_},
                                                      {frame_stamp + 0.005, attitude_}};
        const auto result =
            pipeline_->process_observations(observations, frame_stamp, now, history);

        // AimPipeline 的 world 输出帧取决于配置的手眼外参和姿态：默认两者都是
        // 单位值时等于输入观测帧；配置非单位手眼/姿态时，用 output_source_frame
        // 指定对应的 TF 源帧。
        // 这里用 TF map <- source_frame 把目标位置/速度转成真正的 map 坐标；
        // 拿不到变换时不发消息（TF 不可用不等于「没有目标」），绝不伪造 map。
        const std::string source_frame =
            !output_source_frame_.empty()
                ? output_source_frame_
                : (m.header.frame_id.empty() ? "camera_optical_frame" : m.header.frame_id);
        geometry_msgs::msg::TransformStamped map_from_source;
        try {
            map_from_source = tf_buffer_->lookupTransform(
                "map", source_frame, rclcpp::Time(m.header.stamp),
                rclcpp::Duration::from_seconds(tf_lookup_timeout_ms_ / 1000.0));
        } catch (const tf2::TransformException& ex) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "map transform unavailable for %s: %s", source_frame.c_str(),
                                 ex.what());
            // TF 不可用不等于「没有目标」：不发消息，避免和空目标的契约语义混淆。
            return;
        }
        const auto& transform = map_from_source.transform;
        Eigen::Quaterniond map_from_source_rotation(transform.rotation.w, transform.rotation.x,
                                                    transform.rotation.y, transform.rotation.z);
        if (!map_from_source_rotation.coeffs().allFinite() ||
            map_from_source_rotation.norm() < 1e-6) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "invalid map transform for %s",
                                 source_frame.c_str());
            return;
        }
        map_from_source_rotation.normalize();
        const Eigen::Vector3d map_from_source_translation(
            transform.translation.x, transform.translation.y, transform.translation.z);
        // AIM_PREFER_NEAREST 应为车体中心而不是相机/云台原点；只有该策略生效时
        // 才查地图中的 robot_base_frame，查不到才回退到观测源帧原点。
        Eigen::Vector3d nearest_origin = map_from_source_translation;
#ifdef DIESEL_VISION_HAS_AUTONOMY_INTENT
        if (sentry_ && policy_.valid &&
            policy_.aim_policy == msg::AutonomyIntent::AIM_PREFER_NEAREST &&
            !robot_base_frame_.empty()) {
            try {
                const auto map_from_base = tf_buffer_->lookupTransform(
                    "map", robot_base_frame_, rclcpp::Time(m.header.stamp),
                    rclcpp::Duration::from_seconds(tf_lookup_timeout_ms_ / 1000.0));
                nearest_origin = Eigen::Vector3d(map_from_base.transform.translation.x,
                                                 map_from_base.transform.translation.y,
                                                 map_from_base.transform.translation.z);
            } catch (const tf2::TransformException& ex) {
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 2000,
                    "robot base frame %s unavailable: %s; using observation origin",
                    robot_base_frame_.c_str(), ex.what());
            }
        }
#endif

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
        // 哨兵消费决策给出的 aim_policy 目标偏好和 preferred_target_id。
        // 当前单目标跟踪器下大多数偏好排序不会改变数量，但代码路径已按契约接通，
        // 后续多目标时直接生效；AIM_NONE 立即清空目标。
#ifdef DIESEL_VISION_HAS_AUTONOMY_INTENT
        if (sentry_ && policy_.valid) {
            auto distance_sq = [](const msg::VisionTarget& target, double x, double y) {
                if (!std::isfinite(target.position.x) || !std::isfinite(target.position.y))
                    return std::numeric_limits<double>::infinity();
                const double dx = target.position.x - x;
                const double dy = target.position.y - y;
                return dx * dx + dy * dy;
            };
            switch (policy_.aim_policy) {
            case msg::AutonomyIntent::AIM_NONE:
                out.targets.clear();
                break;
            case msg::AutonomyIntent::AIM_PREFER_HEAVY_42MM:
                std::stable_sort(out.targets.begin(), out.targets.end(),
                                 [](const msg::VisionTarget& a, const msg::VisionTarget& b) {
                                     return (a.target_type ==
                                             msg::VisionTarget::TARGET_TYPE_HEAVY) >
                                            (b.target_type == msg::VisionTarget::TARGET_TYPE_HEAVY);
                                 });
                break;
            case msg::AutonomyIntent::AIM_PREFER_NEAREST:
                std::stable_sort(out.targets.begin(), out.targets.end(),
                                 [&](const msg::VisionTarget& a, const msg::VisionTarget& b) {
                                     return distance_sq(a, nearest_origin.x(), nearest_origin.y()) <
                                            distance_sq(b, nearest_origin.x(), nearest_origin.y());
                                 });
                break;
            case msg::AutonomyIntent::AIM_PREFER_ZONE_INTRUDER:
                std::stable_sort(out.targets.begin(), out.targets.end(),
                                 [&](const msg::VisionTarget& a, const msg::VisionTarget& b) {
                                     return distance_sq(a, field_center_x_m_, field_center_y_m_) <
                                            distance_sq(b, field_center_x_m_, field_center_y_m_);
                                 });
                break;
            default:
                break;
            }
        }
        // preferred_target_id 非 0 时只发布指定轨迹；0 表示不指定目标。
        if (sentry_ && policy_.valid &&
            policy_.preferred_target_id != msg::AutonomyIntent::TARGET_ID_UNSPECIFIED) {
            out.targets.erase(std::remove_if(out.targets.begin(), out.targets.end(),
                                             [this](const msg::VisionTarget& target) {
                                                 return target.track_id !=
                                                        policy_.preferred_target_id;
                                             }),
                              out.targets.end());
        }
#endif
        pub_->publish(out);
    }

    std::string vehicle_;
    bool sentry_ = false;
    std::string output_source_frame_;
    Eigen::Quaterniond attitude_ = Eigen::Quaterniond::Identity();
    double field_center_x_m_ = 0.0;
    double field_center_y_m_ = 0.0;
    double autonomy_intent_timeout_s_ = 0.5;
    double tf_lookup_timeout_ms_ = 30.0;
    std::string robot_base_frame_ = "base_link";
    IntentPolicy policy_;
    std::unique_ptr<be::AimPipeline> pipeline_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Subscription<msg::VisionObservationArray>::SharedPtr sub_;
#ifdef DIESEL_VISION_HAS_AUTONOMY_INTENT
    rclcpp::Subscription<msg::AutonomyIntent>::SharedPtr intent_sub_;
#endif
    rclcpp::Publisher<msg::VisionTargetArray>::SharedPtr pub_;
};

} // namespace diesel_vision_backend_ros

RCLCPP_COMPONENTS_REGISTER_NODE(diesel_vision_backend_ros::VisionBackendNode)
