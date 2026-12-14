#ifndef DIESEL_VISION_BACKEND_OBSERVATION_HPP
#define DIESEL_VISION_BACKEND_OBSERVATION_HPP

#include <cstdint>

#include <Eigen/Core>

namespace diesel_vision_backend {

/// 观测来源。与 diesel_interfaces 的 ObservationSource 数值一致（0 自车、1 友军共享），
/// I8 接入 ROS 包后本枚举删除，直接消费 interfaces 生成的消息。
enum class ObservationSource : std::uint8_t { OwnCamera = 0, AllyShared = 1 };

/// 目标类别。与 diesel_interfaces 的 TargetClass 数值一致。
enum class TargetClass : std::uint8_t {
    Armor = 0,
    EnergyMechanism = 1,
    Outpost = 2,
    Base = 3,
    Unknown = 4
};

/// 装甲板灯色。与前端 diesel_vision_frontend::ArmorColor 数值一致；
/// Unknown=红蓝不可靠，不得据此确认敌我。
enum class ArmorColor : std::uint8_t { Blue = 0, Red = 1, Unknown = 2 };

/// 前端检测前端输出的一帧观测（后端内部 POD）。
/// 检测类别、图像、PnP 都归 diesel_vision_frontend；后端只消费几何结果。
/// 字段语义与 diesel_interfaces/protocol/vision.yaml 的 Observation 一一对应；
/// 时间在后端内部用单调秒（stamp_s），跨进程时由 interfaces 的纳秒 stamp 适配。
struct Observation {
    double stamp_s = 0.0; ///< 采集时刻（与送入的 frame_stamp 同源，单调秒）
    TargetClass target_class = TargetClass::Armor; ///< 目标类别；非装甲板由融合层按策略过滤
    ObservationSource source = ObservationSource::OwnCamera; ///< 自车相机或友军共享
    Eigen::Vector3d xyz_camera = Eigen::Vector3d::Zero();    ///< 相机系平移，米
    Eigen::Vector3d normal_camera = Eigen::Vector3d::Zero(); ///< 相机系板面法向
    /// 局部装甲板号：-1 未知；0..3 已关联板号；其他值非法。
    /// 注意与 diesel_interfaces 的 Observation.msg 口径差异：msg 注释写「0–2」，
    /// 但 RM 车体为 4 块板（0..3），本仓与前端 C++ 均按 0..3 实现；
    /// 协议注释需在 interfaces 下次版本变更时对齐（不影响线上数值，仅文档）。
    int armor_id = -1;
    bool normal_valid = false;       ///< PnP 多解或退化时法向不可用，只保留位置
    double reprojection_error = 0.0; ///< 前端重投影误差，像素
    double confidence = 0.0;         ///< 检测置信度 0..1
    /// 目标类别（0 哨兵 / 1 步兵 / 2 重装 / -1 未知）。与 armor_id（局部板号）分离：
    /// 前端只认得兵种时填这里，板号留给跟踪器按几何推断。
    int target_type = -1;
    ArmorColor armor_color = ArmorColor::Unknown; ///< 灯色（前端传入）；Unknown 不确认敌我
    /// 位置是否可用（PnP 成功、平移三分量有限、深度 > 0）。
    /// 与 normal_valid 是两层独立口径，互不推导：pose_valid=true 且 normal_valid=false
    /// 表示「知道在哪但不知道朝哪」（PnP 镜像歧义等法向退化），下游应按
    /// 「位置可用、朝向不可信」降级使用，不得因为 normal_valid=false 连位置一起丢。
    /// 默认 **false**：适配层漏填时必须按「位置不可用」处理，不能默认可信。
    /// （前端 C++ 侧同样默认 false，两侧口径一致。）
    bool pose_valid = false;
};

} // namespace diesel_vision_backend

#endif
