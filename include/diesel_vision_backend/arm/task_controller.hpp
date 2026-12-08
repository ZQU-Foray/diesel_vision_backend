#pragma once

#include "diesel_vision_backend/arm/level_arm.hpp"
#include <cstdint>
#include <optional>
#include <string>

namespace diesel_vision_backend::arm {
/// 这是任务阶段，不是电机使能状态；Arrived只代表轨迹到位，不代表抓住。
enum class TaskState {
    WaitingTarget,
    WaitingPlan,
    Executing,
    Stopping,
    WaitingRecoveryPlan,
    Recovering,
    WaitingOperator,
    Arrived,
    Fault
};
enum class TaskAction { None, PlanTarget, ExecutePlan, RequestStop, PlanRecovery };
enum class PlanReply { None, Ready, Rejected };
enum class RunReply { None, Arrived, Failed };

struct TaskConfig {
    double feedback_max_age_s = 0;
    double target_max_age_s = 0;
    double observe_timeout_s = 0;
    double plan_timeout_s = 0;
    double run_timeout_s = 0;
    double stop_timeout_s = 0;
    double stopped_settle_s = 0;
    unsigned max_recoveries = 0;
    std::optional<LevelArmAngles> observe_pose; ///< 几何角rad，默认无观察位；不是编码器回零。
};

/// 调用方先完成坐标/质量检查；本模块不根据一张图的置信度放行。
struct TaskInput {
    double now_s = 0;
    bool feedback_valid = false;
    double feedback_stamp_s = 0;
    bool stationary = false; ///< 由真实速度反馈/阈值判定，不由目标角推断。
    bool hardware_fault = false;
    std::optional<double> target_stamp_s; ///< 仅完整、有效、同一时钟域的基座目标观测。
    bool cancel = false;
    bool vision_lost = false; ///< 显式异常事件；没新图不等于已判断丢失。
    bool retry = false;       ///< 操作手允许重新观察；不清除Fault。
    bool recover = false; ///< 明确请求回已配置观察位，不是看不见即自动回。
    std::uint64_t reply_id = 0;
    PlanReply plan_reply = PlanReply::None;
    bool plan_start_matches_feedback = false; ///< 执行适配层复核计划起点与当前关节反馈一致。
    RunReply run_reply = RunReply::None;
};

struct TaskDecision {
    TaskState state = TaskState::WaitingTarget;
    TaskAction action = TaskAction::None;
    std::uint64_t request_id = 0;
    std::optional<double> target_stamp_s; ///< PlanTarget绑定这一帧，不能偷换成旧目标。
    std::optional<LevelArmAngles> observe_pose;
    std::string reason;
};

/// 纯任务决策，无设备副作用。Ready回复必须来自针对同一请求的完整受检轨迹。
/// 停止请求可重复返回，执行适配层须幂等处理；Fault锁存，需要排错后新建实例。
/// 命令字段是单次事件，不是持续按住的电平；持续速度反馈仍须每步提供。
class ArmTaskController {
  public:
    explicit ArmTaskController(TaskConfig config);
    TaskDecision step(const TaskInput& input);

  private:
    TaskDecision result(TaskAction action, const std::string& reason) const;
    void enter(TaskState state, double now);
    TaskDecision recovery(double now);
    TaskConfig config_;
    TaskState state_ = TaskState::WaitingTarget;
    std::uint64_t request_id_ = 0;
    std::optional<double> target_stamp_;
    std::optional<double> last_now_, last_feedback_, stopped_since_;
    double entered_s_ = 0, observation_epoch_s_ = 0;
    unsigned recoveries_ = 0;
    bool recover_after_stop_ = false;
    bool require_new_observation_ = false;
};
} // namespace diesel_vision_backend::arm
