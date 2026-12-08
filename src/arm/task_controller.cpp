#include "diesel_vision_backend/arm/task_controller.hpp"
#include <cmath>
#include <stdexcept>

namespace diesel_vision_backend::arm {
ArmTaskController::ArmTaskController(TaskConfig config) : config_(config) {
    for (double value : {config.feedback_max_age_s, config.target_max_age_s,
                         config.observe_timeout_s, config.plan_timeout_s, config.run_timeout_s,
                         config.stop_timeout_s, config.stopped_settle_s})
        if (!std::isfinite(value) || value <= 0)
            throw std::invalid_argument("task time limits must be finite and positive");
    if (config.observe_pose && (!std::isfinite(config.observe_pose->base_yaw) ||
                                !std::isfinite(config.observe_pose->upper_elevation) ||
                                !std::isfinite(config.observe_pose->forearm_elevation)))
        throw std::invalid_argument("observe pose must be finite");
}
void ArmTaskController::enter(TaskState state, double now) {
    state_ = state;
    entered_s_ = now;
    stopped_since_.reset();
}
TaskDecision ArmTaskController::result(TaskAction action, const std::string& reason) const {
    return {state_, action, request_id_, target_stamp_, config_.observe_pose, reason};
}
TaskDecision ArmTaskController::recovery(double now) {
    target_stamp_.reset();
    if (!config_.observe_pose || recoveries_ >= config_.max_recoveries) {
        enter(TaskState::WaitingOperator, now);
        return result(TaskAction::None, "observe_pose_missing_or_retry_limit");
    }
    ++recoveries_;
    ++request_id_;
    enter(TaskState::WaitingRecoveryPlan, now);
    return result(TaskAction::PlanRecovery, "plan_from_current_stopped_feedback");
}
TaskDecision ArmTaskController::step(const TaskInput& in) {
    if (state_ == TaskState::Fault)
        return result(TaskAction::RequestStop, "fault_latched");
    const bool feedback_bad = !in.feedback_valid || in.hardware_fault || !std::isfinite(in.now_s) ||
                              !std::isfinite(in.feedback_stamp_s) || in.now_s < 0 ||
                              in.feedback_stamp_s < 0 || in.feedback_stamp_s > in.now_s ||
                              in.now_s - in.feedback_stamp_s > config_.feedback_max_age_s ||
                              (last_now_ && in.now_s < *last_now_) ||
                              (last_feedback_ && in.feedback_stamp_s < *last_feedback_);
    if (feedback_bad) {
        state_ = TaskState::Fault;
        return result(TaskAction::RequestStop, "feedback_fault_or_time_invalid");
    }
    if (!last_now_) {
        entered_s_ = observation_epoch_s_ = in.now_s;
    }
    last_now_ = in.now_s;
    last_feedback_ = in.feedback_stamp_s;
    const double elapsed = in.now_s - entered_s_;
    const bool moving_task = state_ == TaskState::Executing || state_ == TaskState::Recovering;
    if (moving_task &&
        (in.cancel || in.vision_lost || in.recover || elapsed >= config_.run_timeout_s ||
         (in.reply_id == request_id_ && in.run_reply == RunReply::Failed))) {
        recover_after_stop_ = in.recover && !in.cancel;
        enter(TaskState::Stopping, in.now_s);
        return result(TaskAction::RequestStop, "stop_before_any_replanning");
    }
    if (state_ == TaskState::Stopping) {
        recover_after_stop_ = recover_after_stop_ || in.recover;
        if (in.cancel)
            recover_after_stop_ = false;
        if (elapsed >= config_.stop_timeout_s) {
            state_ = TaskState::Fault;
            return result(TaskAction::RequestStop, "stop_not_confirmed");
        }
        if (!in.stationary)
            stopped_since_.reset();
        else if (!stopped_since_)
            stopped_since_ = in.feedback_stamp_s;
        if (stopped_since_ && in.feedback_stamp_s - *stopped_since_ >= config_.stopped_settle_s) {
            if (recover_after_stop_)
                return recovery(in.now_s);
            enter(TaskState::WaitingOperator, in.now_s);
            return result(TaskAction::None, "stopped_wait_operator");
        }
        return result(TaskAction::RequestStop, "waiting_stopped_feedback");
    }
    if (moving_task) {
        if (in.reply_id == request_id_ && in.run_reply == RunReply::Arrived) {
            if (!in.stationary) {
                state_ = TaskState::Fault;
                return result(TaskAction::RequestStop, "arrival_without_stationary_feedback");
            }
            if (state_ == TaskState::Recovering) {
                observation_epoch_s_ = in.now_s;
                require_new_observation_ = true;
                target_stamp_.reset();
                enter(TaskState::WaitingTarget, in.now_s);
                return result(TaskAction::None, "observe_again_after_recovery");
            }
            enter(TaskState::Arrived, in.now_s);
            return result(TaskAction::None, "trajectory_arrived_not_grasp_confirmed");
        }
        return result(TaskAction::None, "execution_monitoring");
    }
    if (!in.stationary) {
        recover_after_stop_ = false;
        enter(TaskState::Stopping, in.now_s);
        return result(TaskAction::RequestStop, "unexpected_motion");
    }
    if (in.cancel) {
        enter(TaskState::WaitingOperator, in.now_s);
        return result(TaskAction::None, "operator_cancelled");
    }
    if (in.recover && state_ != TaskState::WaitingRecoveryPlan)
        return recovery(in.now_s);
    if (state_ == TaskState::WaitingPlan && in.vision_lost) {
        enter(TaskState::WaitingOperator, in.now_s);
        return result(TaskAction::None, "target_lost_before_execution");
    }
    if (state_ == TaskState::WaitingPlan || state_ == TaskState::WaitingRecoveryPlan) {
        if (elapsed >= config_.plan_timeout_s ||
            (in.reply_id == request_id_ && in.plan_reply == PlanReply::Rejected)) {
            enter(TaskState::WaitingOperator, in.now_s);
            return result(TaskAction::None, "plan_rejected_or_timed_out");
        }
        if (in.reply_id == request_id_ && in.plan_reply == PlanReply::Ready) {
            if (state_ == TaskState::WaitingPlan &&
                (!target_stamp_ || in.now_s - *target_stamp_ > config_.target_max_age_s)) {
                enter(TaskState::WaitingOperator, in.now_s);
                return result(TaskAction::None, "planned_target_expired");
            }
            if (!in.plan_start_matches_feedback) {
                enter(TaskState::WaitingOperator, in.now_s);
                return result(TaskAction::None, "plan_start_no_longer_matches_feedback");
            }
            enter(state_ == TaskState::WaitingPlan ? TaskState::Executing : TaskState::Recovering,
                  in.now_s);
            return result(TaskAction::ExecutePlan, "execute_matching_checked_plan");
        }
        return result(TaskAction::None, "waiting_matching_plan");
    }
    if (in.retry && (state_ == TaskState::WaitingOperator || state_ == TaskState::Arrived)) {
        recoveries_ = 0;
        target_stamp_.reset();
        observation_epoch_s_ = in.now_s;
        require_new_observation_ = true;
        enter(TaskState::WaitingTarget, in.now_s);
    }
    if (state_ != TaskState::WaitingTarget)
        return result(TaskAction::None, "waiting_operator");
    if (!in.vision_lost && in.target_stamp_s && std::isfinite(*in.target_stamp_s) &&
        (!require_new_observation_ || *in.target_stamp_s > observation_epoch_s_) &&
        *in.target_stamp_s >= observation_epoch_s_ && *in.target_stamp_s <= in.now_s &&
        in.now_s - *in.target_stamp_s <= config_.target_max_age_s) {
        target_stamp_ = in.target_stamp_s;
        ++request_id_;
        enter(TaskState::WaitingPlan, in.now_s);
        return result(TaskAction::PlanTarget, "plan_fresh_target");
    }
    if (in.now_s - entered_s_ >= config_.observe_timeout_s) {
        enter(TaskState::WaitingOperator, in.now_s);
        return result(TaskAction::None, "target_missing_wait_operator");
    }
    return result(TaskAction::None, "waiting_valid_target");
}
} // namespace diesel_vision_backend::arm
