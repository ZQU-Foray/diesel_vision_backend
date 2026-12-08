#include "diesel_vision_backend/arm/task_controller.hpp"
#include <gtest/gtest.h>
#include <limits>

using namespace diesel_vision_backend::arm;
namespace {
TaskConfig config() {
    // 仅单测用时间，不是实机推荐值。
    return {.2, 1., 2., 3., 5., 1., .1, 2, std::nullopt};
}
TaskInput input(double now) {
    TaskInput in;
    in.now_s = in.feedback_stamp_s = now;
    in.feedback_valid = in.stationary = true;
    return in;
}
std::uint64_t executing(ArmTaskController& controller, double now = 10) {
    auto in = input(now);
    in.target_stamp_s = now;
    const auto planned = controller.step(in);
    EXPECT_EQ(planned.action, TaskAction::PlanTarget);
    in = input(now + .01);
    in.reply_id = planned.request_id;
    in.plan_reply = PlanReply::Ready;
    in.plan_start_matches_feedback = true;
    EXPECT_EQ(controller.step(in).action, TaskAction::ExecutePlan);
    return planned.request_id;
}
} // namespace

TEST(ArmTaskController, RejectsUnconfiguredTimingAndInvalidObservePose) {
    EXPECT_THROW((void)ArmTaskController(TaskConfig{}), std::invalid_argument);
    auto c = config();
    c.observe_pose = LevelArmAngles{0, std::numeric_limits<double>::quiet_NaN(), 0};
    EXPECT_THROW((void)ArmTaskController(c), std::invalid_argument);
}
TEST(ArmTaskController, NoTargetWaitsThenNeedsOperatorWithoutAutomaticRecovery) {
    ArmTaskController controller(config());
    EXPECT_EQ(controller.step(input(10)).state, TaskState::WaitingTarget);
    auto decision = controller.step(input(12));
    EXPECT_EQ(decision.state, TaskState::WaitingOperator);
    EXPECT_EQ(decision.action, TaskAction::None);
}
TEST(ArmTaskController, NormalFlowArrivedDoesNotMeanGrasped) {
    ArmTaskController controller(config());
    auto id = executing(controller);
    auto in = input(10.5);
    in.reply_id = id;
    in.run_reply = RunReply::Arrived;
    const auto decision = controller.step(in);
    EXPECT_EQ(decision.state, TaskState::Arrived);
    EXPECT_EQ(decision.reason, "trajectory_arrived_not_grasp_confirmed");
}
TEST(ArmTaskController, IgnoresStaleOrUnrelatedPlannerResponses) {
    ArmTaskController controller(config());
    auto in = input(10);
    in.target_stamp_s = 10;
    auto id = controller.step(in).request_id;
    in = input(10.1);
    in.plan_reply = PlanReply::Ready;
    in.reply_id = id + 1;
    EXPECT_EQ(controller.step(in).action, TaskAction::None);
    in = input(10.2);
    in.cancel = true;
    controller.step(in);
    in = input(10.3);
    in.retry = true;
    controller.step(in);
    in = input(10.4);
    in.target_stamp_s = 10.4;
    EXPECT_GT(controller.step(in).request_id, id);
    in = input(10.5);
    in.reply_id = id;
    in.plan_reply = PlanReply::Ready;
    in.plan_start_matches_feedback = true;
    EXPECT_EQ(controller.step(in).state, TaskState::WaitingPlan);
}
TEST(ArmTaskController, RejectsExpiredFutureAndPreRetryObservations) {
    ArmTaskController controller(config());
    auto in = input(10);
    in.target_stamp_s = 9;
    EXPECT_EQ(controller.step(in).action, TaskAction::None);
    in = input(10.1);
    in.target_stamp_s = 11;
    EXPECT_EQ(controller.step(in).action, TaskAction::None);
    in.target_stamp_s = 10.1;
    in.vision_lost = true;
    EXPECT_EQ(controller.step(in).action, TaskAction::None);
}
TEST(ArmTaskController, PlanCannotExecuteWithExpiredOrLostTarget) {
    for (bool lost : {false, true}) {
        ArmTaskController controller(config());
        auto in = input(10);
        in.target_stamp_s = 10;
        const auto id = controller.step(in).request_id;
        in = input(lost ? 10.1 : 11.1);
        in.reply_id = id;
        in.plan_reply = PlanReply::Ready;
        in.vision_lost = lost;
        const auto decision = controller.step(in);
        EXPECT_EQ(decision.state, TaskState::WaitingOperator);
        EXPECT_EQ(decision.action, TaskAction::None);
    }
}
TEST(ArmTaskController, FeedbackFaultIsLatchedAndRetryCannotClearIt) {
    ArmTaskController controller(config());
    executing(controller);
    auto in = input(10.2);
    in.feedback_stamp_s = 9;
    EXPECT_EQ(controller.step(in).state, TaskState::Fault);
    in = input(10.3);
    in.retry = in.recover = true;
    const auto decision = controller.step(in);
    EXPECT_EQ(decision.state, TaskState::Fault);
    EXPECT_EQ(decision.action, TaskAction::RequestStop);
}
TEST(ArmTaskController, HardwareFaultFutureFeedbackAndBackwardTimeFailClosed) {
    for (int mode = 0; mode < 4; ++mode) {
        ArmTaskController controller(config());
        controller.step(input(10));
        auto in = input(10.1);
        if (mode == 0)
            in.hardware_fault = true;
        if (mode == 1)
            in.feedback_stamp_s = 11;
        if (mode == 2)
            in.now_s = in.feedback_stamp_s = 9;
        if (mode == 3)
            in.feedback_stamp_s = 9.99;
        EXPECT_EQ(controller.step(in).state, TaskState::Fault);
    }
}
TEST(ArmTaskController, CancelWaitsForFreshContinuousStationaryFeedback) {
    ArmTaskController controller(config());
    executing(controller);
    auto in = input(10.2);
    in.cancel = true;
    in.stationary = false;
    EXPECT_EQ(controller.step(in).action, TaskAction::RequestStop);
    in = input(10.3);
    EXPECT_EQ(controller.step(in).state, TaskState::Stopping);
    in = input(10.4);
    in.feedback_stamp_s = 10.3; // 重复旧静止帧不能凑够持续静止。
    EXPECT_EQ(controller.step(in).state, TaskState::Stopping);
    in = input(10.42);
    EXPECT_EQ(controller.step(in).state, TaskState::WaitingOperator);
}
TEST(ArmTaskController, StopTimeoutIsFaultAndNeverReturnsHome) {
    ArmTaskController controller(config());
    executing(controller);
    auto in = input(10.2);
    in.cancel = true;
    in.stationary = false;
    controller.step(in);
    in = input(11.3);
    in.stationary = false;
    EXPECT_EQ(controller.step(in).state, TaskState::Fault);
}
TEST(ArmTaskController, VisionLossAndRunFailureAndTimeoutOnlyRequestStop) {
    for (int mode = 0; mode < 3; ++mode) {
        ArmTaskController controller(config());
        auto id = executing(controller);
        auto in = input(mode == 2 ? 15.2 : 10.2);
        in.stationary = false;
        in.vision_lost = mode == 0;
        in.run_reply = mode == 1 ? RunReply::Failed : RunReply::None;
        in.reply_id = id;
        const auto decision = controller.step(in);
        EXPECT_EQ(decision.state, TaskState::Stopping);
        EXPECT_EQ(decision.action, TaskAction::RequestStop);
    }
}
TEST(ArmTaskController, UnconfiguredRecoveryNeverExecutes) {
    ArmTaskController controller(config());
    auto in = input(10);
    in.recover = true;
    const auto decision = controller.step(in);
    EXPECT_EQ(decision.state, TaskState::WaitingOperator);
    EXPECT_EQ(decision.action, TaskAction::None);
}
TEST(ArmTaskController, RecoveryNeedsStopPlanAndNewObservationAfterArrival) {
    auto c = config();
    c.observe_pose = LevelArmAngles{0, 1., .1}; // 仅流程测试，不证明姿态安全。
    ArmTaskController controller(c);
    executing(controller);
    auto in = input(10.2);
    in.stationary = false;
    in.recover = true;
    EXPECT_EQ(controller.step(in).action, TaskAction::RequestStop);
    controller.step(input(10.3));
    auto decision = controller.step(input(10.42));
    ASSERT_EQ(decision.action, TaskAction::PlanRecovery);
    EXPECT_TRUE(decision.observe_pose.has_value());
    EXPECT_FALSE(decision.target_stamp_s.has_value());
    const auto id = decision.request_id;
    in = input(10.5);
    in.reply_id = id;
    in.plan_reply = PlanReply::Ready;
    in.plan_start_matches_feedback = true;
    EXPECT_EQ(controller.step(in).state, TaskState::Recovering);
    in = input(10.7);
    in.reply_id = id;
    in.run_reply = RunReply::Arrived;
    EXPECT_EQ(controller.step(in).state, TaskState::WaitingTarget);
    in = input(10.8);
    in.target_stamp_s = 10.7;
    EXPECT_EQ(controller.step(in).action, TaskAction::None);
    in = input(10.9);
    in.target_stamp_s = 10.9;
    EXPECT_EQ(controller.step(in).action, TaskAction::PlanTarget);
}
TEST(ArmTaskController, RecoveryRejectedAndRetryBudgetAreBounded) {
    auto c = config();
    c.observe_pose = LevelArmAngles{0, 1., .1};
    c.max_recoveries = 1;
    ArmTaskController controller(c);
    auto in = input(10);
    in.recover = true;
    const auto id = controller.step(in).request_id;
    in = input(10.1);
    in.reply_id = id;
    in.plan_reply = PlanReply::Rejected;
    EXPECT_EQ(controller.step(in).state, TaskState::WaitingOperator);
    in = input(10.2);
    in.recover = true;
    EXPECT_EQ(controller.step(in).action, TaskAction::None);
}
TEST(ArmTaskController, PlanTimeoutAndMovingArrivalCannotAuthorizeMotion) {
    ArmTaskController controller(config());
    auto in = input(10);
    in.target_stamp_s = 10;
    controller.step(in);
    EXPECT_EQ(controller.step(input(13.1)).state, TaskState::WaitingOperator);
    ArmTaskController other(config());
    auto id = executing(other);
    in = input(10.2);
    in.reply_id = id;
    in.run_reply = RunReply::Arrived;
    in.stationary = false;
    EXPECT_EQ(other.step(in).state, TaskState::Fault);
}
TEST(ArmTaskController, ReadyPlanWithChangedStartNeverExecutes) {
    ArmTaskController controller(config());
    auto in = input(10);
    in.target_stamp_s = 10;
    auto id = controller.step(in).request_id;
    in = input(10.1);
    in.reply_id = id;
    in.plan_reply = PlanReply::Ready;
    in.plan_start_matches_feedback = false;
    const auto decision = controller.step(in);
    EXPECT_EQ(decision.state, TaskState::WaitingOperator);
    EXPECT_EQ(decision.action, TaskAction::None);
    EXPECT_EQ(decision.reason, "plan_start_no_longer_matches_feedback");
}
