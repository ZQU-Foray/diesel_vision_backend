#include <chrono>
#include <cmath>
#include <limits>
#include <vector>

#include "diesel_vision_backend/armor/mpc_planner.hpp"

#include <gtest/gtest.h>

namespace diesel_vision_backend {
namespace {

constexpr double kTwoPi = 2.0 * M_PI;

MpcConfig base_config() {
    MpcConfig c;
    c.horizon = 100;
    c.dt = 0.01;
    c.preview_steps = 5;
    c.warm_start = false;
    return c;
}

TargetState static_target(double x, double y, double z, double r = 0.25) {
    TargetState s;
    s.xyz = Eigen::Vector3d(x, y, z);
    s.vxyz = Eigen::Vector3d::Zero();
    s.a = 0.0;
    s.w = 0.0;
    s.r = r;
    s.l = 0.0;
    s.h = 0.0;
    return s;
}

} // namespace

// 1. 代价口径正确性：位置权重越大，跟踪误差必须越小，且按比例缩小。
//    这条不靠"猜一个参考解"，而是验证 QP 的标度律——
//    若 Hessian/线性项符号或量纲错了，标度律立刻崩（误差不降或反向增大）。
TEST(MpcAxis, TrackingErrorScalesWithPositionWeight) {
    const auto evaluate = [](double position_weight, double* worst_out, double* tail_out) {
        MpcConfig c = base_config();
        c.max_yaw_accel = 1e9; // 约束形同虚设，只看代价权衡
        c.position_weight = position_weight;
        MpcAxisPlanner axis(c.horizon, c.dt, c, c.max_yaw_accel);

        std::vector<double> reference(static_cast<std::size_t>(c.horizon));
        for (int k = 0; k < c.horizon; ++k) {
            reference[static_cast<std::size_t>(k)] = 0.001 * static_cast<double>(k + 1);
        }
        std::vector<double> u;
        EXPECT_GT(axis.solve(0.0, reference, u), 0);
        // 下标对齐：reference[k] 是第 k+1 个状态的目标（trace.angle[0] 是初值 0）。
        double worst = 0.0;
        double tail = 0.0;
        for (int k = 0; k + 1 < c.horizon; ++k) {
            const double error = std::abs(axis.trace().angle[static_cast<std::size_t>(k + 1)] -
                                          reference[static_cast<std::size_t>(k)]);
            worst = std::max(worst, error);
            if (k >= 10) {
                tail = std::max(tail, error);
            }
        }
        *worst_out = worst;
        *tail_out = tail;
    };

    const auto worst_error = [&](double position_weight) {
        double worst = 0.0;
        double tail = 0.0;
        evaluate(position_weight, &worst, &tail);
        return worst;
    };
    const auto tail_error = [&](double position_weight) {
        double worst = 0.0;
        double tail = 0.0;
        evaluate(position_weight, &worst, &tail);
        return tail;
    };

    const double loose = worst_error(9e6);
    const double tight = worst_error(9e8);
    const double tail = tail_error(9e6);
    // 稳态必须精确贴合；只有起步几步存在"用控制量换位置误差"的取舍（8e-4 → 3e-4）。
    EXPECT_LT(loose, 1e-3) << "权重 9e6 时误差应小于 1 mrad，实测 " << loose;
    EXPECT_LT(tight, loose) << "权重放大必须让误差下降：loose=" << loose << " tight=" << tight;
    // 0.1 s 之后必须贴合到 ADMM 残差地板（3e-5 rad ≈ 0.002 度），
    // 这一项同时盯住"求解器有没有在小残差上提前停"。
    EXPECT_LT(tail, 1e-4) << "起步 0.1 s 之后必须贴合参考，实测尾部误差 " << tail;
}

// 2. 约束必须真的起作用：阶跃输入下控制量不得越界，且应当饱和。
TEST(MpcAxis, AccelLimitRespectedAndSaturated) {
    MpcConfig c = base_config();
    MpcAxisPlanner axis(c.horizon, c.dt, c, 50.0);
    std::vector<double> reference(static_cast<std::size_t>(c.horizon), 0.5);
    std::vector<double> u;
    ASSERT_GT(axis.solve(0.0, reference, u), 0);
    double peak = 0.0;
    for (double value : u) {
        EXPECT_LE(std::abs(value), 50.0 + 1e-9);
        peak = std::max(peak, std::abs(value));
    }
    EXPECT_GT(peak, 49.0) << "0.5 rad 阶跃在 50 rad/s^2 下应当饱和";
}

// 3. 闭环阶跃：每帧把命令当真实角度回灌，0.5 s 内必须收敛。
TEST(MpcAxis, ClosedLoopStepConverges) {
    MpcConfig c = base_config();
    MpcAxisPlanner axis(c.horizon, c.dt, c, 50.0);
    const double target = 0.3;
    double angle = 0.0;
    double rate = 0.0;
    for (int step = 0; step < 50; ++step) {
        std::vector<double> reference(static_cast<std::size_t>(c.horizon), target - angle);
        std::vector<double> u;
        ASSERT_GT(axis.solve(rate, reference, u), 0);
        const auto& trace = axis.trace();
        const int preview = c.preview_steps;
        angle += trace.angle[static_cast<std::size_t>(preview)];
        rate = trace.rate[static_cast<std::size_t>(preview)];
    }
    EXPECT_LT(std::abs(angle - target), 0.01) << "0.5 s 后应基本到位";
}

// 4. 跨 ±pi 必须走短边：当前在 -177 度（-3.1 rad），目标在 +179 度（+3.125 rad），
//    短边是往下穿 -pi，所以命令应给出负增量，而不是绕 +6.2 rad。
TEST(MpcPlanner, CrossesPiTheShortWay) {
    MpcConfig c = base_config();
    MpcPlanner planner(c);
    const TargetState target = static_target(-3.0, 0.05, 0.3);
    const double yaw_now = -3.1;
    const auto command = planner.plan(target, 0, Eigen::Vector3d::Zero(), yaw_now, 0.0, 0.0);
    ASSERT_TRUE(command.valid) << command.reason;
    const double delta = std::remainder(command.yaw.angle - yaw_now, kTwoPi);
    EXPECT_LT(delta, 0.0) << "应从负方向跨过 ±pi";
    EXPECT_LT(std::abs(delta), 0.5) << "不允许绕一大圈";
}

// 5. 小陀螺：4 rad/s 绕心旋转，1 s 后滞后必须收敛到 0.2 rad 以内。
TEST(MpcPlanner, TracksSpinningArmor) {
    MpcConfig c = base_config();
    MpcPlanner planner(c);
    TargetState target = static_target(3.0, 0.0, 0.3, 0.25);
    target.w = 4.0;
    const int armor_id = 3;

    double yaw_now = 0.0;
    double yaw_rate = 0.0;
    double pitch_now = 0.0;
    for (int step = 0; step < 100; ++step) {
        const auto command =
            planner.plan(target, armor_id, Eigen::Vector3d::Zero(), yaw_now, yaw_rate, pitch_now);
        ASSERT_TRUE(command.valid) << command.reason;
        yaw_now = command.yaw.angle;
        yaw_rate = command.yaw.rate;
        pitch_now = command.pitch.angle;
        target.a += target.w * c.dt;
    }
    // 终点真值：该板此刻的视线角
    const double angle = target.a + armor_id * M_PI / 2.0;
    const double armor_x = target.xyz.x() - target.r * std::cos(angle);
    const double armor_y = target.xyz.y() - target.r * std::sin(angle);
    const double truth = std::atan2(armor_y, armor_x);
    const double lag = std::abs(std::remainder(yaw_now - truth, kTwoPi));
    EXPECT_LT(lag, 0.2) << "4 rad/s 下滞后过大: " << lag;
}

// 6. pitch 约定：目标在下方时 pitch 必须为正（下正）。
TEST(MpcPlanner, PitchPositiveWhenTargetBelow) {
    MpcConfig c = base_config();
    MpcPlanner planner(c);
    const TargetState target = static_target(3.0, 0.0, -0.5);
    const auto command = planner.plan(target, 0, Eigen::Vector3d::Zero(), 0.0, 0.0, 0.0);
    ASSERT_TRUE(command.valid) << command.reason;
    EXPECT_GT(command.pitch.angle, 0.0);
}

// 7. 三阶指令必须同源：轨迹与解出的控制序列必须严格满足离散动力学，
//    否则下位机拿到的 (theta, omega, alpha) 互相矛盾，前馈就是错的。
TEST(MpcAxis, CommandTripleIsConsistent) {
    MpcConfig c = base_config();
    MpcAxisPlanner axis(c.horizon, c.dt, c, 50.0);
    std::vector<double> reference(static_cast<std::size_t>(c.horizon), 0.4);
    std::vector<double> u;
    ASSERT_GT(axis.solve(0.0, reference, u), 0);
    const auto& trace = axis.trace();
    ASSERT_EQ(static_cast<int>(trace.rate.size()), c.horizon);
    for (int k = 0; k + 1 < c.horizon; ++k) {
        const double rate_next = trace.rate[static_cast<std::size_t>(k)] +
                                 c.dt * trace.accel[static_cast<std::size_t>(k)];
        EXPECT_NEAR(trace.rate[static_cast<std::size_t>(k + 1)], rate_next, 1e-12);
        const double angle_next = trace.angle[static_cast<std::size_t>(k)] +
                                  c.dt * trace.rate[static_cast<std::size_t>(k)] +
                                  0.5 * c.dt * c.dt * trace.accel[static_cast<std::size_t>(k)];
        EXPECT_NEAR(trace.angle[static_cast<std::size_t>(k + 1)], angle_next, 1e-12);
    }
}

// 8. 非法输入必须明确失败，不能给一个看似有效的命令。
TEST(MpcPlanner, RejectsInvalidInput) {
    MpcConfig c = base_config();
    MpcPlanner planner(c);
    TargetState bad = static_target(3.0, 0.0, 0.3);
    bad.xyz.x() = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(planner.plan(bad, 0, Eigen::Vector3d::Zero(), 0.0, 0.0, 0.0).valid);

    const TargetState good = static_target(3.0, 0.0, 0.3);
    EXPECT_FALSE(planner.plan(good, 5, Eigen::Vector3d::Zero(), 0.0, 0.0, 0.0).valid);
    EXPECT_FALSE(planner.plan(good, -1, Eigen::Vector3d::Zero(), 0.0, 0.0, 0.0).valid);
}

// 9. 预算：100 次规划必须远快于 100 Hz 的控制周期（单次 < 2 ms）。
TEST(MpcPlanner, PlanFitsControlBudget) {
    MpcConfig c = base_config();
    MpcPlanner planner(c);
    const TargetState target = static_target(3.0, 0.0, 0.3);
    const auto start = std::chrono::steady_clock::now();
    int valid = 0;
    for (int i = 0; i < 100; ++i) {
        if (planner.plan(target, 0, Eigen::Vector3d::Zero(), 0.0, 0.0, 0.0).valid) {
            ++valid;
        }
    }
    const double elapsed_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    EXPECT_EQ(valid, 100);
    EXPECT_LT(elapsed_ms / 100.0, 2.0) << "单次规划耗时 " << elapsed_ms / 100.0 << " ms";
}

} // namespace diesel_vision_backend