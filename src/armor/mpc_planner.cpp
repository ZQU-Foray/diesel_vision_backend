#include "diesel_vision_backend/armor/mpc_planner.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "diesel_vision_backend/armor/tracked_aim.hpp"

namespace diesel_vision_backend {
namespace {

constexpr double kTwoPi = 2.0 * M_PI;
/// 仰角绝对值超过它视为无解（与 AimPipeline 的 70 度门一致）
constexpr double kMaxPitchRad = 70.0 * M_PI / 180.0;

double wrap_angle(double angle) {
    return std::remainder(angle, kTwoPi);
}

/// 让参考相对上一采样连续展开：相邻两点差超过 pi 就补/减 2pi。
/// 目标高转速时，1 秒窗口内参考角可以转过好几圈，不展开就会被 ±pi 截断。
double unwrap_relative(double previous, double current) {
    double out = current;
    while (out - previous > M_PI) {
        out -= kTwoPi;
    }
    while (out - previous < -M_PI) {
        out += kTwoPi;
    }
    return out;
}

} // namespace

MpcAxisPlanner::MpcAxisPlanner(int horizon, double dt, const MpcConfig& config, double accel_limit)
    : horizon_(horizon), controls_(horizon - 1), dt_(dt), accel_limit_(accel_limit),
      target_weights_(config.position_weight, config.rate_weight),
      control_weight_(config.accel_weight), iterations_(config.admm_iterations),
      rho_(config.admm_rho), relax_(config.admm_relax), tolerance_(config.admm_tolerance),
      warm_start_(config.warm_start) {
    if (horizon_ < 3) {
        throw std::invalid_argument("mpc horizon must be at least 3");
    }
    if (!std::isfinite(dt_) || dt_ <= 0.0) {
        throw std::invalid_argument("mpc dt must be positive");
    }
    if (!std::isfinite(accel_limit_) || accel_limit_ <= 0.0) {
        throw std::invalid_argument("mpc accel limit must be positive");
    }
    if (!std::isfinite(target_weights_.x()) || target_weights_.x() <= 0.0 ||
        !std::isfinite(target_weights_.y()) || target_weights_.y() < 0.0 ||
        !std::isfinite(control_weight_) || control_weight_ <= 0.0) {
        throw std::invalid_argument("mpc weights must be non-negative and position/accel positive");
    }
    if (iterations_ <= 0 || !std::isfinite(relax_) || relax_ <= 0.0 || relax_ >= 2.0 ||
        !std::isfinite(tolerance_) || tolerance_ <= 0.0) {
        throw std::invalid_argument("mpc solver settings invalid");
    }
    if (!std::isfinite(rho_) || rho_ < 0.0) {
        throw std::invalid_argument("mpc rho must be non-negative");
    }
    if (rho_ == 0.0) {
        // 起步值。实测 10~1000 都能收敛，100 在"阶跃饱和"与"稳态无超调"之间最平衡；
        // 之后由自适应机制按原始/对偶残差调整。
        rho_ = 100.0;
    }

    // 精确离散：theta_{k+1} = theta_k + dt*omega_k + 0.5*dt^2*u_k
    //           omega_{k+1} = omega_k + dt*u_k
    // 注意：Eigen 的逗号初始化是列主序，写 a << 1, dt, 0, 1 会得到 [[1,0],[dt,1]]。
    // 这里逐元素赋值，避免把 A 写转置。
    a_matrix_(0, 0) = 1.0;
    a_matrix_(0, 1) = dt_;
    a_matrix_(1, 0) = 0.0;
    a_matrix_(1, 1) = 1.0;
    b_vector_(0) = 0.5 * dt_ * dt_;
    b_vector_(1) = dt_;

    gains_.assign(static_cast<std::size_t>(controls_), Eigen::RowVector2d::Zero());
    offsets_.assign(static_cast<std::size_t>(controls_), 0.0);
    z_ = Eigen::VectorXd::Zero(controls_);
    lambda_ = Eigen::VectorXd::Zero(controls_);
}

void MpcAxisPlanner::reset() {
    z_.setZero();
    lambda_.setZero();
}

void MpcAxisPlanner::backward_forward(const Eigen::Vector2d& x0,
                                      const std::vector<double>& reference,
                                      const Eigen::VectorXd& z, const Eigen::VectorXd& lambda,
                                      Eigen::VectorXd& u_out) {
    const Eigen::Matrix2d q = target_weights_.asDiagonal();
    const double r = control_weight_ + rho_;

    // 终端价值函数为 0：第 horizon 步的代价由循环里的最后一步（k = horizon-2）
    // 以 stage cost 的形式加进来。若此处再置 P=Q，会把末端代价算两遍。
    Eigen::Matrix2d p_matrix = Eigen::Matrix2d::Zero();
    Eigen::Vector2d p_vector = Eigen::Vector2d::Zero();

    for (int k = controls_ - 1; k >= 0; --k) {
        // 第 k+1 步的参考（k 从 0 起，所以参考下标就是 k）
        const Eigen::Vector2d step_reference(reference[static_cast<std::size_t>(k)], 0.0);
        // 线性项：−Q*r_{k+1}；对偶项：−rho*(z−lambda)
        const Eigen::Vector2d m = p_vector - q * step_reference;
        const double c = -rho_ * (z[k] - lambda[k]);

        const Eigen::Matrix2d big_m = q + p_matrix;
        const Eigen::Vector2d big_m_b = big_m * b_vector_;
        const double s = b_vector_.dot(big_m_b) + r; // 标量
        const Eigen::RowVector2d gain = (b_vector_.transpose() * big_m * a_matrix_) / s;
        const double offset = (b_vector_.dot(m) + c) / s;

        const Eigen::Matrix2d closed_loop = a_matrix_ - b_vector_ * gain;
        p_matrix = closed_loop.transpose() * big_m * closed_loop + r * gain.transpose() * gain;
        p_vector =
            closed_loop.transpose() * (m - big_m_b * offset) + gain.transpose() * (r * offset - c);

        gains_[static_cast<std::size_t>(k)] = gain;
        offsets_[static_cast<std::size_t>(k)] = offset;
    }

    // 前向 rollout
    Eigen::Vector2d x = x0;
    u_out.resize(controls_);
    for (int k = 0; k < controls_; ++k) {
        const double u =
            -(gains_[static_cast<std::size_t>(k)].dot(x) + offsets_[static_cast<std::size_t>(k)]);
        u_out[k] = u;
        x = a_matrix_ * x + b_vector_ * u;
    }
}

int MpcAxisPlanner::solve(double rate0, const std::vector<double>& reference,
                          std::vector<double>& out) {
    if (static_cast<int>(reference.size()) != horizon_) {
        return -1;
    }
    if (!std::isfinite(rate0)) {
        return -1;
    }
    for (const double value : reference) {
        if (!std::isfinite(value)) {
            return -1;
        }
    }

    const Eigen::Vector2d x0(0.0, rate0);
    if (!warm_start_) {
        z_.setZero();
        lambda_.setZero();
    }

    Eigen::VectorXd u;
    int used = 0;
    // 自适应罚参数：每隔若干次比较原始/对偶残差，按 10 倍关系翻倍或减半。
    // 改 rho 时对偶变量要按比例换算（这里的 lambda 是"缩放后的对偶"，量纲与 u 相同）。
    // 注意 Riccati 每次都用成员 rho_，所以必须就地修改，不能只在局部变量上改。
    const int adapt_every = 20;
    for (int iter = 0; iter < iterations_; ++iter) {
        backward_forward(x0, reference, z_, lambda_, u);
        // 过松弛：用 u 与旧 z 的加权组合去投影
        const Eigen::VectorXd relaxed = relax_ * u + (1.0 - relax_) * z_;
        const Eigen::VectorXd z_old = z_;
        // 投影必须带上对偶变量：z = clamp(relaxed + lambda)
        const Eigen::VectorXd z_new =
            (relaxed + lambda_).cwiseMax(-accel_limit_).cwiseMin(accel_limit_);
        // 对偶更新用松弛后的迭代点，否则与 z 的投影不匹配（实测 relax>1 会发散）
        lambda_ += relaxed - z_new;
        z_ = z_new;
        used = iter + 1;

        const double primal = (u - z_new).norm();
        const double dual = rho_ * (z_new - z_old).norm();
        if (adapt_every > 0 && (iter + 1) % adapt_every == 0) {
            if (primal > 10.0 * dual && rho_ < 1e6) {
                const double next = std::min(rho_ * 2.0, 1e6);
                lambda_ *= rho_ / next;
                rho_ = next;
            } else if (dual > 10.0 * primal && rho_ > 1e-3) {
                const double next = std::max(rho_ * 0.5, 1e-3);
                lambda_ *= rho_ / next;
                rho_ = next;
            }
        }
        if ((z_new - z_old).norm() + primal < tolerance_) {
            break;
        }
    }

    // 用**投影后的可行解**重算轨迹，保证输出的 (theta, omega, alpha) 严格自洽
    const Eigen::VectorXd feasible = z_;
    Eigen::Vector2d x_unused = x0;
    (void)x_unused;
    trace_.accel.resize(static_cast<std::size_t>(controls_));
    trace_.angle.assign(static_cast<std::size_t>(horizon_), 0.0);
    trace_.rate.assign(static_cast<std::size_t>(horizon_), 0.0);
    trace_.reference = reference;
    trace_.iterations = used;
    trace_.rate[0] = rate0;
    for (int k = 0; k < controls_; ++k) {
        const double accel = feasible[k];
        const double omega = trace_.rate[static_cast<std::size_t>(k)];
        trace_.accel[static_cast<std::size_t>(k)] = accel;
        trace_.angle[static_cast<std::size_t>(k + 1)] =
            trace_.angle[static_cast<std::size_t>(k)] + dt_ * omega + 0.5 * dt_ * dt_ * accel;
        trace_.rate[static_cast<std::size_t>(k + 1)] = omega + dt_ * accel;
    }

    out.resize(static_cast<std::size_t>(controls_));
    for (int k = 0; k < controls_; ++k) {
        out[static_cast<std::size_t>(k)] = feasible[k];
    }
    return used;
}

MpcPlanner::MpcPlanner(MpcConfig config)
    : config_(config), yaw_(config.horizon, config.dt, config, config.max_yaw_accel),
      pitch_(config.horizon, config.dt, config, config.max_pitch_accel) {
}

void MpcPlanner::reset() {
    yaw_.reset();
    pitch_.reset();
}

MpcAimCommand MpcPlanner::plan(const TargetState& target, int armor_id,
                               const Eigen::Vector3d& gimbal_origin_world, double yaw_now,
                               double yaw_rate_now, double pitch_now) {
    MpcAimCommand command;
    if (armor_id < 0 || armor_id > 3 || !target.xyz.allFinite() || !target.vxyz.allFinite() ||
        !std::isfinite(target.a) || !std::isfinite(target.w) || !std::isfinite(target.r) ||
        !std::isfinite(target.l) || !std::isfinite(target.h) || !(target.r > 0.0) ||
        !gimbal_origin_world.allFinite() || !std::isfinite(yaw_now) ||
        !std::isfinite(yaw_rate_now) || !std::isfinite(pitch_now)) {
        command.reason = "invalid target state";
        return command;
    }

    std::vector<double> yaw_reference(static_cast<std::size_t>(config_.horizon), 0.0);
    std::vector<double> pitch_reference(static_cast<std::size_t>(config_.horizon), 0.0);
    double previous_yaw = 0.0;
    for (int k = 1; k <= config_.horizon; ++k) {
        const double t = static_cast<double>(k) * config_.dt;
        const Eigen::Vector3d armor = predict_tracked_armor(target, armor_id, t);
        if (!armor.allFinite()) {
            command.reason = "armor prediction invalid";
            return command;
        }
        const Eigen::Vector3d delta = armor - gimbal_origin_world;
        const double horizontal = std::hypot(delta.x(), delta.y());
        if (!std::isfinite(horizontal) || horizontal < 1e-6) {
            command.reason = "target directly overhead";
            return command;
        }
        const double yaw_absolute = std::atan2(delta.y(), delta.x());
        // 与 aimer.cpp 一致：pitch 下为正，而世界系 z 朝上
        const double pitch_absolute = -std::atan2(delta.z(), horizontal);
        const double yaw_relative = unwrap_relative(previous_yaw, yaw_absolute - yaw_now);
        previous_yaw = yaw_relative;
        yaw_reference[static_cast<std::size_t>(k - 1)] = yaw_relative;
        pitch_reference[static_cast<std::size_t>(k - 1)] = pitch_absolute - pitch_now;
    }

    std::vector<double> yaw_solution;
    std::vector<double> pitch_solution;
    const int yaw_iterations = yaw_.solve(yaw_rate_now, yaw_reference, yaw_solution);
    const int pitch_iterations = pitch_.solve(0.0, pitch_reference, pitch_solution);
    if (yaw_iterations < 0 || pitch_iterations < 0) {
        command.reason = "solver rejected reference";
        return command;
    }

    const int controls = config_.horizon - 1;
    const int preview = std::clamp(config_.preview_steps, 0, controls - 1);
    const auto& yaw_trace = yaw_.trace();
    const auto& pitch_trace = pitch_.trace();

    command.yaw.angle = wrap_angle(yaw_now + yaw_trace.angle[static_cast<std::size_t>(preview)]);
    command.yaw.rate = yaw_trace.rate[static_cast<std::size_t>(preview)];
    command.yaw.accel = yaw_trace.accel[static_cast<std::size_t>(preview)];

    // pitch 是相对量，直接叠加当前绝对角；不做 wrap（pitch 本来就有机械限位）
    command.pitch.angle = pitch_now + pitch_trace.angle[static_cast<std::size_t>(preview)];
    command.pitch.rate = pitch_trace.rate[static_cast<std::size_t>(preview)];
    command.pitch.accel = pitch_trace.accel[static_cast<std::size_t>(preview)];

    if (!std::isfinite(command.yaw.angle) || !std::isfinite(command.yaw.rate) ||
        !std::isfinite(command.yaw.accel) || !std::isfinite(command.pitch.angle) ||
        !std::isfinite(command.pitch.rate) || !std::isfinite(command.pitch.accel)) {
        command.reason = "non-finite command";
        return command;
    }
    if (std::abs(command.pitch.angle) >= kMaxPitchRad) {
        command.reason = "pitch out of range";
        return command;
    }
    command.valid = true;
    command.reason = "ok";
    return command;
}

} // namespace diesel_vision_backend