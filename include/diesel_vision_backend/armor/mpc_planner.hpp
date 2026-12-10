#ifndef DIESEL_VISION_BACKEND_ARMOR_MPC_PLANNER_HPP
#define DIESEL_VISION_BACKEND_ARMOR_MPC_PLANNER_HPP

#include <vector>

#include <Eigen/Core>

#include "diesel_vision_backend/armor/target.hpp"

namespace diesel_vision_backend {

/// 单轴（yaw 或 pitch）在同一执行时刻的三阶指令。
/// 三者必须同源：角度是目标，角速度/角加速度是它的导数，下位机才敢按前馈用。
struct MpcAxisCommand {
    double angle = 0.0; ///< 目标角 弧度
    double rate = 0.0;  ///< 角速度 弧度每秒
    double accel = 0.0; ///< 角加速度 弧度每秒平方
};

/// MPC 规划结果。角度沿用 WorldAimResult 的约定：yaw 左正、pitch 下正。
struct MpcAimCommand {
    MpcAxisCommand yaw;
    MpcAxisCommand pitch;
    bool valid = false;
    const char* reason = "not planned";
};

/// MPC 参数。
///
/// 结构与同济 SP25 / 上科大 2026 的规划器同构：单轴双积分（角度、角速度），
/// 控制量是角加速度，约束是加速度箱，代价是位置误差平方 + 控制量平方。
/// 默认数值取自 shtech_reference/planner/Planner.cpp:614-680：
///   A = [[1, DT], [0, 1]]、B = [[0], [DT]]、Q = diag(9e6, 0)、R = 1、
///   DT = 0.01、HORIZON = 100、max_yaw_acc = 50、max_pitch_acc = 100。
///
/// 三处有意差异（decision.md 留痕）：
///   1. B 用精确离散 [0.5*dt^2, dt]，上游用 [0, dt]。差半个步长，
///      但只有这样 trace 里的 (theta, omega, alpha) 才严格自洽。
///   2. 上游把窗口中心（第 HALF_HORIZON 步）当执行点，因为它的窗口围绕开火时刻展开；
///      我们的窗口从"现在"开始，所以执行点用 preview_steps（默认 5 步 = 50 ms）。
///   3. 上游把整份 TinyMPC（约 2000 行）编进仓里；我们只保留其核心结构
///      ——稀疏 ADMM + Riccati 反向递推——自实现约 300 行，不引入第三方依赖。
///
/// 为什么不用稠密化 QP：消元后 Hessian 是双积分算子的 Gram 矩阵，
/// 条件数在 1e8 量级，一阶方法要上万次迭代仍差 2 mrad（实测）；
/// 稀疏形式每次迭代是 O(N) 的 Riccati 递推，几十次即收敛。
struct MpcConfig {
    double dt = 0.01;               ///< 与上游 DT 一致
    int horizon = 100;              ///< 与上游 HORIZON 一致；实际控制量 horizon-1 个
    double max_yaw_accel = 50.0;    ///< 弧度每秒平方 上科大默认 50
    double max_pitch_accel = 100.0; ///< 弧度每秒平方 上科大默认 100
    /// 位置权重。上游 Q[0] = 9e6：把"跟上参考轨迹"放在绝对优先，等价于时间最优。
    double position_weight = 9e6;
    /// 角速度权重。上游 Q[1] = 0：不惩罚速度，只惩罚位置误差，允许高速通过。
    double rate_weight = 0.0;
    /// 角加速度权重。上游 R = 1。
    double accel_weight = 1.0;
    /// ADMM 迭代上限。上游 max_iter = 10（配合每帧重规划）；本实现单次求解 < 0.3 ms，
    /// 默认 200 次以逼近最优，离线对比时可按需下调。
    int admm_iterations = 200;
    /// 罚参数初值；<= 0 表示用 100 起步，再由自适应机制按残差翻倍/减半。
    double admm_rho = 0.0;
    /// 过松弛系数。1.0 为不过松弛；>1.3 在本问题的实测里会把离散轨迹推飞，
    /// 默认保持 1.0（保留参数是为了离线做收敛速度对比）。
    double admm_relax = 1.0;
    /// 残差相对变化低于此值提前结束迭代。
    double admm_tolerance = 1e-10;
    /// 输出执行点相对窗口起点的步数。0 表示"就是现在"（对位置环 MCU 等价于不动），
    /// 5 表示提前 50 ms 给目标，与旧 advance_world_aim 的"限速推进"作用对应。
    int preview_steps = 5;
    /// 复用上一帧的 z / lambda 做热启动。离线对比时关掉可保证逐帧严格可复现。
    bool warm_start = true;
};

/// 单次求解的诊断量，供离线绘图与单测断言；不参与控制。
struct MpcSolveTrace {
    std::vector<double> accel; ///< 解出的控制序列（长度 horizon-1，全部在箱内）
    std::vector<double> angle; ///< 对应的相对角轨迹（长度 horizon）
    std::vector<double> rate;  ///< 对应的相对角速度轨迹（长度 horizon）
    std::vector<double> reference; ///< 输入的相对角参考（长度 horizon）
    int iterations = 0;
};

/// 单轴 MPC。两个轴各一个实例，互不耦合（与上游 yaw/pitch 各一个 TinySolver 一致）。
class MpcAxisPlanner {
  public:
    /// @param horizon 窗口长度（步）
    /// @param dt 步长（秒）
    /// @param config 权重与求解器参数
    /// @param accel_limit 该轴角加速度上限（弧度每秒平方，必须为正）
    MpcAxisPlanner(int horizon, double dt, const MpcConfig& config, double accel_limit);

    /// @brief 求解一条相对角参考轨迹。
    /// @param rate0 当前该轴角速度（相对量的初值导数）
    /// @param reference 长度必须等于 horizon 的相对角参考，允许超出 ±pi（已展开）
    /// @param out 输出：全部 horizon-1 个控制量；长度不符会抛异常
    /// @return 迭代次数；参考长度非法返回 -1 且 out 不动
    int solve(double rate0, const std::vector<double>& reference, std::vector<double>& out);

    /// @brief 最近一次求解的完整轨迹，供测试与离线绘图
    const MpcSolveTrace& trace() const {
        return trace_;
    }

    int horizon() const {
        return horizon_;
    }

    /// 清空热启动缓存（切目标/断流后调用）
    void reset();

  private:
    /// 一次 Riccati 反向递推 + 前向 rollout；返回控制序列写入 out
    void backward_forward(const Eigen::Vector2d& x0, const std::vector<double>& reference,
                          const Eigen::VectorXd& z, const Eigen::VectorXd& lambda,
                          Eigen::VectorXd& u_out);

    int horizon_;
    int controls_;
    double dt_;
    double accel_limit_;
    Eigen::Vector2d target_weights_; ///< 位置/速度权重
    double control_weight_;          ///< 角加速度权重
    int iterations_;
    double rho_;
    double relax_;
    double tolerance_;
    bool warm_start_;

    Eigen::Matrix2d a_matrix_;
    Eigen::Vector2d b_vector_;
    std::vector<Eigen::RowVector2d> gains_; ///< 每步的反馈增益 K_k
    std::vector<double> offsets_;           ///< 每步的前馈项 d_k

    Eigen::VectorXd z_;      ///< ADMM 可行变量（箱内）
    Eigen::VectorXd lambda_; ///< ADMM 对偶变量
    MpcSolveTrace trace_;
};

/// 由整车状态生成云台三阶指令。参考轨迹用 predict_tracked_armor 采样
/// （它已经同时处理车体平移和绕中心旋转），所以不需要单独的"目标角速度"。
class MpcPlanner {
  public:
    explicit MpcPlanner(MpcConfig config);

    /// @param target 整车状态（与本仓 TargetState 同源）
    /// @param armor_id 瞄准的局部板号
    /// @param gimbal_origin_world 云台原点（世界系，米）
    /// @param yaw_now 当前 yaw 绝对角（与 target.a 同一参考系）
    /// @param yaw_rate_now 当前 yaw 角速度（用于初值；未知时给 0）
    /// @param pitch_now 当前 pitch 绝对角（下正）
    MpcAimCommand plan(const TargetState& target, int armor_id,
                       const Eigen::Vector3d& gimbal_origin_world, double yaw_now,
                       double yaw_rate_now, double pitch_now);

    /// 重置热启动缓存（切目标/断流后必须调用，否则旧解会污染新目标）
    void reset();

    const MpcConfig& config() const {
        return config_;
    }
    const MpcAxisPlanner& yaw_axis() const {
        return yaw_;
    }
    const MpcAxisPlanner& pitch_axis() const {
        return pitch_;
    }

  private:
    MpcConfig config_;
    MpcAxisPlanner yaw_;
    MpcAxisPlanner pitch_;
};

} // namespace diesel_vision_backend

#endif