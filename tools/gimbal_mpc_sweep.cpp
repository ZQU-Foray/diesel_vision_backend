// 用 MPC 生成轨迹并下发到云台，同时记录 IMU 反馈，量"命令 vs 实际"的速度跟随。
// 放在后端（L4）：它同时需要 MpcPlanner 和 platform 链路。
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "diesel/platform/link/robolink_host_link.hpp"
#include "diesel/platform/link/usb_cdc_port.hpp"
#include "diesel_vision_backend/armor/mpc_planner.hpp"

using diesel_vision_backend::MpcAxisPlanner;
using diesel_vision_backend::MpcConfig;

namespace {

constexpr double kDeg = M_PI / 180.0;

struct Opt {
    std::string link = "/dev/ttyACM0";
    std::string csv = "/tmp/gimbal_mpc_sweep.csv";
    double yaw_span = 50.0;
    double pitch_up = 35.0;   // 相对起始姿态往上
    double pitch_down = 14.0; // 往下
    // 默认取"柔和"档：实测 R=1000、Q_vel=1e4 时，命令 jerk 降到 1/3、
    // 平稳段实测速度波动 70→29°/s，代价是峰值速度 240→89°/s。
    double accel_weight = 1000.0; // R：加速度权重，越大越温柔
    double rate_weight = 1e4;     // Q_vel：角速度权重，>0 压住冲过头的速度
    double position_weight = 9e6;
    bool rate_ff = true; // 是否把角速度前馈一起下发（false 用于 A/B 验证下位机）
    int repeat = 0;      // >0：只做"往复一次"的重复实验，用来比过冲/滞后
    std::string axis = "yaw"; // repeat 模式下往复走哪个轴：yaw / pitch
    double rate_limit = 0.0; // >0：把规划出的角速度统一钳到这个值（保证两组峰值相同）
    double move_deg = 10.0; // 每次移动幅度
    double dwell_s = 0.6;   // 到位后停留
    int cycles = 1;         // 扫几遍
    bool dry = false;
    bool force = false; // 探测到 RATE 模式也继续（只用于调试）
};

void usage() {
    std::printf("用法: gimbal_mpc_sweep [--link /dev/ttyACM0] [--yaw-span 50] "
                "[--pitch-span 20]\n"
                "       [--move-deg 10] [--dwell 0.6] [--cycles 1] [--csv out.csv] "
                "[--dry]\n"
                "用 MpcPlanner 生成 (theta, omega) 轨迹，100 Hz 经 RoboLink 下发，"
                "记录 IMU 反馈。\n");
}

double now_s() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

void quat_to_yaw_pitch(const std::array<float, 4>& q, double* yaw_deg, double* pitch_deg) {
    double w = q[0], x = q[1], y = q[2], z = q[3];
    const double n = std::sqrt(w * w + x * x + y * y + z * z);
    if (n < 1e-9) {
        *yaw_deg = *pitch_deg = 0.0;
        return;
    }
    w /= n;
    x /= n;
    y /= n;
    z /= n;
    *yaw_deg = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)) / kDeg;
    *pitch_deg = std::asin(std::clamp(2.0 * (w * y - z * x), -1.0, 1.0)) / kDeg;
}

} // namespace

int main(int argc, char** argv) {
    Opt o;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--help" || a == "-h") {
            usage();
            return 0;
        }
        if (a == "--dry") {
            o.dry = true;
            continue;
        }
        if (a == "--force") {
            o.force = true;
            continue;
        }
        if (i + 1 >= argc) {
            std::printf("missing value for %s\n", a.c_str());
            return 2;
        }
        const std::string v = argv[++i];
        if (a == "--link")
            o.link = v;
        else if (a == "--csv")
            o.csv = v;
        else if (a == "--yaw-span")
            o.yaw_span = std::stod(v);
        else if (a == "--pitch-up")
            o.pitch_up = std::stod(v);
        else if (a == "--pitch-down")
            o.pitch_down = std::stod(v);
        else if (a == "--accel-weight")
            o.accel_weight = std::stod(v);
        else if (a == "--rate-weight")
            o.rate_weight = std::stod(v);
        else if (a == "--position-weight")
            o.position_weight = std::stod(v);
        else if (a == "--rate-ff")
            o.rate_ff = (v != "0");
        else if (a == "--repeat")
            o.repeat = std::stoi(v);
        else if (a == "--axis")
            o.axis = v;
        else if (a == "--rate-limit")
            o.rate_limit = std::stod(v);
        else if (a == "--move-deg")
            o.move_deg = std::stod(v);
        else if (a == "--dwell")
            o.dwell_s = std::stod(v);
        else if (a == "--cycles")
            o.cycles = std::stoi(v);
        else {
            std::printf("unknown option %s\n", a.c_str());
            return 2;
        }
    }

    diesel::platform::link::UsbCdcPort port(o.link);
    diesel::platform::link::RoboLinkHostLink link(port);
    std::atomic<bool> stop{false};
    std::atomic<bool> armed{false};
    std::mutex mu;
    struct Snap {
        bool valid = false;
        double yaw = 0.0, pitch = 0.0, gyro = 0.0;
    } snap;
    std::atomic<double> cmd_yaw{0.0}, cmd_pitch{0.0}, cmd_yaw_rate{0.0}, cmd_pitch_rate{0.0};

    // 单线程持有链路：收发、姿态快照、100 Hz 下发
    std::thread link_thread([&] {
        while (!stop.load()) {
            const auto ms = static_cast<std::uint64_t>(now_s() * 1000.0);
            link.step(ms);
            if (const auto& a = link.latest_attitude();
                a.has_value() && a->attitude.attitude_valid && a->attitude.imu_state == 1) {
                double y = 0, p = 0;
                quat_to_yaw_pitch(a->attitude.quaternion_wxyz, &y, &p);
                std::lock_guard<std::mutex> lock(mu);
                snap.valid = true;
                snap.yaw = y;
                snap.pitch = p;
                snap.gyro = std::sqrt(a->attitude.gyro_rad_s[0] * a->attitude.gyro_rad_s[0] +
                                      a->attitude.gyro_rad_s[1] * a->attitude.gyro_rad_s[1] +
                                      a->attitude.gyro_rad_s[2] * a->attitude.gyro_rad_s[2]);
            }
            diesel::platform::link::ControlSnapshot s;
            s.source = 2;
            s.validity_hint_ms = 100;
            if (armed.load()) {
                s.mode = 4;
                s.flags = 0x0002;
                s.gimbal_yaw_rad = static_cast<float>(cmd_yaw.load() * kDeg);
                s.gimbal_pitch_rad = static_cast<float>(cmd_pitch.load() * kDeg);
                s.gimbal_yaw_rate = static_cast<float>(cmd_yaw_rate.load() * kDeg);
                s.gimbal_pitch_rate = static_cast<float>(cmd_pitch_rate.load() * kDeg);
            } else {
                s.mode = 7;
                s.flags = 0;
            }
            link.queue_control(s, ms);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    });

    // 等链路 + 起始姿态
    for (int i = 0; i < 300; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        std::lock_guard<std::mutex> lock(mu);
        if (snap.valid)
            break;
    }
    {
        std::lock_guard<std::mutex> lock(mu);
        if (!snap.valid) {
            std::printf("拿不到云台姿态，退出\n");
            stop.store(true);
            link_thread.join();
            return 1;
        }
    }
    double yaw0 = 0, pitch0 = 0;
    {
        std::lock_guard<std::mutex> lock(mu);
        yaw0 = snap.yaw;
        pitch0 = snap.pitch;
    }
    std::printf("链路就绪；起始 yaw=%.2f° pitch=%.2f°；范围 yaw ±%.0f° "
                "pitch +%.0f/-%.0f°\n",
                yaw0, pitch0, o.yaw_span, o.pitch_up, o.pitch_down);
    std::printf("MPC 参数：dt=0.01 horizon=100 preview=5 |α|≤50/100\n");

    // MPC 轴规划器（用后端那份）
    MpcConfig cfg;
    cfg.accel_weight = o.accel_weight;
    cfg.rate_weight = o.rate_weight;
    cfg.position_weight = o.position_weight;
    std::printf("权重：Q=%.0e Q_vel=%.0e R=%.0f | rate 前馈 %s\n", cfg.position_weight,
                cfg.rate_weight, cfg.accel_weight, o.rate_ff ? "开" : "关");
    MpcAxisPlanner yaw_axis(cfg.horizon, cfg.dt, cfg, cfg.max_yaw_accel);
    MpcAxisPlanner pitch_axis(cfg.horizon, cfg.dt, cfg, cfg.max_pitch_accel);

    std::ofstream csv(o.csv);
    csv << "t,cmd_yaw,meas_yaw,cmd_yaw_rate,meas_yaw_rate,cmd_pitch,meas_pitch,"
           "cmd_pitch_rate,meas_pitch_rate,gyro\n";

    if (o.dry) {
        std::printf("--dry：不发控制，只打印\n");
    } else {
        armed.store(true);
    }
    cmd_yaw.store(yaw0);
    cmd_pitch.store(pitch0);

    // ---- 模式探测：位置阶跃能不能跟上，决定数据是否可信 ----
    {
        const double probe_target = yaw0 + 3.0;
        cmd_yaw.store(probe_target);
        cmd_yaw_rate.store(0.0); // 不给前馈，纯位置环
        std::this_thread::sleep_for(std::chrono::milliseconds(1500));
        double measured = 0.0;
        {
            std::lock_guard<std::mutex> lock(mu);
            measured = snap.yaw;
        }
        const double moved = std::fabs(measured - yaw0);
        cmd_yaw.store(yaw0);
        std::this_thread::sleep_for(std::chrono::milliseconds(800));
        const bool tracking = moved > 1.2; // 3° 阶跃至少要走到 1.2° 才算位置环生效
        std::printf("模式探测：命令 3° 阶跃（前馈=0），实测移动 %.2f° -> %s\n", moved,
                    tracking ? "ABSOLUTE(位置跟踪，数据可信)" : "RATE(只积分速度，数据不可信)");
        if (!tracking && !o.force) {
            std::printf("当前不是位置跟踪模式，退出。请确认遥控器自瞄+开火已拨上；"
                        "确需继续可加 --force\n");
            armed.store(false);
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            stop.store(true);
            link_thread.join();
            std::fflush(stdout);
            return 3;
        }
    }

    // 航点：相对起始姿态，先 yaw、再 pitch、再耦合，回到原位
    // 航点拆成每步不超过 move_deg 的小段：一次甩 100° 会让命令速度冲到 500°/s 以上，
    // 既看不出"跟随"也容易触发限位保护。
    std::vector<std::pair<double, double>> waypoints;
    if (o.repeat > 0) {
        const bool pitch_mode = (o.axis == "pitch");
        const double amp = pitch_mode ? o.pitch_up : o.yaw_span;
        for (int c = 0; c < o.repeat; ++c) {
            waypoints.push_back(pitch_mode ? std::make_pair(0.0, +amp) : std::make_pair(+amp, 0.0));
            waypoints.push_back({0.0, 0.0});
        }
        std::printf("往复轴：%s，幅度 %.1f°\n", pitch_mode ? "pitch" : "yaw", amp);
    }
    const double ys = o.yaw_span;
    const double ps = o.pitch_up; // 向上用 up
    const double m = std::max(2.0, o.move_deg);
    auto ladder = [&](double from, double to, bool yaw_axis) {
        const double n = std::max(1.0, std::ceil(std::abs(to - from) / m));
        for (int k = 1; k <= static_cast<int>(n); ++k) {
            const double v = from + (to - from) * k / n;
            waypoints.push_back(yaw_axis ? std::make_pair(v, 0.0) : std::make_pair(0.0, v));
        }
    };
    for (int c = 0; o.repeat == 0 && c < o.cycles; ++c) {
        ladder(0.0, +ys, true);
        ladder(+ys, -ys, true);
        ladder(-ys, 0.0, true);
        ladder(0.0, +o.pitch_up, false);
        ladder(+o.pitch_up, -o.pitch_down, false);
        ladder(-o.pitch_down, 0.0, false);
        // 斜向：yaw 与 pitch 同时走
        const double n = std::max(1.0, std::ceil(ys / m));
        for (int k = 1; k <= static_cast<int>(n); ++k) {
            waypoints.push_back({ys * k / n, ps * k / n});
        }
        for (int k = 1; k <= static_cast<int>(n); ++k) {
            waypoints.push_back({ys - 2 * ys * k / n, ps - 2 * ps * k / n});
        }
        ladder(-ys, 0.0, true);
        ladder(0.0, 0.0, false);
    }

    double prev_yaw = yaw0, prev_pitch = pitch0;
    double max_cmd_rate = 0, max_meas_rate = 0, sum_sq_err = 0;
    int samples = 0;
    int valid_cycles = 0, invalid_cycles = 0;
    std::printf("\n%-4s %8s %8s %12s %12s %10s\n", "#", "目标Y", "目标P", "命令峰值(°/s)",
                "实测峰值(°/s)", "到位误差°");
    for (std::size_t wi = 0; wi < waypoints.size(); ++wi) {
        // repeat 模式：目标相对"当前实测位置"，这样每轮都是"从脚下走 amp 度"，
        // 不会因为上一轮没完全到位而把这一轮的参考吃掉（之前的 bug）。
        // 普通扫描模式仍然按起始姿态的绝对偏移走。
        double ty, tp;
        if (o.repeat > 0) {
            ty = prev_yaw + std::clamp(waypoints[wi].first, -ys, ys);
            tp = prev_pitch + std::clamp(waypoints[wi].second, -o.pitch_down, o.pitch_up);
        } else {
            ty = yaw0 + std::clamp(waypoints[wi].first, -ys, ys);
            tp = pitch0 + std::clamp(waypoints[wi].second, -o.pitch_down, o.pitch_up);
        }

        // 让 MPC 把"从当前位置到目标"规划成一条轨迹（参考=目标常值）
        // 注意：MPC 内部全是弧度；这里的 ty/prev_yaw 是度，必须换算
        std::vector<double> ref_y(cfg.horizon, (ty - prev_yaw) * kDeg);
        std::vector<double> ref_p(cfg.horizon, (tp - prev_pitch) * kDeg);
        std::vector<double> u;
        yaw_axis.solve(0.0, ref_y, u);
        const auto ytrace = yaw_axis.trace();
        pitch_axis.solve(0.0, ref_p, u);
        const auto ptrace = pitch_axis.trace();

        // 播放这条轨迹（按 dt 逐步喂给链路）
        const int steps = cfg.horizon;
        double peak_cmd = 0, peak_meas = 0;
        double clip_y = 0.0, clip_p = 0.0;
        double last_meas_y = prev_yaw, last_meas_t = now_s();
        for (int k = 0; k < steps; ++k) {
            double rate_y = ytrace.rate[k] / kDeg;
            double rate_p = ptrace.rate[k] / kDeg;
            if (o.rate_limit > 0.0) {
                // 统一钳速：用钳过的速度重新积分角度，保持"路径一致、速度峰值一致"，
                // 这样两组的差别只剩加速度形状（jerk），不会被"一组更快"混淆。
                rate_y = std::clamp(rate_y, -o.rate_limit, o.rate_limit);
                rate_p = std::clamp(rate_p, -o.rate_limit, o.rate_limit);
                clip_y += rate_y * cfg.dt;
                clip_p += rate_p * cfg.dt;
            }
            const double ang_y =
                o.rate_limit > 0.0 ? prev_yaw + clip_y : prev_yaw + ytrace.angle[k] / kDeg;
            const double ang_p =
                o.rate_limit > 0.0 ? prev_pitch + clip_p : prev_pitch + ptrace.angle[k] / kDeg;
            cmd_yaw.store(ang_y);
            cmd_pitch.store(ang_p);
            cmd_yaw_rate.store(o.rate_ff ? rate_y : 0.0);
            cmd_pitch_rate.store(o.rate_ff ? rate_p : 0.0);
            peak_cmd = std::max(peak_cmd, std::hypot(rate_y, rate_p));

            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            double my = 0, mp = 0, gy = 0;
            {
                std::lock_guard<std::mutex> lock(mu);
                my = snap.yaw;
                mp = snap.pitch;
                gy = snap.gyro;
            }
            const double t = now_s();
            // 实测角速度用陀螺模长（deg/s）。对姿态做差分在 10 ms 采样下噪声太大，
            // 会冒出 1000°/s 的假峰（实测过）。
            const double meas_speed = gy / kDeg;
            const double cmd_speed = std::hypot(rate_y, rate_p);
            peak_meas = std::max(peak_meas, meas_speed);
            csv << t << ',' << ang_y << ',' << my << ',' << rate_y << ',' << meas_speed << ','
                << ang_p << ',' << mp << ',' << rate_p << ',' << cmd_speed << ',' << gy << '\n';
            if (std::isfinite(cmd_speed)) {
                const double e = cmd_speed - meas_speed;
                sum_sq_err += e * e;
                ++samples;
            }
        }
        // 停留
        const auto t_end = now_s() + o.dwell_s;
        while (now_s() < t_end)
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        double final_y = 0, final_p = 0;
        {
            std::lock_guard<std::mutex> lock(mu);
            final_y = snap.yaw;
            final_p = snap.pitch;
        }
        const double err = std::hypot(final_y - ty, final_p - tp);
        // 逐周期有效性：位置环若掉线（开关松了），误差会接近整个幅度 → 记为无效
        const double amp =
            std::max(std::fabs(waypoints[wi].first), std::fabs(waypoints[wi].second));
        if (amp > 5.0 && err > 0.4 * amp) {
            ++invalid_cycles;
            std::printf("%-4zu %8.2f %8.2f %9.1f°/s %9.1f°/s %9.2f  <- 无效(疑似掉出 ABSOLUTE)\n",
                        wi, ty, tp, peak_cmd, peak_meas, err);
            prev_yaw = final_y;
            prev_pitch = final_p;
            continue;
        }
        ++valid_cycles;
        std::printf("%-4zu %8.2f %8.2f %9.1f°/s %9.1f°/s %9.2f\n", wi, ty, tp, peak_cmd, peak_meas,
                    err);
        max_cmd_rate = std::max(max_cmd_rate, peak_cmd);
        max_meas_rate = std::max(max_meas_rate, peak_meas);
        prev_yaw = final_y;
        prev_pitch = final_p;
    }

    // 回原位并撤销
    cmd_yaw.store(yaw0);
    cmd_pitch.store(pitch0);
    cmd_yaw_rate.store(0.0);
    cmd_pitch_rate.store(0.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    armed.store(false);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    stop.store(true);
    link_thread.join();

    std::printf("\n命令角速度峰值 %.1f°/s，实测峰值 %.1f°/s\n", max_cmd_rate, max_meas_rate);
    if (samples > 0)
        std::printf("速度跟踪误差 RMS：%.1f°/s（%d 个样本）\n", std::sqrt(sum_sq_err / samples),
                    samples);
    std::printf("有效周期 %d，无效周期 %d\n", valid_cycles, invalid_cycles);
    std::printf("CSV -> %s\n", o.csv.c_str());
    std::fflush(stdout);
    return 0;
}