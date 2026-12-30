# diesel_vision_backend

> **L4** · owner 角色：视觉

视觉后端：多源融合 · 跟踪 · 瞄准解算（哨兵/步兵/英雄共用）

单模型前端只识别兵种、不识局部板号时，`Observation.armor_id=-1`。
融合层保留此类观测且不按 `-1` 合并不同目标；跟踪器随后按几何关联局部板号。
`target_type` 单独承载哨兵/步兵/重装类别，不能复用板号。灯色 `Unknown` 不用于确认敌我。

消费前端逐帧 `Observation` 与队友共享目标，**不关心来源**。跟踪环是硬实时。
检测识别、PnP 与相机调试归 `diesel_vision_frontend`，本仓不链接 OpenCV / ONNX Runtime。

### Observation 接口约束（前端/队友须遵守）

- `armor_id`：**-1 未知**（单模型不识板号）/ **0..3** 已关联局部板号；其他值非法。融合层保留 -1 观测、不按 -1 合并不同目标，跟踪器按几何关联板号。
- `target_type`：目标类别（0 哨兵 / 1 步兵 / 2 重装 / -1 未知），**与板号 armor_id 分离**。
  未知/非法类别回落 **tracker 通用默认 profile**（`runtime_tracker_config` 的 radius/armor_count）。
  注意语义：`resolve_target_type()` 对未知类别返回 `1` 作为**类别键**（`Tracker::valid()`
  只接受 0..2），因此未知观测会与步兵观测互相关联；但当前 `TrackerConfig::init_profiles`
  未配置，**所有类别共用同一 fallback 几何**，不存在「按步兵半径解算哨兵」的问题。
  一旦按兵种配置 `init_profiles`，须同时把未知类别改为独立键（`-1`）并放宽 `valid()`，
  否则未知观测会被当成步兵建轨 —— 该改动牵动关联逻辑与 `test_tracker` 期望，见 decision.md。
- `armor_color`：灯色（0 蓝 / 1 红 / 2 Unknown），前端传入；**Unknown 不确认敌我**。
- `confidence`：须落在 **[0,1]**，越界/非有限按非法拒收。
- 板号不得当类别用；类别缺失不假装是步兵。

---

## 快速开始

> 后端库 + 无硬件测试已可构建；控制链路只在台架验证过，未接整机。

```bash
# 1. 拉取（仓齐备后改为从元仓 diesel_ws 一键拉取）
git clone git@github.com:ZQU-Foray/diesel_vision_backend.git
cd diesel_vision_backend

# 2. 哨兵环境依赖安装（核心包 + ROS 薄壳包）
rosdep install -y -r --from-paths diesel_vision_backend diesel_vision_backend_ros \
  --ignore-src --rosdistro humble
# 步兵/重装环境只安装核心包依赖，不拉取 onboard/tf2 等哨兵薄壳依赖
# rosdep install -y -r --from-paths diesel_vision_backend --ignore-src --rosdistro humble

# 3. 构建核心库（步兵/重装，不使用 ROS 运行时）
colcon build --symlink-install --packages-select diesel_vision_backend \
  --cmake-args -DCMAKE_BUILD_TYPE=Release

# 3b. 构建哨兵薄壳：独立 package diesel_vision_backend_ros
#     依赖 rclcpp/rclcpp_components/std_msgs/geometry_msgs/tf2/tf2_ros/
#     diesel_ros_interfaces_onboard，先构建 onboard 包
colcon build --symlink-install --packages-select diesel_vision_backend diesel_vision_backend_ros \
  --cmake-args -DCMAKE_BUILD_TYPE=Release

# 4. 运行
# （待装配根就绪后补充）
```

## 可选哨兵 ROS 薄壳参数

核心库不依赖 ROS；哨兵薄壳通过 ROS 参数接收标定和台架配置，默认值保持原台架值：

- `vehicle`：默认 `sentry`；`infantry/heavy` 不订阅 `autonomy/intent`
  `autonomy/intent` 仅在 onboard 接口包提供 `AutonomyIntent` 时启用；视觉-only 接口下自动关闭
- `tracker_radius_m=0.092`、`tracker_association_gate_m=0.25`
- `handeye_rotation`（9 个数，默认单位阵）、`handeye_translation_m`（3 个数，默认 0）
- `gimbal_to_world_quaternion_wxyz`（4 个数，默认 `[1,0,0,0]`；静态 bench 参数，
  实车云台转动时必须由实时姿态/TF 提供，不能把静态值当作实时姿态）
- `field_center_x_m=0.0`、`field_center_y_m=0.0`（AIM_PREFER_ZONE_INTRUDER 的中心）
- `robot_base_frame=base_link`：AIM_PREFER_NEAREST 的距离基准；查不到时回退到观测源帧原点
- `autonomy_intent_timeout_s=0.5`：autonomy/intent 超过此时间未更新即失效
- `tf_lookup_timeout_ms=30.0`：TF 查询等待时间
- `freshness_max_frame_age_s=0.06`、`freshness_max_attitude_gap_s=0.03`、
  `freshness_max_command_age_s=0.055`、`freshness_attitude_time_offset_s=0.0`、
  `freshness_max_attitude_receive_age_ms=100.0`
- `output_source_frame`：默认空（使用观测 header）；手眼或姿态不是单位值时必须在
  启动时显式指定 TF 源帧，否则启动报错

## 依赖

| 类型 | 依赖 |
|---|---|
| **自研仓** | X2、L1、L2、L3（`diesel_vision_frontend` 提供 `Observation`）、L4 |
| **第三方** | Eigen3 · 弹道解算库（自研，队友实现） |

本仓不链接 OpenCV / ONNX Runtime：检测与 PnP 在前端完成。

## 接口

### ⚠️ BREAKING：公共头路径迁移（本 PR 引入）

15 个公共头从 `diesel_vision_backend/*.hpp` 迁到 `diesel_vision_backend/armor/*.hpp`，**不保留转发头**。
下游按旧路径 `#include` 会**直接编译失败**，必须改成新路径：

| 旧路径 | 新路径 |
|---|---|
| `diesel_vision_backend/aim_pipeline.hpp` | `diesel_vision_backend/armor/aim_pipeline.hpp` |
| `diesel_vision_backend/aimer.hpp` | `diesel_vision_backend/armor/aimer.hpp` |
| `diesel_vision_backend/control_frame_adapter.hpp` | `diesel_vision_backend/armor/control_frame_adapter.hpp` |
| `diesel_vision_backend/freshness_policy.hpp` | `diesel_vision_backend/armor/freshness_policy.hpp` |
| `diesel_vision_backend/fusion.hpp` | `diesel_vision_backend/armor/fusion.hpp` |
| `diesel_vision_backend/gimbal_command.hpp` | `diesel_vision_backend/armor/gimbal_command.hpp` |
| `diesel_vision_backend/native_control_loop.hpp` | `diesel_vision_backend/armor/native_control_loop.hpp` |
| `diesel_vision_backend/observation.hpp` | `diesel_vision_backend/armor/observation.hpp` |
| `diesel_vision_backend/sp_association.hpp` | `diesel_vision_backend/armor/sp_association.hpp` |
| `diesel_vision_backend/target.hpp` | `diesel_vision_backend/armor/target.hpp` |
| `diesel_vision_backend/target_candidate.hpp` | `diesel_vision_backend/armor/target_candidate.hpp` |
| `diesel_vision_backend/tracked_aim.hpp` | `diesel_vision_backend/armor/tracked_aim.hpp` |
| `diesel_vision_backend/tracker.hpp` | `diesel_vision_backend/armor/tracker.hpp` |
| `diesel_vision_backend/world_aim_solver.hpp` | `diesel_vision_backend/armor/world_aim_solver.hpp` |
| `diesel_vision_backend/world_snapshot.hpp` | `diesel_vision_backend/armor/world_snapshot.hpp` |

### 控制要真下发，平台库必须是非 Release 构建

`set_control_enabled()` 在 `diesel_platform_core` 里是 `#ifndef NDEBUG` 的调试开关。
**Release 平台库下它是空实现、安全闸恒关**，`queue_control()` 一律返回 false。

此时 `NativeControlFeedback.active` 仍可能为 true（表示「瞄准有效且已武装」），但**一帧控制都不会下发**。
判断是否真在控制请用 `active && control_enabled`；被拒原因写在 `feedback.error`。
要在实机上真正下发控制，需以调试构建安装 `diesel_platform_core`。

### 统一C++后端接口

`AimPipeline` 是后端唯一入口：接收前端逐帧 `Observation`（相机系位置、板法向、局部板号、重投影误差），
在本仓完成手眼与姿态变换、时间门限、Tracker/EKF、锁定选板、预测和直瞄。
它不打开相机、不运行检测、不链接 OpenCV 或推理运行时，也不实现弹道与发射；弹道接口仍是 `world_aim_solver.hpp`。

`NativeControlLoop` 独占 USB，负责握手、心跳、时效检查、角度限速和控制撤销；启动默认只观察，
显式 arm 后才发送。当前仍按主机取帧/姿态接收时刻配对，不伪称曝光—IMU 硬件同步，也不保证硬实时验收。

| 产出 | 内容 |
|---|---|
| 云台指令 | pitch/yaw（硬实时环，100–1000 Hz） |
| 目标状态 | `AimPipelineResult.snapshot`：`WorldSnapshotData`（0/1 条 `SnapshotTrack`，带世界系位置/速度与置信度） |
| 融合计数 | `fused_count` / `fused_dropped` / `fused_merged`，供离线诊断「这帧为什么没目标」 |

当前 `aim_at()` 输出的是云台系相对指向角。RoboLink v0.2 的控制快照要求世界系目标角，因此协议适配函数必须收到有效的云台系到世界系四元数，先旋转指向向量再解出世界系 yaw/pitch（rad）；无有效姿态时拒绝组帧。时间对齐尚未实现，真实控制仍禁用。握手或状态回读前也拒绝排队；排队不证明电控接受或执行。

### 相机调试入口已迁出

海康相机取流、双模型检测、PnP 与静止相机诊断窗口归 `diesel_vision_frontend`；
本仓不再提供 `foray_auto_aim_live_debug` / `foray_world_tracker_worker` 等工具。
后端离线调试请用单元测试或由装配层喂入 `Observation` 回放。

当前离线 `Tracker` 负责单目标的连续确认、四板位置与朝向联合关联、短暂丢帧与超时重置。其输入位置和装甲板朝向必须已转到同一个稳定坐标系，并使用图像采样时间；它不负责相机/IMU 时间对齐、敌我识别或真实云台控制。仅 `Tracking` 状态可作为后续瞄准的候选，`Detecting`/`TempLost` 不表示已安全锁定。距离/朝向门限、半径和逐维初值方差由调用者注入，实机使用前必须标定和调参。

旋转目标的离线回归测试已覆盖“板绕中心运动不能被当作车体平移”：Tracker 将板位置和朝向联合送入整车 EKF，角度新息按 ±π 折返，朝向观测方差可配置。测试通过只说明合成观测下的估计行为；真实模型角点误差、同帧重复候选、误认板、半径/高度差及实机时序仍需分别验证。

`TrackerResult.diagnostics` 仅供离线诊断，区分空输入、ID、朝向、距离和时间间隔等拒绝原因；不会放宽门限，也不代表目标可安全控制。模拟器同板对照已发现模型四角相对物理外角内缩，需先校正输入契约再标定实车门限。

离线 v1 另提供 `aim_at_tracked_armor()`：用 Tracker 的整车状态、局部板号与显式预测时长计算未来板位置，再按下发时刻云台姿态转成直瞄角。它不做图像/IMU 对时、目标可见性判定、弹道或发射授权；当前仅供模拟器适配层使用，不能直接接真实电机。

### 融合层（I7）

`fuse_observations(observations, now_s, FusionConfig)` 在任何几何变换之前运行，规则按优先级固定：

1. **时间**：`stamp_s` 非有限、晚于 `now`、或早于 `now - max_age_s`（默认 100 ms）→ 丢弃；
2. **类别**：3v3 只实装装甲板，`armor_only` 时非 `TargetClass::Armor` 一律丢弃；
3. **几何**：板号必须在 0..2、位置有限且 `z > 0`、`normal_valid` 时法向必须有限；
4. **去重**：同板号且距离 < `same_armor_merge_m`（默认 0.15 m）判为同一块板，
   **自车相机优先**，同来源取置信度高者；不平均位置——平均会把两车标定误差混进来。

`build_world_snapshot(TrackerResult, stamp, max_missed_frames)` 把单目标跟踪结果转成快照轨迹：
`Lost` 不产生轨迹（`valid=false`），`Detecting` 上限 0.5，`Tracking` 由丢帧数衰减，`TempLost` 固定 0.2。
**预测帧永远不会伪装成已确认锁定**。

> 当前 Tracker 是单目标跟踪器，因此快照至多 1 条轨迹；多目标快照要等每目标一条轨迹后才有意义，
> 届时扩展 `build_world_snapshot` 的内部，消费方契约不变。

**目标源可插拔**（本仓只消费融合后的目标）：

| 来源 | 特性 |
|---|---|
| 自身相机（装甲板识别） | 高精度、低延迟、视野受限 |
| 哨兵共享态势 | 覆盖广、精度低、有延迟 |
| 队友共享 | 同上，来源可能重复 |
| 裁判系统 | 无位置，仅血量/状态 |

## 两条硬约束



### 1. 必须**过滤**友军，不只是标记友军



步兵开火由操作手授权（见 `foray_docs/algorithm_structure.md` §5），因此

**禁止把友军作为瞄准目标**。这是**过滤**——友军不得进入候选目标集，

而不是标记为「友军」后交给下游判断。



### 2. 跟踪环仍是硬实时



人在环允许端到端数百毫秒延迟，**但这不放松跟踪环**。

云台伺服仍在硬实时域（1–10 ms）：去中间件、直连 HAL、独立实时线程、禁止动态分配与锁。



## 注意



- 开火门限的作用点是本仓的**目标准入**——归属 X1 安全门，不归本仓自决

- 哨兵/步兵/英雄共用本仓代码，差异只在装配根与参数

## 上下游

| 方向 | 对象 |
|---|---|
| **上游**（本仓依赖谁） | `diesel_interfaces` · `diesel_platform` · `diesel_localization` · `diesel_vision_frontend` |
| **下游**（谁依赖本仓） | `diesel_robots` · `diesel_ws` |

## 参考

- [算法结构](https://github.com/ZQU-Foray/foray_docs/blob/main/algorithm_structure.md)
- [仓库结构](https://github.com/ZQU-Foray/foray_docs/blob/main/repository_structure.md)
- [组织贡献指南](https://github.com/ZQU-Foray/.github/blob/main/CONTRIBUTING.md)
