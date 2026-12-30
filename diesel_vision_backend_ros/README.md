# diesel_vision_backend_ros

哨兵用 ROS 2 薄壳，核心算法在兄弟包 `diesel_vision_backend`。本包只负责：

- 订阅 `VisionObservationArray`；
- 调用 `AimPipeline`；
- 通过 TF 把目标转换到 `map`；
- 发布 `VisionTargetArray`；
- 哨兵才订阅并消费 `autonomy/intent`；该订阅以 onboard 接口包提供 `AutonomyIntent` 为条件，接口包暂未提供时自动关闭，其余功能不受影响。

## 依赖

- ROS 2 Humble：`rclcpp`、`rclcpp_components`、`std_msgs`、`geometry_msgs`、
  `tf2`、`tf2_ros`
- `diesel_ros_interfaces_onboard`
- `diesel_vision_backend`

## 构建

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select diesel_vision_backend diesel_vision_backend_ros \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

步兵/重装只构建核心包：

```bash
colcon build --packages-select diesel_vision_backend
```

## 参数

见仓库根 `README.md` 的“可选哨兵 ROS 薄壳参数”。
