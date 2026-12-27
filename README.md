# 导盲犬避障（ROS 2 Jazzy）

基于 Ubuntu 24.04 与 ROS 2 Jazzy 的轻量仿真项目：虚拟激光雷达探测前方圆形障碍，决策节点在 1.0 m 内停车或右转，引导 Action 将小车带到指定目标并报告剩余距离。全部逻辑使用 Python 3.12 / rclpy，不依赖 Gazebo 或 Nav2。

## 1. 环境与构建

需要 ROS 2 Jazzy 桌面环境，包含 `rclpy`、`rviz2`、`tf2_ros`、`xacro`、`robot_state_publisher`、`rosbag2` 和 `rosidl_default_generators/runtime`。本机实测环境为 Ubuntu 24.04 + ROS 2 Jazzy。

```bash
cd ~/guide_dog_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

每次新开终端都要先执行两条 `source`（第二条的路径为 `~/guide_dog_ws/install/setup.bash`）。四个 package：

| package | 职责 |
|---|---|
| `guide_dog_interfaces` | `GuideTo.action`、`SetMode.srv` |
| `guide_dog_sim` | `base_node` 运动/TF 仿真、`radar_node` 虚拟雷达 |
| `guide_dog_core` | `guide_node` 引导、`mode_node` 模式、`decision_node` 决策 |
| `guide_dog_bringup` | launch、YAML、xacro、RViz 配置 |

## 2. 启动与节点

```bash
ros2 launch guide_dog_bringup guide_dog.launch.py
```

默认还启动 `robot_state_publisher` 和 `rviz2`；不显示 RViz 时加 `use_rviz:=false`。五个自编节点：

- `/base_node`：订阅 `/cmd_vel`，积分位姿，发布 `/odom` 和动态 TF `map→base_link`。
- `/radar_node`：每 0.1 s 用最新 `map→laser` TF 和圆障碍求交，发布 61 束、±60°、量程 0.05–4.0 m 的 `/scan`（`frame_id=laser`）。
- `/guide_node`：`/guide_to` Action 服务端，按当前位姿生成 `/guide/cmd_vel` 速度请求，反馈 `remaining_distance`。
- `/mode_node`：提供 `/set_mode`，用 `/mode` 发布 0/1；Reliable + Transient Local + Keep Last(1)。
- `/decision_node`：合并 `/scan`、`/mode`、`/guide/cmd_vel`，唯一发布最终 `/cmd_vel`。

TF 树：`map → base_link → laser`，其中机器人位姿来自 `base_node`，激光固定偏置 `(0.18, 0, 0.18)` 来自 xacro。

## 3. 接口与使用

| 接口 | 类型/方向 | 说明 |
|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan`，radar→decision | 61 束，`frame_id=laser` |
| `/cmd_vel` | `geometry_msgs/msg/Twist`，decision→base | `linear.x` 前进，`angular.z` 为负时右转 |
| `/odom` | `nav_msgs/msg/Odometry`，base→guide | `frame_id=map`，20 Hz |
| `/mode` | `std_msgs/msg/Int32`，mode→decision | 0 跟随、1 避障 |
| `/set_mode` | `guide_dog_interfaces/srv/SetMode` | 请求 `int32 mode`；响应 `bool success, string message` |
| `/guide_to` | `guide_dog_interfaces/action/GuideTo` | Goal `target_x,target_y`；Feedback `remaining_distance`；Result `success,message`，支持取消 |
| `map→base_link` | TF（动态） | 与 `/odom` 位姿同源 |
| `base_link→laser` | TF（静态） | 来自 `guide_dog.urdf.xacro` 的 `laser_joint` |

引导到 `(1.2, 0.0)`：

```bash
ros2 action send_goal /guide_to guide_dog_interfaces/action/GuideTo \
  "{target_x: 1.2, target_y: 0.0}" --feedback
```

切换模式：

```bash
ros2 service call /set_mode guide_dog_interfaces/srv/SetMode "{mode: 1}"
```

`mode_node` 与 `decision_node` 都会在模式改变时打印日志。Action 客户端可在目标执行中调用 `cancel_goal_async()`；服务端接受后立即停止速度请求，返回 `CANCELED / success=False`。

运行时可使用 `ros2 param set /decision_node <参数> <值>` 修改并立即生效的参数（初值在 `src/guide_dog_bringup/config/params.yaml`）：

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `safe_distance` | 1.0 m | 前方安全距离，必须大于 0 |
| `right_turn_speed` | 0.6 rad/s | 模式 1 遇障时右转角速度大小 |
| `command_timeout` | 0.3 s | `/guide/cmd_vel` 超过此时间未更新则输出零 |

示例：`ros2 param set /decision_node safe_distance 2.0`。修改只存在于当前进程，重启后恢复 YAML 初值。其余启动参数见 YAML；`control_rate_hz`、雷达参数、引导增益等不是本次演示的动态参数组。

决策逻辑：模式 1 且正前方 `<safe_distance` 时输出 `linear.x=0, angular.z=-right_turn_speed`；模式 0 遇障输出全零；前方安全且有新鲜引导请求时转发 `/guide/cmd_vel`，否则输出全零。避障是反应式：车右转使障碍离开前方检测扇区后会继续朝目标修正，所以可能左右摆动；不保证绕过任意障碍，后续可加入避障状态或滞回。

## 4. rosbag2 录制与回放

Jazzy 下脚本统一固定为 `sqlite3`：

```bash
# 终端 R1：先开始录制，再启动系统
bash scripts/record_demo.sh

# 终端 R2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch guide_dog_bringup guide_dog.launch.py

# 终端 R3：发送一个会到达的目标，运行数秒
ros2 action send_goal /guide_to guide_dog_interfaces/action/GuideTo \
  "{target_x: 1.2, target_y: 0.0}" --feedback
```

完成后停止 launch，再在 R1 按 Ctrl+C 让 bag 正常收尾。默认目录 `bags/guide_dog_demo`，可用 `ros2 bag info bags/guide_dog_demo` 查看。要回放时，**先停掉全部在线节点**，另开终端用仿真时间打开 RViz，再回放：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
SHARE="$(ros2 pkg prefix guide_dog_bringup)/share/guide_dog_bringup"
ros2 run rviz2 rviz2 -d "$SHARE/rviz/guide_dog.rviz" --ros-args -p use_sim_time:=true
```

```bash
bash scripts/replay_demo.sh
```

回放脚本先给 bag 路径，再显式传 `--clock 100.0`，避免 Jazzy 把路径误当成 `--clock` 的可选频率参数。回放期间 RViz 的模型、TF、LaserScan 和运动来自 bag，不是重新运行决策。

## 5. 可选进阶实验：QoS 录制对比

该实验是独立附加项，不影响主 launch。先停止主系统，再运行：

```bash
bash scripts/qos/run_qos_experiment.sh 10 200 2048
```

参数为 10 s、目标 200 Hz、每条消息 2048 个 uint64。`scripts/qos/qos_probe.py` 是独立探针，用 Reliable 发布带序号 `/qos_probe`；两路 `ros2 bag record` 用 QoS override 分别以 Reliable 和 Best Effort 订阅同一源，`qos_report.py` 从两路 bag 统计收包数和相对最高发送计数的丢帧率。结果保存在 `bags/qos_日期时间/`，不提交 Git。

本机轻量实测（10 s 目标 200 Hz、2048 words）：

| 录制订阅 QoS | 收到消息 | 相对最高发送计数 1900 的丢帧率 |
|---|---:|---:|
| `reliable` | 1896 | 0.211% |
| `best_effort` | 1897 | 0.158% |

差异只有 1 条，不能据此断言 Best Effort 更优，也不能外推到重载网络；它只说明在这台虚拟机本次轻量实验中两者都接近全部送达，丢帧率受计时、启动收尾和调度抖动影响。更高负载可试 `bash scripts/qos/run_qos_experiment.sh 10 500 4096`，无论结果如何都如实记录。

## 6. 已知限制与排错要点

- 这是二维运动学仿真：没有真实动力学、轮子转动、避障路径规划或避障记忆。
- 雷达/障碍参数来自 YAML 和 TF，RViz 中只有激光命中的橙色点，不会单独画出障碍圆柱。
- `/mode` 的 Late Joiner 依赖 Transient Local；`/scan`、`/cmd_vel` 使用默认 Reliable QoS，轻量本地仿真足够。
- 回放时若 RViz 显示 `No tf data`，先确认在线 launch 已停止、RViz 带了 `use_sim_time:=true`，并检查 `ros2 bag info` 中是否有 `/tf`、`/tf_static`、`/robot_description`。
- 若改了源码，重新 `source install/setup.bash`；只改 xacro/YAML/RViz 文件且使用安装副本时，要重建 `guide_dog_bringup` 后重启 launch。

详细验证记录见 [docs/验收记录.md](docs/验收记录.md)。
