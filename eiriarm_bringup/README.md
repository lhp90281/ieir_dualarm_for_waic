# EiriArm Bringup 使用手册

`eiriarm_bringup` 是 EiriArm 双臂系统的主入口，负责把 USB-CAN 桥、`ros2_control`、控制器、夹爪、MuJoCo 仿真/真机面板、回零、示教录制和回放串起来。

这个工作区当前提供的是底层控制与工具链，不提供 MoveIt 风格的全局规划。笛卡尔控制器只做当前位姿附近的逆解和关节插值，不做避障、不做路径搜索、不做碰撞检测。需要规划时应在外部规划器中生成轨迹，再通过这里的关节位置接口执行。

---

## 目录

- [EiriArm Bringup 使用手册](#eiriarm-bringup-使用手册)
  - [目录](#目录)
  - [1. 编译与环境](#1-编译与环境)
  - [2. 真机启动](#2-真机启动)
    - [终端 1：启动 USB-CAN 桥](#终端-1启动-usb-can-桥)
    - [终端 2：启动真机控制端](#终端-2启动真机控制端)
  - [3. 控制器模式](#3-控制器模式)
  - [4. 关节位置控制](#4-关节位置控制)
  - [5. 笛卡尔逆解控制](#5-笛卡尔逆解控制)
  - [6. 回零](#6-回零)
  - [7. 示教录制与回放](#7-示教录制与回放)
    - [录制](#录制)
    - [回放](#回放)
  - [8. MuJoCo 仿真](#8-mujoco-仿真)
  - [9. MuJoCo 真机显示/编辑面板](#9-mujoco-真机显示编辑面板)
  - [10. 双机遥操作](#10-双机遥操作)
    - [启动拓扑](#启动拓扑)
    - [无力反馈模式](#无力反馈模式)
    - [力反馈模式（实验性，不建议使用）](#力反馈模式实验性不建议使用)
    - [安全参数](#安全参数)
    - [直接运行节点](#直接运行节点)
    - [外力估计观测](#外力估计观测)
  - [11. 夹爪](#11-夹爪)
  - [12. 关节零点标定](#12-关节零点标定)
    - [hard-stop 标定](#hard-stop-标定)
    - [当前姿态设为零位](#当前姿态设为零位)
    - [标定后验证](#标定后验证)
  - [13. 摩擦辨识与重力补偿调参（不建议使用，需要拆除电机独立标定，不能整臂标定）](#13-摩擦辨识与重力补偿调参不建议使用需要拆除电机独立标定不能整臂标定)
  - [14. 主要文件](#14-主要文件)
  - [15. 故障排查](#15-故障排查)
    - [找不到串口](#找不到串口)
    - [电机没有状态](#电机没有状态)
    - [单电机不能使能/失能，启动失败](#单电机不能使能失能启动失败)
    - [重力补偿下机械臂乱动，补偿不正确](#重力补偿下机械臂乱动补偿不正确)
    - [控制器切换失败](#控制器切换失败)
    - [录制时机械臂动不了](#录制时机械臂动不了)
    - [MuJoCo 面板按 `E` 后 slider 被拉回](#mujoco-面板按-e-后-slider-被拉回)
    - [笛卡尔目标不动](#笛卡尔目标不动)

---

## 1. 编译与环境

```bash
cd ~/ros2_ws
colcon build
source install/setup.bash
```

常用开发时可以只编译相关包：

```bash
colcon build --packages-select w3_robot_bridge eiriarm_controllers eiriarm_mujoco eiriarm_bringup
source install/setup.bash
```

如果启动后提示找不到新 launch 或新可执行文件，通常是忘了重新 `source install/setup.bash`。

---

## 2. 真机启动

真机启动分两个终端。这样 CAN 串口日志和控制器日志不会互相淹没，排查问题更清楚。

### 终端 1：启动 W3 CAN 桥

启动前确认 CAN 口已经配置好：

```bash
sudo ip link set can0 down 2>/dev/null; sudo ip link set can0 type can bitrate 1000000 dbitrate 5000000 fd on; sudo ip link set can0 up
sudo ip link set can1 down 2>/dev/null; sudo ip link set can1 type can bitrate 1000000 dbitrate 5000000 fd on; sudo ip link set can1 up
sudo ip link set can2 down 2>/dev/null; sudo ip link set can2 type can bitrate 1000000; sudo ip link set can2 up
```

```bash
source install/setup.bash
ros2 launch eiriarm_bringup bridge.launch.py
```

`bridge.launch.py` 启动：

- `w3_robot_bridge_node`：W3 CAN 桥，提供 `/w3_robot_bridge_node/commands` 和 `/w3_robot_bridge_node/state`

默认电机配置：

```bash
src/W3_ROBOT/w3_robot_bridge/config/w3_params.yaml
```

### 终端 2：启动真机控制端

日常强烈建议启动 MuJoCo GUI 面板。它默认是 mirror 模式，可以实时看到真机姿态，也可以用快捷键切控制器、回零、进入 slider 编辑并下发目标，调试时比纯命令行安全直观。

推荐启动：

```bash
source install/setup.bash
ros2 launch eiriarm_bringup real_robot.launch.py use_gui:=true
```

最小无 GUI 启动：

```bash
source install/setup.bash
ros2 launch eiriarm_bringup real_robot.launch.py use_gui:=false
```

默认行为：

- `model:=waist_dual_arm`，接入 W3 can0/can1 双臂和 can2 钛虎腰部
- 双臂 `arms:=dual`
- 启动 `robot_state_publisher`
- 启动 `controller_manager`
- 激活 `joint_state_broadcaster`
- 激活 `gravity_compensation_controller`
- 加载但不激活 `joint_position_controller`
- 加载 `waist_position_controller`，真机腰部启动时保持当前反馈位置
- 加载但不激活 `cartesian_position_controller`
- 启动并自动标定双夹爪
- 默认不启动 MuJoCo GUI；建议日常显式加 `use_gui:=true`

如果只想回到旧的纯双臂真机流程：

```bash
ros2 launch eiriarm_bringup real_robot.launch.py model:=dual_arm use_gui:=true
```

真机腰部使用 W3 can2 上的钛虎机位置模式，不走仿真里的高 `kp/kd` 模拟力矩控制：

- `joint1/joint2/waist_pitch_joint/waist_yaw_joint` 对应 can2 slot `0/1/2/3`
- 控制周期默认 `50 Hz`
- 每个周期手动发送一次 `MODE_GET_POSITION` 查询反馈，再发送 `MODE_SET_POSITION` 位置命令
- 停用控制器时发送 `MODE_BRAKE`
- `waist_position_controller` 的 `kp/kd` 在真机硬件接口中不会下发给钛虎机，只保留给统一控制器接口使用

真机上电前请先确认：

- `src/W3_ROBOT/w3_robot_bridge/config/motor_config/can2/can2_id*.yaml` 里的 `gear_ratio`、`zero_offset`、`direction` 与实际钛虎机一致
- can2 有连续反馈：`ros2 topic echo /w3_robot_bridge_node/state`
- 第一次测试先小范围移动腰部，不要直接发布大幅 readypose 或遥操作命令

常用参数：

| 参数 | 默认 | 说明 |
|---|---:|---|
| `arms` | `dual` | `left`、`right`、`dual` |
| `controller` | `gravity` | `gravity`、`joint_position`、`cartesian_position` |
| `gripper` | `true` | 是否启动夹爪控制节点 |
| `offsets_yaml` | `/home/lhp/ros2_ws/src/ros2_ws_config/joint_offsets_dual.yaml` | 关节零位和方向标定 |
| `friction_model_yaml` | `/home/lhp/ros2_ws/src/ros2_ws_config/friction_model.yaml` | 摩擦模型 |
| `teleop_role` | `slave` | 遥操作关节位置控制增益 profile；主要保留给实验性 `force_feedback` 调试，日常无力反馈遥操作保持默认即可 |
| `teleop_gains_yaml` | 空 | 自定义 master/slave `kp_gains`、`kd_gains` profile；空值使用包内默认 |
| `use_gui` | `false` | 是否同时启动 MuJoCo 真机面板 |
| `teleop` | `false` | 是否同时启动 UDP 遥操作桥 |
| `teleop_node_role` | `slave` | 本机遥操作角色：`master` 或 `slave` |
| `teleop_peer_host` | 空 | 对端主机 IP；`teleop:=true` 时必须设置 |
| `teleop_local_port` | `15000` | 本机 UDP 接收端口 |
| `teleop_peer_port` | `15001` | 对端 UDP 接收端口 |

示例：

```bash
# 推荐：重力补偿示教模式 + MuJoCo 真机面板
ros2 launch eiriarm_bringup real_robot.launch.py use_gui:=true

# 最小启动：重力补偿示教模式，无 GUI
ros2 launch eiriarm_bringup real_robot.launch.py use_gui:=false

# 启动时直接进入关节位置控制
ros2 launch eiriarm_bringup real_robot.launch.py controller:=joint_position

# 启动时直接进入笛卡尔逆解控制
ros2 launch eiriarm_bringup real_robot.launch.py controller:=cartesian_position

# 只启动左臂，不启动夹爪
ros2 launch eiriarm_bringup real_robot.launch.py arms:=left gripper:=false

# 启动重力补偿，并打开 MuJoCo 真机显示/控制面板
ros2 launch eiriarm_bringup real_robot.launch.py use_gui:=true

# 主臂：启动真机、GUI 和无力反馈遥操作桥
ros2 launch eiriarm_bringup real_robot.launch.py \
  use_gui:=true \
  teleop:=true \
  teleop_node_role:=master \
  teleop_peer_host:=192.168.10.20 \
  teleop_local_port:=15000 \
  teleop_peer_port:=15001

# 从臂：启动真机、GUI 和无力反馈遥操作桥
ros2 launch eiriarm_bringup real_robot.launch.py \
  use_gui:=true \
  teleop:=true \
  teleop_node_role:=slave \
  teleop_peer_host:=192.168.10.10 \
  teleop_local_port:=15001 \
  teleop_peer_port:=15000

# 实验性力反馈主臂调试：加载更软的 joint_position_controller 增益，不建议日常使用
ros2 launch eiriarm_bringup real_robot.launch.py use_gui:=true teleop_role:=master
```

关机建议顺序：

1. 先在控制端终端按 `Ctrl+C`
2. 等待控制器和夹爪发送 disable
3. 再在 bridge 终端按 `Ctrl+C`

---

## 3. 控制器模式

当前主流程使用三种模式：

| 模式 | 激活控制器 | 用途 |
|---|---|---|
| `gravity` | `gravity_compensation_controller` | 默认示教、手拖、录制 |
| `joint_position` | `gravity_compensation_controller` + `joint_position_controller` | 关节轨迹执行、回零、重放、MuJoCo slider 下发 |
| `cartesian_position` | `gravity_compensation_controller` + `cartesian_position_controller` | 双臂笛卡尔目标逆解控制 |

重力补偿控制器总是作为底层补偿运行。关节位置控制器和笛卡尔控制器不直接做力矩动力学补偿，而是通过 DM MIT 五参数接口输出位置、速度、`kp`、`kd` 和前馈力矩，和真机接口保持一致。

手动查看控制器：

```bash
ros2 control list_controllers
```

手动切到关节位置控制：

```bash
ros2 control switch_controllers \
  --activate gravity_compensation_controller joint_position_controller \
  --deactivate cartesian_position_controller
```

手动切回重力补偿：

```bash
ros2 control switch_controllers \
  --activate gravity_compensation_controller \
  --deactivate joint_position_controller cartesian_position_controller
```

一般不需要手动切控制器，`go_home.launch.py`、`replay.launch.py` 和 MuJoCo 面板会自动切。

---

## 4. 关节位置控制

关节位置控制器订阅：

```bash
/joint_position_command
```

消息类型：

```bash
trajectory_msgs/msg/JointTrajectory
```

发送一个简单目标：

```bash
ros2 topic pub --once /joint_position_command trajectory_msgs/msg/JointTrajectory "{
  joint_names: [
    left_joint_0, left_joint_1, left_joint_2, left_joint_3,
    left_joint_4, left_joint_5, left_joint_6,
    right_joint_0, right_joint_1, right_joint_2, right_joint_3,
    right_joint_4, right_joint_5, right_joint_6
  ],
  points: [{
    positions: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
    velocities: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
    time_from_start: {sec: 5, nanosec: 0}
  }]
}"
```

控制参数在：

```bash
src/eiriarm_controllers/config/dual_arm_controllers.yaml
```

重点参数：

- `joint_position_controller.kp_gains`
- `joint_position_controller.kd_gains`
- `gravity_compensation_controller.gravity_gains`
- `gravity_compensation_controller.friction_gains`

仿真使用单独配置：

```bash
src/eiriarm_controllers/config/dual_arm_sim_controllers.yaml
```

仿真里的重力和摩擦系数不要直接照搬真机经验值。仿真配置默认 `gravity_gains=1.0`，并关闭真机摩擦前馈。

---

## 5. 笛卡尔逆解控制

笛卡尔控制器只支持双臂：

```bash
ros2 launch eiriarm_bringup real_robot.launch.py controller:=cartesian_position
```

控制器订阅：

```bash
/cartesian_position_controller/left_target_pose
/cartesian_position_controller/right_target_pose
/cartesian_position_controller/left_target_trajectory
/cartesian_position_controller/right_target_trajectory
/cartesian_position_controller/left_delta_trajectory
/cartesian_position_controller/right_delta_trajectory
/cartesian_position_controller/left_hand_point
/cartesian_position_controller/right_hand_point
/cartesian_position_controller/left_tracker_point
/cartesian_position_controller/right_tracker_point
/cartesian_position_controller/joint_homing
```

消息类型：

- 左右目标：`geometry_msgs/msg/PoseStamped`
- 左右插值目标：`trajectory_msgs/msg/MultiDOFJointTrajectory`，只使用第一个 `points[0].transforms[0]` 作为目标位姿，`points[0].time_from_start` 作为插值时间；控制器会从当前 FK 位姿开始按 `cartesian_interpolation_rate`，默认 `50 Hz`，生成中间笛卡尔目标再走原有 IK
- 左右增量插值目标：`trajectory_msgs/msg/MultiDOFJointTrajectory`，发到 `left_delta_trajectory/right_delta_trajectory`；第一个 transform 表示相对当前末端的增量，`time_from_start` 表示插值时间。`header.frame_id` 为空、`ee`、`tool` 或对应末端 frame 时，增量按当前末端局部坐标解释；写 `torso_link` 时按 torso 坐标解释
- hand/tracker 点：`geometry_msgs/msg/PointStamped`，支持 `base_footprint`、`base_link`、`torso_link` 等 URDF frame；只在 `enable_arm_angle_control=true` 时用于计算标量臂角误差，不作为 link 位置目标
- homing：`std_msgs/msg/String`，值为 `left`、`right` 或 `both`

插值目标示例，2 秒移动到指定末端位姿：

```bash
ros2 topic pub --once /cartesian_position_controller/right_target_trajectory \
  trajectory_msgs/msg/MultiDOFJointTrajectory "{
    header: {frame_id: torso_link},
    joint_names: [right_attachment_point],
    points: [{
      transforms: [{
        translation: {x: 0.35, y: -0.20, z: 0.05},
        rotation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
      }],
      time_from_start: {sec: 2, nanosec: 0}
    }]
  }"
```

增量插值示例，右手末端沿当前末端局部 X 方向移动 5cm，用 1 秒完成；四元数全零会被控制器当成“不改变姿态”：

```bash
ros2 topic pub --once /cartesian_position_controller/right_delta_trajectory \
  trajectory_msgs/msg/MultiDOFJointTrajectory "{
    header: {frame_id: right_attachment_point},
    points: [{
      transforms: [{
        translation: {x: 0.05, y: 0.0, z: 0.0},
        rotation: {x: 0.0, y: 0.0, z: 0.0, w: 0.0}
      }],
      time_from_start: {sec: 1, nanosec: 0}
    }]
  }"
```

如果想让增量永远相对躯干方向，例如 torso 前方 5cm，把 `header.frame_id` 改成 `torso_link`。

它发布：

```bash
/cartesian_position_controller/left_cartesian_state
/cartesian_position_controller/right_cartesian_state
/cartesian_position_controller/left_arm_angle_debug
/cartesian_position_controller/right_arm_angle_debug
/cartesian_position_controller/feedback
/cartesian_position_controller/homing_status
```

键盘控制：

```bash
ros2 run eiriarm_controllers cartesian_keyboard_control
```

键盘映射：

- 末端位置：`W/S` 控 X，`A/D` 控 Y，`Q/E` 控 Z
- 末端姿态：小键盘 `8/2` pitch，`4/6` roll，`7/9` yaw
- `Tab` 切换左臂、右臂、双臂；`+/-` 调步长；`R` 触发关节回零

注意：

- 这里没有路径规划。
- 每次收到目标位姿后，控制器用当前关节附近的 IK 求解目标关节位姿。
- 求出目标后做关节空间插值，速度由 `position_interpolation_speed` 限制。
- 不做碰撞检测，不绕障，不保证远距离目标可达。

IK 参数在：

```bash
src/eiriarm_controllers/config/dual_arm_controllers.yaml
src/eiriarm_controllers/config/cartesian_position_controller.yaml
```

常用参数：

- `left_ee_frame`
- `right_ee_frame`
- `ik_max_iter`
- `ik_eps`
- `ik_damping`
- `ik_dt`
- `position_interpolation_speed`
- `enable_arm_angle_control`
- `k_phi`
- `phi_filter_alpha`
- `tracker_scale`
- `damping_ee`
- `damping_phi`
- `max_qdot_phi`
- `max_qdot_total`
- `left_shoulder_frame` / `right_shoulder_frame`
- `left_elbow_frame` / `right_elbow_frame`
- `left_wrist_frame` / `right_wrist_frame`

臂角控制默认关闭。开启后，末端 6D IK 仍是主任务，hand/tracker 只生成一个绕肩-腕轴的标量臂角误差，并通过末端任务零空间投影影响肘部；不会把 tracker 当作 link 的 3D 位置目标。

Pico/XR 测试时分两个进程：

```bash
# ROS 2 终端：收 UDP 并发布控制器目标
source install/setup.bash
ros2 run eiriarm_controllers pico_arm_angle_bridge \
  --left-tracker-serial PC2310BLH9020707B \
  --right-tracker-serial PC2310BLH9020740B
```

```bash
# conda 终端：读取 XR SDK 并发送 UDP
conda activate pico_remote
python /home/lhp/ros2_ws/install/eiriarm_controllers/lib/eiriarm_controllers/pico_xr_udp_sender \
  --host 127.0.0.1 \
  --port 15050
```

按住左/右 grip 激活对应手臂；松开 grip 时桥接会发布当前测量末端姿态作为保持目标，并重置下一次遥操作基准。`B` 键会临时切到关节位置控制并回到 `readypose`，完成后再切回笛卡尔控制。

腰部模型下，Pico bridge 默认把手柄位置/姿态增量解释在 `torso_link` 局部坐标系，并以 `frame_id=torso_link` 发布给笛卡尔控制器；控制器内部会用当前 Pinocchio FK 转到模型 root 后再做 IK。这样 `waist_yaw_joint` 旋转后，手柄前后仍对应 torso 前后，也方便后续视觉目标直接在 torso 下标定。grip 按下瞬间仍会查询一次 `base_link -> torso_link`，用于把当前末端状态转换成 torso 下的遥操作基准。需要临时回到旧的 base/world 增量逻辑时加 `--arm-delta-frame base`。

手臂遥操作平移增量当前默认：`--arm-delta-x-sign 1 --arm-delta-y-sign -1 --arm-delta-z-sign -1`。如果某个平移方向反了，只改对应 delta sign。

手臂末端姿态增量默认保持 roll，反向 pitch/yaw：`--arm-rotation-roll-sign 1 --arm-rotation-pitch-sign -1 --arm-rotation-yaw-sign -1`。如果某个姿态方向反了，只改对应 rotation sign。

如果只想用手柄控制末端 `xyz + yaw`，不让 roll/pitch 进入末端目标，启动 Pico bridge 时加：

```bash
--arm-rotation-mode yaw_only
```

默认 `--arm-rotation-mode full` 保持 6D 姿态遥操作；`--arm-rotation-mode none` 则只发布 xyz 平移，完全锁住末端姿态。

腰部 + 双臂低层控制直接启动 `waist_dual_arm` 笛卡尔仿真，再启动 Pico bridge：

```bash
source install/setup.bash
ros2 run eiriarm_controllers pico_arm_angle_bridge \
  --left-tracker-serial PC2310BLH9020707B \
  --right-tracker-serial PC2310BLH9020740B
```

这时左手摇杆 X/Y 会基于 `/waist_controller/planar_state` 增量发布 `/waist_controller/planar_target`，驱动 `joint1/joint2` 做 x-z 平面运动，并由 `waist_pitch_joint` 自动补偿 torso pitch。右手摇杆 X/Y 直接发布到 `/waist_controller/yaw_axis` 和 `/waist_controller/pitch_axis`，控制 `waist_yaw_joint` 和 torso pitch。

如果方向反了可加：

```bash
--waist-planar-x-sign -1
--waist-planar-z-sign -1
--waist-yaw-joystick-sign -1
--waist-pitch-joystick-sign -1
```

---

## 6. 回零

回零通过关节位置控制器执行，会自动切到 `joint_position_controller`，发布全零关节目标，然后默认切回重力补偿。

```bash
source install/setup.bash
ros2 launch eiriarm_bringup go_home.launch.py
```

慢速回零：

```bash
ros2 launch eiriarm_bringup go_home.launch.py duration:=8.0
```

Ready pose，避开双臂伸直奇异位：

```bash
ros2 launch eiriarm_bringup go_home.launch.py pose:=readypose
```

回零后保持关节位置控制，方便马上接回放：

```bash
ros2 launch eiriarm_bringup go_home.launch.py duration:=8.0 restore_gravity:=false
```

只回左臂：

```bash
ros2 launch eiriarm_bringup go_home.launch.py \
  joints:='left_joint_0 left_joint_1 left_joint_2 left_joint_3 left_joint_4 left_joint_5 left_joint_6'
```

参数：

| 参数 | 默认 | 说明 |
|---|---:|---|
| `duration` | `5.0` | 插值到目标姿态的时间 |
| `pose` | `zero` | `zero` 为全零；`readypose` 为左右 `joint_3=-60deg`、`joint_4=-90deg`、`joint_6=-60deg`，其他关节为 0 |
| `restore_gravity` | `true` | 完成后是否切回重力补偿 |
| `joints` | 空 | 空表示读取控制器中的关节列表 |
| `command_topic` | `/joint_position_command` | 轨迹命令话题 |

---

## 7. 示教录制与回放

录制和回放使用 `teach_replay`，bringup 里已经封装成 launch。

### 录制

录制前建议保持默认重力补偿模式，不要让关节位置控制器 active，否则 PD 会和手拖对抗。

```bash
ros2 launch eiriarm_bringup record.launch.py output:=recordings/demo.yaml
```

录制时拖动机械臂，按 `q` 或 `Ctrl+C` 停止并写文件。

只录左臂：

```bash
ros2 launch eiriarm_bringup record.launch.py \
  output:=recordings/left_demo.yaml \
  joints:='left_joint_0 left_joint_1 left_joint_2 left_joint_3 left_joint_4 left_joint_5 left_joint_6'
```

参数：

| 参数 | 默认 | 说明 |
|---|---:|---|
| `output` | 空 | 必填，输出 YAML |
| `rate` | `50.0` | 采样频率 |
| `joints` | 空 | 空表示录 `/joint_states` 中全部关节 |
| `max_duration` | `120.0` | 最长录制时间 |

### 回放

```bash
ros2 launch eiriarm_bringup replay.launch.py input:=recordings/demo.yaml
```

半速回放：

```bash
ros2 launch eiriarm_bringup replay.launch.py \
  input:=recordings/demo.yaml \
  time_scale:=0.5
```

录制起点离当前姿态较远时，增加进入段：

```bash
ros2 launch eiriarm_bringup replay.launch.py \
  input:=recordings/demo.yaml \
  ramp_in:=4.0
```

参数：

| 参数 | 默认 | 说明 |
|---|---:|---|
| `input` | 空 | 必填，录制 YAML |
| `time_scale` | `1.0` | 回放速度，`0.5` 为半速 |
| `ramp_in` | `2.0` | 从当前姿态插值到录制起点的时间 |
| `publish_rate` | `50.0` | 下发 setpoint 频率 |
| `command_topic` | `/joint_position_command` | 轨迹命令话题 |
| `auto_switch` | `true` | 自动切控制器 |

典型流程：

```bash
# 终端 1
ros2 launch eiriarm_bringup bridge.launch.py

# 终端 2
ros2 launch eiriarm_bringup real_robot.launch.py

# 终端 3
ros2 launch eiriarm_bringup record.launch.py output:=recordings/demo.yaml
ros2 launch eiriarm_bringup go_home.launch.py
ros2 launch eiriarm_bringup replay.launch.py input:=recordings/demo.yaml
```

---

## 8. MuJoCo 仿真

完整仿真启动：

```bash
source install/setup.bash
ros2 launch eiriarm_bringup system.launch.py
```

默认启动：

- MuJoCo 双臂模型
- 仿真用 topic-based hardware
- `joint_state_broadcaster`
- `gravity_compensation_controller`
- `joint_position_controller`

选择控制器：

```bash
# 只重力补偿
ros2 launch eiriarm_bringup system.launch.py controller_type:=gravity_compensation

# 关节位置控制
ros2 launch eiriarm_bringup system.launch.py controller_type:=joint_position

# 笛卡尔逆解控制
ros2 launch eiriarm_bringup system.launch.py controller_type:=cartesian_position
```

带腰部的新模型单独启用，不影响默认双臂模型：

```bash
ros2 launch eiriarm_bringup system.launch.py \
  model:=waist_dual_arm \
  controller_type:=cartesian_position
```

`model:=waist_dual_arm` 会额外启动 `waist_position_controller`。腰部控制输入：

- `/waist_controller/planar_target`：`geometry_msgs/msg/PointStamped`，使用 `point.x` 和 `point.z` 解 `joint1/joint2`
- `/waist_controller/tracker_pose`：`geometry_msgs/msg/PoseStamped`，由 Pico 腰部 tracker 提供姿态
- `/waist_controller/grip_active`：`std_msgs/msg/Bool`，按下时记录 tracker/腰部基准，松开保持当前位置

Pico bridge 指定腰部 tracker：

```bash
ros2 run eiriarm_controllers pico_arm_angle_bridge \
  --right-tracker-serial PA_RIGHT_ARM \
  --waist-tracker-serial PA_WAIST \
  --waist-grip-side right
```

只启动 MuJoCo：

```bash
ros2 launch eiriarm_bringup mujoco_sim.launch.py
```

只启动仿真控制器，连接已有 MuJoCo：

```bash
ros2 launch eiriarm_bringup controllers.launch.py hardware:=sim controller_type:=joint_position
```

仿真配置：

```bash
src/eiriarm_mujoco/config/simulate.yaml
src/eiriarm_mujoco/config/simulate_waist.yaml
src/eiriarm_controllers/config/dual_arm_sim_controllers.yaml
src/eiriarm_controllers/config/waist_sim_controllers.yaml
src/eiriarm_controllers/config/dual_arm_sim_ros2_control.urdf.xacro
src/eiriarm_controllers/config/waist_dual_arm_sim_ros2_control.urdf.xacro
```

仿真和真机接口已经对齐为 MIT 五参数形式：

- `/ctrl/command`：`name`、`position(q_des)`、`velocity(qd_des)`、`effort(torque_ff)`
- `/ctrl/gains`：`name`、`position(kp)`、`velocity(kd)`

这个仿真主要用于验证控制接口、轨迹、录制回放和 GUI 操作流程，不用于动力学精确训练。

---

## 9. MuJoCo 真机显示/编辑面板

真机控制端可以同时启动 MuJoCo 面板：

```bash
ros2 launch eiriarm_bringup real_robot.launch.py use_gui:=true
```

也可以单独启动面板：

```bash
ros2 launch eiriarm_bringup mujoco_panel.launch.py
```

默认模式是 `mirror_real`：

- 订阅 `/joint_states`
- MuJoCo 只显示真机姿态
- 不运行物理仿真
- 不发布 `/joint_states`

快捷键：

| 键 | 作用 |
|---|---|
| `J` | 切到 `joint_position_controller` |
| `G` | 切回重力补偿 |
| `K` | 切到 `cartesian_position_controller` |
| `H` | 切到关节位置控制并发布全零回零轨迹 |
| `E` | 切到关节位置控制，冻结当前姿态，进入 slider 编辑 |
| `S` | 下发当前 MuJoCo slider 姿态到 `/joint_position_command` |
| `C` | 取消编辑，回到 mirror |

目标编辑流程：

1. 启动真机控制端并打开 GUI
2. 按 `E`
3. 用 MuJoCo slider 调整关节角
4. 按 `S`，真机按 `trajectory_duration` 插值过去
5. 按 `C` 可取消编辑

服务接口：

```bash
ros2 service call /mujoco_panel/start_edit std_srvs/srv/Trigger {}
ros2 service call /mujoco_panel/send_target std_srvs/srv/Trigger {}
ros2 service call /mujoco_panel/cancel_edit std_srvs/srv/Trigger {}
```

调整下发插值时间：

```bash
ros2 launch eiriarm_bringup mujoco_panel.launch.py trajectory_duration:=8.0
```

---

## 10. 双机遥操作

遥操作使用两套机械臂和两台主机。两台主机的 ROS 2 图不需要互通，建议使用不同 `ROS_DOMAIN_ID`，避免 `/joint_states`、`/controller_manager` 等本地话题撞名。遥操作本身只通过 UDP 交换关节角度。

第一版只做双臂全关节关节角跟随，不做规划、不做避障、不做力传感器闭环。

### 启动拓扑

每台机器仍按真机流程先启动本机 CAN bridge：

```bash
# 每台机器终端 1
source install/setup.bash
ros2 launch eiriarm_bringup bridge.launch.py
```

然后每台机器用一个 `real_robot.launch.py` 同时启动控制器、GUI 和遥操作桥。假设：

- 主臂主机 IP：`192.168.10.10`
- 从臂主机 IP：`192.168.10.20`
- 主臂接收端口：`15000`
- 从臂接收端口：`15001`

主臂主机：

```bash
source install/setup.bash
ros2 launch eiriarm_bringup real_robot.launch.py \
  use_gui:=true \
  teleop:=true \
  teleop_node_role:=master \
  teleop_mode:=no_feedback \
  teleop_peer_host:=192.168.10.20 \
  teleop_local_port:=15000 \
  teleop_peer_port:=15001
```

从臂主机：

```bash
source install/setup.bash
ros2 launch eiriarm_bringup real_robot.launch.py \
  use_gui:=true \
  teleop:=true \
  teleop_node_role:=slave \
  teleop_mode:=no_feedback \
  teleop_peer_host:=192.168.10.10 \
  teleop_local_port:=15001 \
  teleop_peer_port:=15000
```

如果两边使用同一个端口也可以，例如都用 `local_port:=15000 peer_port:=15000`，只要防火墙允许 UDP 端口互通。

GUI 快捷键：

| 按键 | 作用 |
|---|---|
| `T` | 准备遥操作；master 会等待对端 UDP 状态，然后自动对齐到 slave 当前姿态 |
| `Y` | enable/disable 遥操作；enable 请求会通过 UDP 同步给对端 |
| `U` | 退出遥操作；两边停止遥操作并尽量恢复重力补偿 |
| `J` | 切到关节位置控制器 |
| `G` | 切到重力补偿控制器 |
| `K` | 切到笛卡尔逆解控制器 |
| `H` | 回零 |
| `E` | 进入 MuJoCo slider 编辑 |
| `S` | 下发 MuJoCo slider 目标 |
| `C` | 取消 slider 编辑 |

推荐流程：

1. 两边都启动 `bridge.launch.py`
2. 两边都启动上面的 `real_robot.launch.py ... teleop:=true use_gui:=true`
3. 在 master GUI 按 `T`，等待主臂自动对齐从臂
4. 在任意一边 GUI 按 `Y` 开始遥操作
5. 再按 `Y` 暂停遥操作并保持当前位置
6. 按 `U` 退出遥操作并恢复重力补偿

### 无力反馈模式

`mode:=no_feedback`：

- 主臂对齐阶段临时切到 `joint_position_controller`
- 对齐完成后主臂切回 `gravity_compensation_controller`
- 主臂只发送当前关节角度
- 从臂切到 `joint_position_controller` 并跟踪主臂角度
- 主臂夹爪切到 `teleop_passive`，只做 DM4310 摩擦补偿，可以用手指推动
- 从臂夹爪切到 `teleop_track`，按本机标定行程跟踪主臂夹爪开合比例

使用 GUI 时，在 master GUI 按 `T` 会自动执行下面的准备流程。命令行调试时，也可以在主臂主机执行：

```bash
ros2 service call /teleop/prepare std_srvs/srv/Trigger {}
```

等待返回成功后，可以按 `Y`，或者手动执行：

```bash
ros2 service call /teleop/toggle std_srvs/srv/Trigger {}
```

停止遥操作，任意一台机器执行即可，另一台会通过 UDP 状态自动停止：

```bash
ros2 service call /teleop/disable std_srvs/srv/Trigger {}
```

退出遥操作并恢复重力补偿：

```bash
ros2 service call /teleop/exit std_srvs/srv/Trigger {}
```

### 力反馈模式（实验性，不建议使用）

`mode:=force_feedback` 当前只保留为实验入口，不建议在真机上作为常规遥操作模式使用。推荐日常遥操作使用 `mode:=no_feedback`。

- 主臂和从臂都使用 `joint_position_controller`
- 两边互相把对端关节角作为本机目标
- 这是位置耦合式力反馈，不是基于力矩传感器的真实力反馈
- 无外力时也可能因为微小跟踪误差、网络延迟、编码器噪声和 `kp/kd` 放大而产生明显阻力或顿挫
- 死区和主从不同增益只能缓解部分问题，暂时还达不到“无外力丝滑、有外力反馈明显”的状态
- 基于电机反馈扭矩的外力估计仍处在记录和评估阶段，尚未接入闭环

如果需要做对比实验，启动命令只需要把两边的 `mode` 改成 `force_feedback`。流程仍然是：

实验时建议主臂控制端加载软增益，从臂保持默认硬增益。这个参数在 `real_robot.launch.py` 启动控制器时生效，修改后需要重启控制端：

```bash
# 主臂控制端
ros2 launch eiriarm_bringup real_robot.launch.py use_gui:=true teleop_role:=master

# 从臂控制端，teleop_role 默认就是 slave，也可以显式写出
ros2 launch eiriarm_bringup real_robot.launch.py use_gui:=true teleop_role:=slave
```

然后两边 teleop 节点都使用 `mode:=force_feedback`，再执行：

```bash
# 主臂主机
ros2 service call /teleop/prepare std_srvs/srv/Trigger {}

# 任意一台机器
ros2 service call /teleop/toggle std_srvs/srv/Trigger {}
```

默认增益文件在：

```bash
src/eiriarm_controllers/config/teleop_joint_gains.yaml
```

力反馈模式如果继续实验，只建议空载、低速、小范围测试。当前实现手感不等价于真实外力反馈；如果出现发硬、抖动或顿挫，应立即 disable，并回到 `no_feedback` 模式。

### 安全参数

| 参数 | 默认 | 说明 |
|---|---:|---|
| `rate_hz` | `50.0` | UDP 状态交换和目标下发频率 |
| `timeout` | `0.3` | 超过该时间没收到对端 UDP 包会自动 disable |
| `align_duration` | `5.0` | 主臂对齐从臂的插值时间 |
| `prepare_timeout` | `30.0` | `/teleop/prepare` 等待对端 UDP 状态的时间 |
| `max_start_error` | `0.5` | enable 前两边最大关节误差限制，单位 rad |
| `max_runtime_error` | `1.0` | 运行中最大关节误差限制，超过自动 disable |
| `max_step` | `0.03` | 每个周期目标最大变化量，单位 rad |

夹爪遥操作随 `teleop` 自动启用，仍使用同一个 UDP 频率。夹爪本地控制器当前为 `50 Hz`，主臂 ros2_control 为 `300 Hz`；夹爪没有单独升频。主臂夹爪发送的是归一化开合比例，不是 raw 电机角度，因此两边夹爪标定出的 `q_open/q_close` 可以略有不同。

夹爪摩擦补偿与机械臂重力补偿控制器保持同一口径：

```text
tau_friction = friction_gain * (sign(v) * coulomb_dir + viscous * v)
```

- 机械臂使用滤波后的实测关节速度 `v_filtered`
- 主臂夹爪 `teleop_passive` 使用滤波后的实测 DM4310 速度
- 两者都在 `|v| <= friction_deadband` 时不给摩擦前馈
- 两者都只使用 `coulomb_pos`、`coulomb_neg`、`viscous`，不直接使用 `static_pos/static_neg`

示例：

```bash
ros2 launch eiriarm_bringup teleop.launch.py \
  role:=slave \
  mode:=no_feedback \
  peer_host:=192.168.10.10 \
  local_port:=15001 \
  peer_port:=15000 \
  rate_hz:=30 \
  prepare_timeout:=30 \
  max_step:=0.015
```

### 直接运行节点

不用 launch 也可以：

```bash
ros2 run eiriarm_controllers teleop_joint_bridge \
  --role master \
  --mode no_feedback \
  --peer-host 192.168.10.20 \
  --local-port 15000 \
  --peer-port 15001
```

常见排查：

- `/teleop/enable` 提示没有 peer joint state：检查 IP、UDP 端口、防火墙、网线
- 从臂不动：确认从臂本地 `real_robot.launch.py` 已启动，且 `/controller_manager` 可用
- 夹爪不跟随：确认两边夹爪已经完成启动开合标定，且 `/gripper_controller/*/teleop_state` 有连续输出
- enable 失败提示误差过大：先重新执行主臂侧 `/teleop/align`
- UDP 网络正常但 ROS 服务无响应：检查本机是否忘了 `source install/setup.bash`

### 外力估计观测

在从臂机器上可以先跑观测脚本，不参与控制，只记录和显示：

```text
tau_residual = tau_measured - tau_gravity_scaled - tau_friction
```

这个 residual 用来判断电机反馈扭矩是否稳定，是否值得继续做基于外力估计的力反馈。

启动真机、无力反馈遥操作后，在从臂机器执行：

```bash
source install/setup.bash
ros2 run eiriarm_controllers teleop_force_observer \
  --output recordings/slave_force_observer.csv
```

只记录不弹图：

```bash
ros2 run eiriarm_controllers teleop_force_observer \
  --output recordings/slave_force_observer.csv \
  --no-plot
```

只画部分关节：

```bash
ros2 run eiriarm_controllers teleop_force_observer \
  --output recordings/slave_force_observer.csv \
  --plot-joints left_joint_0,left_joint_1,left_joint_2,right_joint_0,right_joint_1,right_joint_2
```

CSV 每个关节包含：

```text
q, v, tau_meas, tau_gravity, tau_friction, tau_comp, tau_residual
```

---

## 11. 夹爪

夹爪不是 `ros2_control` 控制器，而是独立节点，直接走 W3 bridge 的 can0/can1 slot 7。

默认随真机启动：

```bash
ros2 launch eiriarm_bringup real_robot.launch.py
```

禁用夹爪：

```bash
ros2 launch eiriarm_bringup real_robot.launch.py gripper:=false
```

命令话题：

```bash
/gripper_controller/left_gripper/command
/gripper_controller/right_gripper/command
```

命令类型：

```bash
std_msgs/msg/String
```

示例：

```bash
ros2 topic pub --once /gripper_controller/left_gripper/command std_msgs/msg/String "{data: 'open'}"
ros2 topic pub --once /gripper_controller/left_gripper/command std_msgs/msg/String "{data: 'close'}"
ros2 topic pub --once /gripper_controller/right_gripper/command std_msgs/msg/String "{data: 'close 1.5 2.0'}"
ros2 topic pub --once /gripper_controller/left_gripper/command std_msgs/msg/String "{data: 'hold'}"
```

遥操作夹爪命令由 teleop bridge 自动发送，也可以手动调试：

```bash
# 主臂夹爪：只补偿摩擦，允许手指推动
ros2 topic pub --once /gripper_controller/left_gripper/command std_msgs/msg/String "{data: 'teleop_passive'}"

# 从臂夹爪：进入连续比例跟踪
ros2 topic pub --once /gripper_controller/left_gripper/command std_msgs/msg/String "{data: 'teleop_track'}"

# 从臂夹爪目标比例，0.0=open，1.0=close
ros2 topic pub --once /gripper_controller/left_gripper/teleop_target std_msgs/msg/Float32 "{data: 0.5}"

# 观察夹爪遥操作状态：[ratio, q_motor, velocity, torque, calibrated, state]
ros2 topic echo /gripper_controller/left_gripper/teleop_state
```

键盘控制：

```bash
ros2 run eiriarm_controllers gripper_keyboard_control
```

参数在：

```bash
src/eiriarm_controllers/config/gripper_controller.yaml
```

每次启动会自动做开合标定，因为夹爪电机断电后绝对开口状态不可持久化。

---

## 12. 关节零点标定

零点标定输出 `joint_offsets_*.yaml`。真机默认读取：

```bash
/home/lhp/ros2_ws/src/ros2_ws_config/joint_offsets_dual.yaml
```

### hard-stop 标定

适用于没有零位夹具时，逐关节推到机械硬限位。

先启动 bridge：

```bash
ros2 launch eiriarm_bringup bridge.launch.py
```

左臂：

```bash
ros2 run eiriarm_controllers joint_zero_calibration \
  --mode hard-stop \
  --calibration-yaml joint_calibration_dual_left.yaml \
  --output joint_offsets_left.yaml
```

右臂：

```bash
ros2 run eiriarm_controllers joint_zero_calibration \
  --mode hard-stop \
  --calibration-yaml joint_calibration_dual_right.yaml \
  --output joint_offsets_right.yaml
```

双臂配置可合并为 `joint_offsets_dual.yaml`。标定文件中的关键字段：

- `channel`：左臂通常是 1，右臂通常是 2
- `slot`：电机槽位，臂关节为 0 到 6
- `name`：URDF 关节名
- `motor_type`：DM 电机型号
- `limit_side`：推到正限位或负限位
- `urdf_pos_at_limit`：该硬限位对应的 URDF 角度

### 当前姿态设为零位

适用于已经把机械臂摆到 URDF 零位的情况。默认 dry-run：

```bash
ros2 run eiriarm_controllers zero_at_current_pose \
  --offsets joint_offsets_dual.yaml
```

确认输出合理后写入：

```bash
ros2 run eiriarm_controllers zero_at_current_pose \
  --offsets joint_offsets_dual.yaml \
  --apply
```

常用参数：

| 参数 | 默认 | 说明 |
|---|---:|---|
| `--samples` | `50` | 每个电机平均样本数 |
| `--timeout` | `15.0` | 采样超时 |
| `--max-spread` | `0.02` | 采样期间最大允许抖动 |

### 标定后验证

启动真机后检查：

```bash
ros2 topic echo /joint_states
```

逐个手推关节，确认：

- `/joint_states.position` 在合理范围内
- 正方向和 URDF 方向一致
- 静止时没有明显跳变

如果方向反了，修改 offset YAML 中对应关节的 `axis_sign`。

---

## 13. 摩擦辨识与重力补偿调参（不建议使用，需要拆除电机独立标定，不能整臂标定）

摩擦模型文件默认读取：

```bash
/home/lhp/ros2_ws/src/ros2_ws_config/friction_model.yaml
```

摩擦辨识示例：

```bash
ros2 run eiriarm_controllers friction_identification \
  --motor-type DM4310 \
  --channel 1 \
  --slot 4 \
  --output-yaml friction_model.yaml \
  --output-dir friction_results
```

单电机摩擦补偿测试：

```bash
ros2 run eiriarm_controllers friction_compensation_demo \
  --channel 1 \
  --motor-type DM4310 \
  --slot 4 \
  --gain 0.5 \
  --model-yaml friction_model.yaml
```

真机重力补偿参数在：

```bash
src/eiriarm_controllers/config/dual_arm_controllers.yaml
```

调参建议：

1. 先保证 `joint_offsets_dual.yaml` 正确。
2. 在 `controller:=gravity` 下测试每个关节是否明显下坠或上抬。
3. 下坠则略增对应 `gravity_gains`，上抬则略减。
4. 摩擦补偿从小 gain 开始，出现震荡或自激就降低。
5. 仿真配置不要用真机摩擦经验值。

---

## 14. 主要文件

| 路径 | 说明 |
|---|---|
| `src/eiriarm_bringup/launch/bridge.launch.py` | USB-CAN 桥入口 |
| `src/eiriarm_bringup/launch/real_robot.launch.py` | 真机控制主入口 |
| `src/eiriarm_bringup/launch/system.launch.py` | MuJoCo 仿真 + 控制器 |
| `src/eiriarm_bringup/launch/mujoco_panel.launch.py` | 真机 MuJoCo 面板 |
| `src/eiriarm_bringup/launch/go_home.launch.py` | 回零 |
| `src/eiriarm_bringup/launch/record.launch.py` | 示教录制 |
| `src/eiriarm_bringup/launch/replay.launch.py` | 示教回放 |
| `src/eiriarm_controllers/config/dual_arm_controllers.yaml` | 真机控制器参数 |
| `src/eiriarm_controllers/config/dual_arm_sim_controllers.yaml` | 仿真控制器参数 |
| `src/eiriarm_controllers/config/dual_arm_ros2_control.urdf.xacro` | 真机 ros2_control URDF |
| `src/eiriarm_controllers/config/dual_arm_sim_ros2_control.urdf.xacro` | 仿真 ros2_control URDF |
| `src/eiriarm_mujoco/config/simulate.yaml` | MuJoCo 仿真配置 |
| `src/eiriarm_mujoco/config/mujoco_panel.yaml` | MuJoCo 真机面板配置 |
| `src/ros2_ws_config/joint_offsets_dual.yaml` | 当前双臂零点/方向标定 |
| `src/ros2_ws_config/friction_model.yaml` | 摩擦模型 |
| `recordings/` | 录制轨迹样例 |

---

## 15. 故障排查

### 找不到串口

```bash
ls -l /dev/ttyACM*
groups | grep dialout
```

如果 CAN 口没有状态，先检查 W3 bridge 终端和 `ip -details link show can0 can1 can2`。

### 电机没有状态

```bash
ros2 topic hz /w3_robot_bridge_node/state
ros2 topic echo /w3_robot_bridge_node/state
```

检查：

- bridge 是否已经启动
- `device:=/dev/ttyACM*` 是否正确
- 电机 ID 和 `dm_motors_eiriarm.yaml` 是否匹配
- 电机是否上电
- 下位机呼吸灯是否在闪烁，如不在闪烁，请单击下位机上的复位按钮

### 单电机不能使能/失能，启动失败

检查：

- 各个电机线材是否松动（先断电再检查，xt30 2+2接口极易松动）

### 重力补偿下机械臂乱动，补偿不正确

检查：

- 打开GUI，查看机械臂姿态是否与实际一致，如不一致，可能是太久没有上电导致零位丢失，需要重新标定，也有可能是有的ros进程没有杀干净，建议重启上下位机。

### 控制器切换失败

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
```

确认 `joint_position_controller` 和 `cartesian_position_controller` 已经 loaded。当前 `real_robot.launch.py` 在双臂模式会加载两者，默认 inactive。

### 录制时机械臂动不了

大概率是 `joint_position_controller` 仍然 active。切回重力补偿：

```bash
ros2 control switch_controllers \
  --activate gravity_compensation_controller \
  --deactivate joint_position_controller cartesian_position_controller
```

### MuJoCo 面板按 `E` 后 slider 被拉回

当前版本进入编辑模式后会暂停 mirror。如果仍出现该问题，确认已经重新编译并 source：

```bash
colcon build --packages-select eiriarm_mujoco eiriarm_bringup
source install/setup.bash
```

### 笛卡尔目标不动

检查：

- 是否 `arms:=dual`
- 是否切到了 `cartesian_position_controller`
- 目标 frame 是否合理
- 目标是否离当前位姿太远导致 IK 不收敛

再次提醒：笛卡尔控制器只做逆解，不做路径规划。
