# 工控机 Codex 调试上下文

更新时间：2026-07-10

这份文件给工控机上的 Codex 或现场调试者使用。当前仓库是移动双臂 + 腰部 + Pico 遥操作的集成状态，重点是先在真机上安全验证 W3 CAN、腰部钛虎机、双臂达妙、电机标定、Pico 输入和笛卡尔控制链路。

## 当前总体状态

- 工作空间根目录：`/home/lhp/ros2_ws`
- 源码根目录：`/home/lhp/ros2_ws/src`
- 真机入口：`eiriarm_bringup/launch/real_robot.launch.py`
- 默认真机模型：`model:=waist_dual_arm`
- W3 CAN 桥包：`W3_ROBOT/w3_robot_bridge`
- 双臂达妙：W3 can0/can1
- 腰部钛虎：W3 can2，位置模式
- 真机双臂标定/摩擦默认读取：
  - `/home/lhp/ros2_ws/src/ros2_ws_config/joint_offsets_dual.yaml`
  - `/home/lhp/ros2_ws/src/ros2_ws_config/friction_model.yaml`

## 重要安全原则

1. 先确认 CAN 和状态反馈，再启动控制器。
2. 首次上电不要直接大幅 readypose 或遥操作，先小幅命令。
3. 腰部钛虎机不是达妙 MIT 模式，不下发 kp/kd/力矩，只下发位置模式命令。
4. can2 钛虎机不会自动反馈，硬件接口每周期手动查询反馈；如果启动时收不到腰部反馈，会激活失败，不会盲目下发。
5. 真机前必须核对 `W3_ROBOT/w3_robot_bridge/config/motor_config/can2/can2_id*.yaml` 里的 `gear_ratio`、`zero_offset`、`direction` 是否符合实际腰部。

## 构建

```bash
cd /home/lhp/ros2_ws
colcon build --packages-select w3_robot_bridge eiriarm_controllers eiriarm_mujoco eiriarm_bringup
source install/setup.bash
```

如果工控机是刚拉代码，建议先完整构建一次：

```bash
cd /home/lhp/ros2_ws
colcon build
source install/setup.bash
```

## 真机启动流程

### 终端 1：配置 CAN 并启动 W3 bridge

```bash
cd /home/lhp/ros2_ws
source install/setup.bash

sudo ip link set can0 down 2>/dev/null; sudo ip link set can0 type can bitrate 1000000 dbitrate 5000000 fd on; sudo ip link set can0 up
sudo ip link set can1 down 2>/dev/null; sudo ip link set can1 type can bitrate 1000000 dbitrate 5000000 fd on; sudo ip link set can1 up
sudo ip link set can2 down 2>/dev/null; sudo ip link set can2 type can bitrate 1000000; sudo ip link set can2 up

ros2 launch eiriarm_bringup bridge.launch.py
```

检查 W3 状态：

```bash
ros2 topic hz /w3_robot_bridge_node/state
ros2 topic echo /w3_robot_bridge_node/state
```

### 终端 2：启动真机控制

推荐带 GUI mirror：

```bash
cd /home/lhp/ros2_ws
source install/setup.bash
ros2 launch eiriarm_bringup real_robot.launch.py use_gui:=true
```

无 GUI：

```bash
ros2 launch eiriarm_bringup real_robot.launch.py use_gui:=false
```

回退旧纯双臂模型：

```bash
ros2 launch eiriarm_bringup real_robot.launch.py model:=dual_arm use_gui:=true
```

## W3 腰部硬件接口

新增文件：

- `eiriarm_controllers/src/w3_waist_hardware_interface.cpp`
- `eiriarm_controllers/include/eiriarm_controllers/w3_waist_hardware_interface.hpp`
- `eiriarm_controllers/w3_waist_hardware_interface.xml`
- `eiriarm_controllers/config/waist_dual_arm_ros2_control.urdf.xacro`
- `eiriarm_controllers/config/waist_real_controllers.yaml`

真机腰部映射：

- `joint1` -> can2 slot 0
- `joint2` -> can2 slot 1
- `waist_pitch_joint` -> can2 slot 2
- `waist_yaw_joint` -> can2 slot 3

控制特性：

- 默认 50 Hz
- 每周期发送 `MODE_GET_POSITION` 查询，再发送 `MODE_SET_POSITION`
- 激活时先查询当前位置并保持当前位置
- 停用时发送 `MODE_BRAKE`
- `waist_position_controller` 的 kp/kd 仅用于统一控制接口，真机硬件接口不把 kp/kd 下发给钛虎

## 腰部控制话题

`waist_position_controller` 订阅：

- `/waist_controller/planar_target`：`geometry_msgs/msg/PointStamped`，用 `point.x` 和 `point.z` 解 `joint1/joint2`
- `/waist_controller/planar_state`：当前平面解状态反馈
- `/waist_controller/joint_command`：`trajectory_msgs/msg/JointTrajectory`
- `/waist_controller/pitch_axis`：`std_msgs/msg/Float64`，右摇杆控制 torso pitch
- `/waist_controller/yaw_axis`：`std_msgs/msg/Float64`，右摇杆控制 waist yaw
- `/waist_controller/tracker_pose` 和 `/waist_controller/grip_active`：保留接口，但目前现场主要使用摇杆控制

左手摇杆控制 `joint1/joint2` 的 x-z 平面目标，并由 `waist_pitch_joint` 做 pitch 补偿。右手摇杆控制 `waist_yaw_joint` 和 torso pitch。

## Pico/XR 遥操作

Pico SDK 发送端在 conda 环境 `pico_remote` 运行：

```bash
conda activate pico_remote
python /home/lhp/ros2_ws/install/eiriarm_controllers/lib/eiriarm_controllers/pico_xr_udp_sender \
  --host 127.0.0.1 \
  --port 15050
```

ROS 端桥：

```bash
cd /home/lhp/ros2_ws
source install/setup.bash
ros2 run eiriarm_controllers pico_arm_angle_bridge \
  --left-tracker-serial <LEFT_TRACKER_SERIAL> \
  --right-tracker-serial <RIGHT_TRACKER_SERIAL>
```

常用可选项：

```bash
--arm-rotation-mode yaw_only
--arm-rotation-mode none
--arm-delta-frame torso
--arm-delta-frame base
--waist-planar-x-sign -1
--waist-planar-z-sign -1
--waist-yaw-joystick-sign -1
--waist-pitch-joystick-sign -1
```

当前默认手臂增量在 `torso_link` 下解释。这样腰部 yaw 旋转后，手柄前后仍对应 torso 前后。

Grip 逻辑：

- 左/右 grip 按住：激活对应手臂遥操作
- 松开 grip：立刻保持当前末端状态，下一次 grip 重新建立基准
- B 键：切到 joint position，回 readypose，再切回 Cartesian

B 键 / `go_home --pose readypose` 当前双臂姿态：

- `joint_3 = -60 deg`
- `joint_4 = -90 deg`
- `joint_6 = -60 deg`
- 其他手臂关节为 0
- 腰部 B 键 ready pose 保持：`joint1=45deg, joint2=90deg, waist_pitch=135deg, waist_yaw=0`

## 笛卡尔控制器

主要接口：

- `/cartesian_position_controller/left_target_pose`
- `/cartesian_position_controller/right_target_pose`
- `/cartesian_position_controller/left_target_trajectory`
- `/cartesian_position_controller/right_target_trajectory`
- `/cartesian_position_controller/left_delta_trajectory`
- `/cartesian_position_controller/right_delta_trajectory`
- `/cartesian_position_controller/left_cartesian_state`
- `/cartesian_position_controller/right_cartesian_state`

`left_target_pose/right_target_pose`：

- 类型：`geometry_msgs/msg/PoseStamped`
- 即时目标，会中断正在执行的插值

`left_target_trajectory/right_target_trajectory`：

- 类型：`trajectory_msgs/msg/MultiDOFJointTrajectory`
- 使用第一个 `points[0].transforms[0]` 作为绝对目标位姿
- 使用 `points[0].time_from_start` 作为插值时间
- 按 `cartesian_interpolation_rate` 采样，默认 50 Hz

`left_delta_trajectory/right_delta_trajectory`：

- 类型：`trajectory_msgs/msg/MultiDOFJointTrajectory`
- 第一个 transform 是相对当前末端的增量
- `header.frame_id` 为空、`ee`、`tool` 或对应末端 frame 时，增量按当前末端局部坐标解释
- `header.frame_id: torso_link` 时，增量按 torso 坐标解释

右手末端沿自身局部 X 移动 5 cm，用 1 秒完成：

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

如果要相对躯干方向移动，把 `frame_id` 改成 `torso_link`。

## 仿真启动

带腰部仿真：

```bash
cd /home/lhp/ros2_ws
source install/setup.bash
ros2 launch eiriarm_bringup system.launch.py \
  model:=waist_dual_arm \
  controller_type:=cartesian_position
```

纯双臂仿真仍可用：

```bash
ros2 launch eiriarm_bringup system.launch.py controller_type:=cartesian_position
```

## 常见现场排查

CAN 口：

```bash
ip -details link show can0 can1 can2
ros2 topic hz /w3_robot_bridge_node/state
ros2 topic echo /w3_robot_bridge_node/state
```

控制器：

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
```

笛卡尔状态：

```bash
ros2 topic echo /cartesian_position_controller/right_cartesian_state
ros2 topic echo /cartesian_position_controller/left_cartesian_state
```

腰部状态：

```bash
ros2 topic echo /waist_controller/planar_state
```

Pico 输入桥状态：

```bash
ros2 topic echo /pico_arm_angle_bridge/vr_input_status
```

## 当前已知注意点

- 舒适区协调层已经清掉，当前保留低层独立控制：双臂 Cartesian、腰部 planar/yaw/pitch、Pico bridge。
- 笛卡尔控制器会读取腰部 state joints，让 FK/IK 感知当前腰部姿态，但双臂控制器不直接命令腰部。
- 真机腰部由钛虎机位置模式控制，不能按仿真的高 kp/kd 理解。
- 工控机上如果 W3 can2 的 gear/zero/sign 不对，会表现为腰部角度方向或幅度错误，先改 W3 can2 YAML，不要先改控制器算法。
- 所有大动作先在仿真或小范围真机动作验证，再接 Pico 大幅遥操作。

