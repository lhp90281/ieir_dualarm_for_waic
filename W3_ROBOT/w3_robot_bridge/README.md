# W3 Robot Bridge

高性能 ROS 2 (Humble) CAN FD 电机控制中转折，用于双臂 openarm 机器人。

基于达妙官方 `damiao.cpp` 驱动协议，通过 KAS-ROBOT-CANFD USB 转 CAN FD 模块控制 16 路达妙电机。

## 硬件连接

```
KAS-ROBOT-CANFDx2 (USB转CAN FD)
  ├── can0 (1M+5M CAN FD) → 左臂 8 个达妙电机 (CAN ID 1~8)
  ├── can1 (1M+5M CAN FD) → 右臂 8 个达妙电机 (CAN ID 1~8)
  ├── can2 (标准CAN 1M)   → 6 个钛虎编码器电机 (ID 1~6)
  └── can3 预留

达妙电机: CAN ID = 命令ID, 反馈ID = CAN ID + 0x10 (如 电机1→命令0x01, 反馈0x11)
钛虎电机: CAN ID = 命令ID = 回复ID
```

## 快速上手（5 步）

### 第 1 步：USB 设备权限（仅需一次）

```bash
# 创建 udev 规则
sudo tee /etc/udev/rules.d/99-usb-canfd.rules << 'EOF'
SUBSYSTEM=="usb", ATTR{idVendor}=="34b7", ATTR{idProduct}=="6877", MODE="0666"
EOF

# 生效
sudo udevadm control --reload-rules
sudo udevadm trigger
```

### 第 2 步：初始化 CAN 接口

```bash
# 每次开机后执行一次

# can0/can1: CAN FD 1M+5M (达妙电机)
sudo ip link set can0 down 2>/dev/null
sudo ip link set can0 type can bitrate 1000000 dbitrate 5000000 fd on
sudo ip link set can0 up

sudo ip link set can1 down 2>/dev/null
sudo ip link set can1 type can bitrate 1000000 dbitrate 5000000 fd on
sudo ip link set can1 up

# can2: 标准CAN 1M (钛虎电机)
sudo ip link set can2 down 2>/dev/null
sudo ip link set can2 type can bitrate 1000000
sudo ip link set can2 up

# 验证
ip -details link show can0 can1 can2
```

### 第 3 步：编译

```bash
cd ~/W3_Robot_Bridge
colcon build --packages-select w3_robot_bridge
source install/setup.bash
```

### 第 4 步：启动

```bash
ros2 launch w3_robot_bridge w3_robot_bridge.launch.py
```

看到 `MotorBridge: initialized 2 active channel(s)` 即启动成功。

### 第 5 步：使能电机 & 开始控制

```bash
# ─── 使能 ──────────────────────────────────────────
# 使能全部 16 个电机
ros2 service call /w3_robot_bridge_node/enable w3_robot_bridge/srv/EnableMotor "{channel: 255, motor_index: 255}"

# 单独使能左臂第 1 个电机
ros2 service call /w3_robot_bridge_node/enable w3_robot_bridge/srv/EnableMotor "{channel: 0, motor_index: 0}"

# 使能左臂全部 8 个电机
ros2 service call /w3_robot_bridge_node/enable w3_robot_bridge/srv/EnableMotor "{channel: 0, motor_index: 255}"

# ─── MIT 位置控制 ───────────────────────────────────
# 单电机：让左臂第1个电机转到 0.5 rad 位置
ros2 topic pub -1 /w3_robot_bridge_node/command w3_robot_bridge/msg/MotorCommand \
  "{channel: 0, motor_index: 0, mode: 3, position: 0.5, velocity: 0.0, kp: 10.0, kd: 1.0, torque: 0.0}"

# 批量群控：同时控制左臂 2 个电机（一次 ROS 调用，高效）
ros2 topic pub -1 /w3_robot_bridge_node/commands w3_robot_bridge/msg/MotorCommandArray \
  "{header: {stamp: {sec: 0, nanosec: 0}, frame_id: ''}, commands: [
    {channel: 0, motor_index: 0, mode: 3, position: 0.5,  velocity: 0.0, kp: 10.0, kd: 1.0, torque: 0.0},
    {channel: 0, motor_index: 1, mode: 3, position: -0.5, velocity: 0.0, kp: 10.0, kd: 1.0, torque: 0.0}
  ]}"

# ─── 失能 ──────────────────────────────────────────
# 单独失能
ros2 service call /w3_robot_bridge_node/disable w3_robot_bridge/srv/DisableMotor "{channel: 0, motor_index: 0}"

# 失能全部
ros2 service call /w3_robot_bridge_node/disable w3_robot_bridge/srv/DisableMotor "{channel: 255, motor_index: 255}"
```

## 钛虎编码器电机（can2）

can2 上的钛虎电机使用**标准 CAN 1M**、**命令-应答**模式，与达妙 MIT 模式完全不同。

通信协议：3 条指令，1 条回复。

| 指令 | CAN帧 | 回复 | 说明 |
|------|-------|------|------|
| 去使能 | `02` (1B) | 无 | 电机断电+抱闸，看门狗空闲时自动发送 |
| 获取位置 | `08` (1B) | `08` + 4B int32 LE | 编码器 cnt 值 |
| 设置目标位置 | `1E` + 4B int32 LE (5B) | 无 | 电机进入位置控制模式 |

位置换算公式：
```
angle (rad) = (value / 65536 / gear_ratio) × 2π × direction
value (cnt) = (angle_rad / 2π) × gear_ratio × 65536 + zero_offset
```

### 单次操作

```bash
# 去使能（刹车抱闸）
ros2 topic pub -1 /w3_robot_bridge_node/command w3_robot_bridge/msg/MotorCommand \
  "{channel: 2, motor_index: 0, mode: 4, position: 0, velocity: 0, kp: 0, kd: 0, torque: 0}"

# 获取位置（发送后电机回复 int32 LE，显示在 state 中）
ros2 topic pub -1 /w3_robot_bridge_node/command w3_robot_bridge/msg/MotorCommand \
  "{channel: 2, motor_index: 0, mode: 5, position: 0, velocity: 0, kp: 0, kd: 0, torque: 0}"

# 设置目标位置 (position=目标角度 rad)
ros2 topic pub -1 /w3_robot_bridge_node/command w3_robot_bridge/msg/MotorCommand \
  "{channel: 2, motor_index: 0, mode: 6, position: 0.1, velocity: 0, kp: 0, kd: 0, torque: 0}"
```

### 10Hz 循环控制

```bash
# ── 10Hz 设置目标位置 ──────────────────────────────────
ros2 topic pub -r 10 /w3_robot_bridge_node/command w3_robot_bridge/msg/MotorCommand \
  "{channel: 2, motor_index: 0, mode: 6, position: 0.1, velocity: 0, kp: 0, kd: 0, torque: 0}"

# ── 10Hz 获取位置 ──────────────────────────────────────
ros2 topic pub -r 10 /w3_robot_bridge_node/command w3_robot_bridge/msg/MotorCommand \
  "{channel: 2, motor_index: 0, mode: 5, position: 0, velocity: 0, kp: 0, kd: 0, torque: 0}"

# ── 10Hz 同时获取+设置位置（批量群控） ──────────────────
ros2 topic pub -r 10 /w3_robot_bridge_node/commands w3_robot_bridge/msg/MotorCommandArray \
  "{header: {stamp: {sec: 0, nanosec: 0}, frame_id: ''}, commands: [
    {channel: 2, motor_index: 0, mode: 5, position: 0, velocity: 0, kp: 0, kd: 0, torque: 0},
    {channel: 2, motor_index: 0, mode: 6, position: 0.1, velocity: 0, kp: 0, kd: 0, torque: 0}
  ]}"

# ── 10Hz 控制多个钛虎电机 ──────────────────────────────
ros2 topic pub -r 10 /w3_robot_bridge_node/commands w3_robot_bridge/msg/MotorCommandArray \
  "{header: {stamp: {sec: 0, nanosec: 0}, frame_id: ''}, commands: [
    {channel: 2, motor_index: 0, mode: 6, position: 0.1, velocity: 0, kp: 0, kd: 0, torque: 0},
    {channel: 2, motor_index: 1, mode: 6, position: -0.2, velocity: 0, kp: 0, kd: 0, torque: 0},
    {channel: 2, motor_index: 2, mode: 6, position: 0.3, velocity: 0, kp: 0, kd: 0, torque: 0}
  ]}"
```

### 读取当前位置

```bash
# 终端1: 10Hz 查询位置
ros2 topic pub -r 10 /w3_robot_bridge_node/command w3_robot_bridge/msg/MotorCommand \
  "{channel: 2, motor_index: 0, mode: 5, position: 0, velocity: 0, kp: 0, kd: 0, torque: 0}"

# 终端2: 查看 state 返回（position 即当前角度 rad）
ros2 topic echo /w3_robot_bridge_node/state 2>&1 | grep -A 7 "channel: 2"
```

### 钛虎电机配置

`config/motor_config/can2/can2_id{Y}.yaml`：

```yaml
can_id: 1
active: true
zero_offset: 0          # 编码器零点补偿 (cnt)
gear_ratio: 101.0       # 减速比
direction: 1            # 旋转方向 +1正向 / -1反向
```

> **注意**：钛虎电机无单独使能指令——发送 `1E`（设置位置）即自动进入位置模式并运行。`02` 为去使能+抱闸，看门狗空闲 500ms 后自动发送。mode=4/5/6 分别对应去使能/获取位置/设置位置。

## 常用操作速查

### 查看电机状态

```bash
# 查看全部电机状态 (200Hz 发布)
ros2 topic echo /w3_robot_bridge_node/state

# 只看位置/速度/力矩
ros2 topic echo /w3_robot_bridge_node/state --field motors | grep -E "motor_index|position|velocity|torque"

# 只看在线状态
ros2 topic echo /w3_robot_bridge_node/state --field motors | grep -E "motor_index|online|enabled"

# 查看发布频率 (应为 200Hz)
ros2 topic hz /w3_robot_bridge_node/state
```

状态字段含义：

| 字段 | 说明 |
|------|------|
| `channel` | 0=左臂(can0), 1=右臂(can1) |
| `motor_index` | 该通道第几个电机 (0~7) |
| `can_id` | 电机 CAN ID |
| `position` | 当前位置 (rad)，已应用符号取反和零点补偿 |
| `velocity` | 当前速度 (rad/s) |
| `torque` | 当前力矩 (Nm) |
| `enabled` | 是否已发送使能命令 |
| `online` | 是否收到电机反馈数据 |

### 零点标定

```bash
# 将电机当前位置设为零点
ros2 service call /w3_robot_bridge_node/zero w3_robot_bridge/srv/SetZero "{channel: 0, motor_index: 0}"
```

### channel / motor_index 速查

```
channel=0, motor_index=0 → 左臂 can0, 第1个电机 (CAN ID=1, 反馈ID=0x11)
channel=0, motor_index=1 → 左臂 can0, 第2个电机 (CAN ID=2, 反馈ID=0x12)
...
channel=0, motor_index=7 → 左臂 can0, 第8个电机 (CAN ID=8, 反馈ID=0x18)

channel=1, motor_index=0 → 右臂 can1, 第1个电机 (CAN ID=1, 反馈ID=0x11)
...
channel=1, motor_index=7 → 右臂 can1, 第8个电机 (CAN ID=8, 反馈ID=0x18)

channel=255 → 全部通道
motor_index=255 → 该通道全部电机
```

## MIT 模式参数指南

控制公式：`T_ref = kp × (p_des − θ) + kd × (v_des − dθ) + t_ff`

| 参数组合 | 控制效果 | 适用场景 |
|---------|---------|---------|
| `kp>0, kd>0, v_des=0` | **位置定点控制** | 电机转到目标位置并保持 |
| `kp>0, kd>0, v_des=导数` | **轨迹跟踪** | 连续位置轨迹 |
| `kp=0, kd>0, v_des≠0` | **速度控制** | 匀速转动 |
| `kp=0, kd=0, t_ff≠0` | **纯扭矩控制** | 给定扭矩输出 |
| `kp>0, kd=0` | ❌ **禁止** | 会震荡甚至失控 |

> **重要**：`kp>0` 时 `kd` 不能为 0，否则电机会震荡。

典型参数：

```bash
# 位置保持 (软)
kp=5.0   kd=0.5

# 位置保持 (硬)
kp=50.0  kd=2.0

# 速度控制
kp=0.0   kd=2.0   velocity=3.0

# 零力矩 (自由旋转)
kp=0.0   kd=0.0   torque=0.0
```

## 话题与服务

| 接口 | 类型 | QoS | 说明 |
|------|------|-----|------|
| `~/command` | MotorCommand (sub) | best_effort(100) | 单电机控制 |
| `~/commands` | MotorCommandArray (sub) | best_effort(50) | 批量群控 |
| `~/state` | MotorStateArray (pub) | best_effort(50) | 全部电机状态 @200Hz |
| `~/enable` | EnableMotor (srv) | — | 使能电机 |
| `~/disable` | DisableMotor (srv) | — | 失能电机 |
| `~/zero` | SetZero (srv) | — | 零点标定 |

### MotorCommand 消息

```
uint8 channel         # 通道 (0=左臂, 1=右臂)
uint8 motor_index     # 电机序号 (0~7)
uint8 mode            # 0=失能 1=使能 2=零点 3=RUN(MIT控制)
float32 position      # 目标位置 (rad)
float32 velocity      # 目标速度 (rad/s)
float32 kp            # 位置增益
float32 kd            # 速度增益
float32 torque        # 前馈力矩 (Nm)
```

## 电机配置

每个电机独立配置文件：`config/motor_config/{left_arm,right_arm}/canX_idY.yaml`

```yaml
motor_model: "DM4310"
can_id: 1
active: true

# 协议范围 — uint 值与物理量的映射
ranges:
  position: { min: -12.5, max: 12.5 }
  velocity: { min: -30.0, max: 30.0 }
  kp:       { min: 0.0,   max: 500.0 }
  kd:       { min: 0.0,   max: 5.0 }
  torque:   { min: -10.0, max: 10.0 }

# 安全限幅 — 命令编码前钳位
limits:
  position: { min: -3.1416, max: 3.1416 }
  velocity_max: 30.0
  kp_max: 500.0
  kd_max: 5.0
  torque_max: 10.0

# 零点补偿 (rad) — 对齐物理零位与模型零位
position_offset: 0.0

# 符号取反 — -1.0 翻转该轴方向
signs:
  position: 1.0
  velocity: 1.0
  torque:   1.0
```

## 架构

```
ROS 回调线程
├── ~/command / ~/commands 订阅回调 → bridge_.setCommand()
├── 状态发布定时器 (200Hz) → 发布 MotorStateArray
└── 看门狗定时器 (50ms) → 500ms 无指令触发阻尼制动

每个 CAN 通道独立线程
├── TX 线程: 轮询发送 MIT 帧 (8电机×200Hz=1600fps, 625µs/电机)
└── RX 线程: 阻塞读取 canfd_frame → 解码反馈
```

## 故障排查

### 电机不使能（红灯常亮）

```bash
# 1. 确认 CAN 接口正常
ip -details link show can0

# 2. 确认能收到电机反馈
ros2 topic echo /w3_robot_bridge_node/state | grep online
# online: true = 通信正常

# 3. 确认使能命令发送成功
ros2 service call /w3_robot_bridge_node/enable w3_robot_bridge/srv/EnableMotor "{channel: 0, motor_index: 0}"
# 返回 success: true 即命令已发送

# 4. 用 candump 确认 CAN 帧在发送
candump can0 | head -20
```

### 电机位置/速度值异常

检查 `config/motor_config/` 中对应电机的：
- `ranges` 范围是否与电机调试助手中设置的一致
- `signs` 方向是否正确

### 多个电机时末端电机需加 120Ω 终端电阻

5M 波特率下，CAN 总线末端需要 120Ω 终端电阻。
