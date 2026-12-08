# arm_imu 工程学习指南

这份文档面向第一次阅读本工程的人。建议先理解数据流，再看数学细节，最后再修改通信或 IK。当前工程是 STM32F407 + ThreadX 固件，APP 名称是 `arm_imu`，板型是 `single`。

## 1. 工程目标

本 APP 从三个姿态源获得人体手臂姿态：

- 大臂 HL04：USART1，UART 二进制 HI91 帧；
- 前臂 HL04：CAN2，CANopen 标准帧 `0x488`，8 字节四元数；
- 手背 BMI088：主控板内部模块，经 `INS` 输出融合四元数。

它们被组合为三段连杆：

```text
肩部(0) -- 0.204 m -- 肘部 -- 0.120 m -- 腕部 -- 0.090 m -- 手部目标点
```

当前 APP 主要负责姿态采集、三维位姿解算、软件标零、逆解观测和 RTT/MATLAB 调试输出。它不初始化电机，也不直接驱动电机。

## 2. 从启动到运行的调用链

```text
APP_Init()
  -> robot_control_init()
      -> arm_dual_imu_init()
          -> arm_pose_solver_init()
          -> arm_onboard_imu_init()
          -> arm_hl04_init()
              -> USART1 DMA
              -> CAN2 过滤器和 FIFO0
          -> 创建 arm_imu ThreadX 线程
      -> 注册 KEY 外部中断
      -> 可选创建 arm_imu_debug 线程

arm_imu 线程每轮：
  arm_hl04_poll()       读取 UART、解析 HI91、清空 CAN FIFO
  arm_onboard_imu_poll()抓取 INS 最新样本
  arm_dual_imu_calculate() 校验超时、标零、位姿和 IK
  tx_thread_sleep(1)
```

调试线程只读取 `arm_dual_imu_get_state()` 的一致快照，不参与传感器采集和解算。

## 3. 数据分层

### 3.1 原始通信层

`hl04.c` 保存三个 Ozone 变量：

- `g_upper_hl04_uart_data`：大臂最近一帧 UART 原始字段和解析值；
- `g_upper_hl04_uart_raw_frame`：大臂最近完整原始字节帧；
- `g_forearm_hl04_can_data`：前臂最近 CAN ID、8 字节原始数据和四元数。

`onboard_imu.c` 保存 `g_hand_bmi088_data`，其中包含 INS 四元数、欧拉角、原始/修正陀螺、在线 bias、温度和静止状态。

这些结构体使用 `sequence` 序列锁发布。读取者必须调用 `arm_hl04_get_upper()`、`arm_hl04_get_forearm()`、`arm_onboard_imu_get()`，不要直接复制 volatile 变量作为业务快照。

### 3.2 有效性层

`dual_imu.c` 每轮对三路快照执行：

1. 快照是否成功读出；
2. `frame_valid`/INS 初始化标志是否有效；
3. 最近时间戳是否在超时窗口内；
4. 四元数是否有限且模长在允许范围内；
5. 归一化后再转为旋转矩阵。

三个有效位分别写入：

```text
state.upper_imu_valid
state.forearm_imu_valid
state.hand_imu_valid
```

三者全有效亮绿灯，否则亮红灯。LED 只在状态变化时更新，避免每毫秒重复刷新。

### 3.3 相对姿态和位置层

按键或自动标零时，`pose_solver.c` 保存每个传感器零位旋转矩阵的转置：

```text
R_upper_rel   = R_upper_zero^T   * R_upper_now
R_forearm_rel = R_forearm_zero^T * R_forearm_now
R_hand_rel    = R_hand_zero^T    * R_hand_now
```

在当前假设下，标零姿态就是人体和机器人共同的参考姿态。位置链使用每段传感器的 `+X` 作为连杆方向：

```text
elbow = R_upper_rel   * [0.204, 0, 0]^T
wrist = elbow         + R_forearm_rel * [0.120, 0, 0]^T
hand  = wrist          + R_hand_rel    * [0.090, 0, 0]^T
```

六轴 IK 的腕部目标是 `wrist`，手部 9 cm 只用于观测和末端位置显示；J7 单独由手背 pitch 生成。

## 4. 三个坐标概念

### 4.1 传感器原始世界姿态

HL04/BMI088 输出的四元数先按 `[w,x,y,z]` 解析为旋转矩阵。该矩阵的绝对世界系方向必须通过实测确认，代码不能凭空证明 ENU、NED 或其他定义。

### 4.2 标零后的人体相对坐标

软件标零把当前姿态定义为单位姿态。之后的 `upper_rotation`、`forearm_rotation`、`hand_rotation` 都是相对于最新零位的旋转，不再是传感器厂家绝对世界姿态。

### 4.3 机器人基座坐标

`arm_ik.c` 通过 `g_human_to_robot_local` 和标零时的臂展对齐建立人体位置到 URDF 基座的映射。当前轴置换为：

```text
人体 +X -> 机器人 +Z
人体 +Y -> 机器人 +X
人体 +Z -> 机器人 +Y
```

这不是通用真值，而是当前机械安装和 MATLAB 视图约定。若传感器安装外参改变，应修改这里或增加明确的 sensor-to-link 外参，而不是在解算后随意取反某一轴。

## 5. 六轴 IK 的实际过程

### 5.1 正运动学模型

`arm_ik.c` 内的 `g_joint_origin_xyz`、`g_joint_origin_rpy` 来自 `robot_dynamics.urdf` 前六个关节。启动第一次 FK 时，固定 RPY 只转换一次并缓存。

对每个关节依次执行：

```text
T_parent_child = T_parent_origin * Rz(urdf_direction * protocol_q + zero_offset)
```

同时记录每个关节在基座系的旋转轴和原点，供雅可比使用。

### 5.2 几何雅可比

对旋转关节，令 `a_i` 为关节轴，`p_i` 为关节原点，`p_e` 为末端位置：

```text
Jv_i = direction_i * (a_i x (p_e - p_i))
Jw_i = direction_i * a_i
```

这里的 `direction_i` 很重要，因为求解变量是板间协议角，不是 URDF 原始角。

### 5.3 阻尼最小二乘

误差由位置米和旋转弧度组成。代码使用位置权重约 `1 / 0.20 m`，避免米和弧度直接同权：

```text
(J^T W^T W J + lambda^2 I) dq = J^T W^T W e
```

阻尼 `lambda` 根据正规矩阵对角项尺度差异自适应增大，用来减轻接近奇异位形时的关节跳变。它是 MCU 上的轻量近似，不是完整 SVD。

### 5.4 线搜索和安全提交

每个迭代步最多尝试 `1、0.5、0.25、0.125` 四个步长。只有正运动学重新计算后加权误差下降，才接受该步；没有改善时本次分支失败。

安全约束有三层：

1. IK 内部每步最大 `0.20 rad`；
2. 最终每帧相对上一输出最大 `0.10 rad`；
3. 板间协议 J1~J7 最小/最大角限位。

失败时前六轴候选不会提交到 `previous_protocol_target`。J7 是独立通道，只要手背矩阵有效就按 pitch 更新，不依赖前六轴收敛。

## 6. 标零机制

按键回调只设置 `zero_requested`，不在中断里做矩阵运算。工作线程等到三路都有效后调用 `arm_pose_solver_capture_zero()`。

自动标零由配置控制：

```cmake
set(ARM_DUAL_IMU_AUTO_ZERO_ENABLE   1)
set(ARM_DUAL_IMU_AUTO_ZERO_DELAY_MS 1000)
```

标零后会清除连续 IK 分支，并让下一轮 IK 立即执行。标零不改变传感器内部配置，也不会向 HL04 写 Flash。

## 7. 通信解析重点

### UART HI91

解析器是逐字节状态机：

```text
WAIT_HEADER_0 -> WAIT_HEADER_1 -> READ_LENGTH_LOW
              -> READ_LENGTH_HIGH -> READ_BODY
```

长度先限制在 `76..92`，再检查整帧不超过 100 字节原始缓存。标签必须是 `0x91`，四元数必须有限且可归一化。原始帧先发布到 Ozone，便于区分“收到坏帧”和“完全没收到”。

### CAN2

硬件过滤器只放行标准数据帧 `0x488`，软件再次检查 IDE、StdId、RTR 和 DLC。8 字节按四个 little-endian `int16` 读取，再乘 `0.0001` 得到四元数分量并归一化。

### UART 回退和探针

默认先按 `921600` 接收。启动宽限期后若没有合法 HI91 帧，只重配主控 UART 到 `115200`，并可选发送只读查询 `LOG VERSION`、`LOG COMCONFIG`。这些探针不保存配置、不执行 FRESET；Bootloader REBOOT 是单次、宏控制的恢复路径。

## 8. RTT 和 MATLAB

当 `ARM_IMU_DEBUG_ENABLE=1` 时创建独立调试线程：

- Channel 0：普通 `LOG_*` 文本；
- Channel 1：40 字节二进制关节帧（8 个 float，其中第 8 个为状态位兼容字段）；
- Channel 2：`ARMPOSE` 文本姿态帧。

调试线程使用 `SEGGER_RTT_MODE_NO_BLOCK_SKIP`，J-Link 未连接时允许丢帧，不能阻塞采集和 IK 线程。

MATLAB 工具只负责读取 RTT 或串口字节、拆帧和显示，不会复位、烧写或修改目标芯片。调试卡住时先关闭 Ozone、Cortex-Debug、OpenOCD 和其他 RTT Logger。

## 9. 推荐阅读顺序

1. `apps/arm_imu/robot.cmake`：先看硬件接口、长度、超时和调试宏；
2. `single_board/robot_control.c`：看 APP 入口和按键注册；
3. `single_board/dual_imu.c`：看线程、有效性、LED、标零和发布；
4. `single_board/hl04.c`：看 UART 状态机、CAN 过滤和序列锁；
5. `single_board/onboard_imu.c`：看 BMI088/INS 快照；
6. `single_board/pose_solver.c`：看相对旋转和三段位置；
7. `single_board/arm_ik.c`：先看 `arm_ik_solve_protocol()`，再看 FK、Jacobian、DLS；
8. `single_board/imu_debug.c`：最后看 RTT/MATLAB 协议；
9. `tools/matlab_arm_pose` 和 `tools/matlab_imu_raw_pose`：对照显示端验证坐标约定。

## 10. 修改时的安全规则

- 不要把大型矩阵工作区改为线程函数局部变量；IK 工作区必须保持静态，避免再次爆栈。
- 不要在 UART/CAN/INS 采集函数里直接做耗时 IK；采集层只发布最新快照。
- 不要绕过序列锁直接读取 volatile 结构体。
- 不要把 J7 当成六轴 IK 的第七个未知量；当前 J7 独立由手背 pitch 生成。
- 不要把 `legacy_ik.c` 当作当前主 IK。它只保留旧 YUAN 几何算法用于兼容观测，当前主路径是 `arm_ik.c` 的 URDF 数值 IK。
- 修改通信波特率、CAN ID、长度或坐标映射后，必须同时检查 MATLAB、Ozone 变量和下游板间协议。
- 调试输出必须非阻塞，调试宏关闭时不能影响正常传感器和解算逻辑。

## 11. 当前已知边界

- HL04 输出旋转方向、世界系定义和传感器安装外参仍需通过单轴实测最终确认；
- 两只外部 IMU 与板载 INS 没有硬件时间同步，动态动作存在样本时差；
- 自适应阻尼使用对角尺度近似奇异程度；
- 当前位置映射用标零姿态建立一次比例和轴对齐，不是完整的可配置刚体外参标定；
- 固件本身不直接驱动电机，协议角必须由下游机械臂工程进一步验证。

