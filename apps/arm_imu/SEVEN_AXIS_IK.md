# 三 IMU 到新机械臂的七轴逆解

## 1. 当前控制目标

大臂 HL04、前臂 HL04、手背 BMI088 分别提供三段连杆方向，长度为 0.204 m、0.120 m、0.090 m。相对标零姿态的旋转矩阵记为 Ru、Rf、Rh：

```text
肩点 = [0,0,0]
肘点 = Ru * [0.204,0,0]
腕点 = 肘点 + Rf * [0.120,0,0]
手部点 = 腕点 + Rh * [0.090,0,0]
```

手部点映射成机器人 **第七轴旋转中心**的位置目标，Rh 提供完整三维姿态目标。机器人 J1～J7 共同拟合这个六维位姿。J7 自转不能移动自己的旋转中心，因此雅可比第七列的位置部分为零，但旋转部分有效；拟合姿态依靠整条运动链，不能只靠 J7 一个关节完成。

目标没有加入 link_008 后方工具外形或 TCP 平移。此前“前六轴拟合腕点与前臂姿态、J7 单独跟随 pitch”的方案已从当前主路径移除。`legacy_ik.c` 仍是旧兼容代码，不是当前主解算器。

## 2. 模型、零位与方向

运动学来自工作区 `new_matlab/new_arm/robot.urdf`，版本快照保存在本目录 `new_arm_kinematics.json`。使用 URDF 原点与关节轴直接做 FK/Jacobian，与新 MATLAB 的 Craig 改进 DH 展示描述同一条机械链。

```text
q_urdf = q_zero + direction .* q_protocol
q_zero = [-0.55690, 1.65077, 0.08600, -0.31717,
          -0.15131, -0.10472, -0.56549] rad
direction = [-1, +1, +1, -1, -1, +1, -1]
```

协议 q=0 对应已经验证的机械臂标定零位；J1、J4、J5、J7 方向取反。固件输出的是这个协议变量，MATLAB 按同一映射恢复 URDF 角。固件内部方向系数用于 FK 和对协议变量求导，不是在 RTT 封包后再取反一次。

URDF 基座先乘 MATLAB 同样的固定 `Rx(pi)` 安装旋转，最终显示为 X 前、Y 左、Z 上。关节限制取新 URDF 允许范围与既有协议范围的交集。

## 3. 人体与机器人如何对齐

```text
C 的 +X 列 = 机器人 IMU 中立姿态（协议 J2 +90°）时由 J2 肩点指向 J7 中心的单位向量
C 的 +Z 列 = 尽量保持 MATLAB 显示系的 +Z 向上，并正交化后的方向
C 的 +Y 列 = C 的 +Z × +X（保证右手系）
p_robot_target = p_robot_shoulder_neutral + scale * C * p_hand_relative_to_human_shoulder
R_robot_target = C * (Rh * Rh_zero^T) * C^T * R_robot_neutral
scale = norm(p_J7_neutral - p_J2_neutral) / (0.204 + 0.120 + 0.090)
```

人体肩点映射到机器人 IMU 中立姿态（协议 J2 +90°）时第二关节的旋转中心。固定旋转 `C` 用该
中立姿态的 J2→J7 方向定义，并保持显示系 +Z 向上。此前把人体 +Z 映射到显示系 -Z，会让三段棍的高度及三个传感器的俯仰方向一起反转；现在改为同一个右手坐标变换，不对单个 IMU 单独取反。
在该 URDF 下，`scale ≈ 0.896969`：按钮标零时三路姿态分别相对各自传感器零位，
按 `matlab_imu_raw_pose` 的既有约定，三段会沿人体 +X 水平向前；经过 `C` 和尺度后，
手背点与机器人中立 J7 中心重合。该传感器标零不会改写机器人自身的 URDF Q=0。
MATLAB 的缩放控件默认从 URDF 重新计算该比例，控件手动改值只影响画面和误差诊断，
不会向固件下发设置。

## 4. 解算与失败处理

`pose_solver.c` 计算完整三段链，将手部位置和手背旋转传给 `arm_ik.c`。

1. 按新 URDF 算七轴 FK，取 J7 中心、第二关节肩点与末端坐标系旋转。
2. 构造 6×7 几何雅可比，位置部分为 `direction_i * axis_i × (p_end-p_i)`，旋转部分为 `direction_i * axis_i`。
3. 用阻尼最小二乘解关节增量：`(JᵀWᵀWJ + λ²I)dq = JᵀWᵀWe`。
4. 回溯试算只接受误差下降的内部步；最终限速后再次 FK 验收，再整组提交七轴。

位置权重 20、旋转权重 1，偏重位置，但并非严格任务优先级。成功收敛标准为位置误差小于 5 mm 且旋转误差小于 0.025 rad（约 1.43°）。对不可达或受限目标，可能只改善误差后保留残差。

沿上一帧关节分支续算，每次最多 20 次迭代，不追加其他初值；内部单步最大关节增量 0.20 rad，最终每次更新最大 0.10 rad，均为整组同比缩放。调度目标 20 ms 一次；这不是已测得的执行时间。矩阵工作区保持静态，避免放入线程栈；不可多线程重入调用。

## 5. 如何查看结果

| 字段/日志 | 含义 |
| --- | --- |
| `target_position_m` | 人体三段链手部点，单位 m |
| `robot_target_position_m` / `robot_j7_target` | 平移对齐后的机器人 J7 中心目标 |
| `protocol_joint_target_rad[7]` | 整组七轴协议输出 |
| `ik_valid` | 本次输出已达容差，或是误差下降的有界跟踪步 |
| `ik_converged` | 实际限速输出同时满足位置/旋转容差 |
| `ik_position_error_m` / `ik_rotation_error_rad` | 实际输出相对目标的残差，单位 m / rad |
| `ik_iterations` | 本次实际尝试的 DLS 迭代次数，最多 20 |
| `wrist_pitch_rad` | 兼容旧变量名，现为联合逆解 J7，已不是独立 pitch |

失败不覆盖上一组关节，调试输出使用 HOLD 状态。三路传感器全在线亮绿灯只证明在线，不能证明 IK 收敛。Channel 1 仍是 40 字节二进制帧：`AA 24 SEQ + 8个float32 + uint32状态 + FF`，TOOL=0。传感器接收协议与 RTT 非阻塞方式保持原有实现。

## 6. MATLAB 试用

工作区双击 `new_matlab/new_arm/start_new_arm_imu.bat`，等价于 `new_arm_interactive('IMU')`。IMU 模式读 RTT Channel 2：包含 `ARMPOSE` 文本与 Channel 1 J1～J7 帧的固件镜像；普通真实机械臂模式仍读 Channel 1。IMU 模式固定使用本页零位与方向，忽略并且不覆盖 `new_arm_calibration.mat`。界面快捷键是 MATLAB 模型标定，不等于板上 IMU 传感器标零；IMU 标零仍使用板上 KEY。按键标零的水平前伸姿态对应协议 J2 `+90°`，不是协议 q 全零；该偏置由 `ARM_IMU_NEUTRAL_J2_OFFSET_RAD` 统一配置。

确认三路在线、按既定伸直姿态标零后，从小幅屈肘与手背转动开始，对照原始连杆图和新机器人，检查 J7 中心的位置变化与姿态误差。若连接失败，先关闭占用同一 J-Link 的 Ozone 或另一个 RTT Logger，不能同时让两个 MATLAB 窗口分别独占探针。

## 7. 验证范围

仅运行标准库 Python 离线参考：

```powershell
python apps/arm_imu/validate_retargeting.py
```

它核对固件常量、模型快照与可用的新 URDF/MATLAB 默认值，做雅可比差分、J7 中心自转不变性、附近可达目标、三段连续轨迹及不可达目标检查。它是数值参考实现，不是运行 C 固件，也不代表覆盖全工作空间。

`validate_retargeting.m` 只是该检查的 MATLAB 调用入口。旧 `retargeting_validation.csv` 属于前六轴方案的历史结果，不作为本七轴方案验证依据。

本次未编译、烧录、连接 J-Link 或启动 MATLAB；板端执行耗时、栈余量和真实安装坐标仍待实测。尚未做硬件时间同步、全局寻优、避障或实物闭环控制。
