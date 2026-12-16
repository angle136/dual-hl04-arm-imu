#ifndef _ARM_IK_H_
#define _ARM_IK_H_

#include "imu_types.h"

/**
 * @brief 新机械臂七轴 URDF 阻尼最小二乘逆解上下文。
 * @note 连续分支保存完整 J1~J7 协议角；末端任务点是 J7 旋转中心。
 */
typedef struct
{
    float   neutral_target_rotation[3][3];
    float   reference_robot_shoulder_position[3];
    float   reference_robot_rotation[3][3];
    float   position_scale;
    float   robot_target_position[3];
    float   robot_target_rotation[3][3];
    float   previous_protocol_target[ARM_DUAL_IMU_PROTOCOL_DOF];
    float   previous_protocol_delta[ARM_DUAL_IMU_PROTOCOL_DOF];
    uint32_t recovery_rng_state;
    float   last_position_error_m;
    float   last_rotation_error_rad;
    uint8_t neutral_reference_valid;
    uint8_t have_previous_protocol_target;
    uint8_t last_iterations;
    uint8_t last_attempt;
    uint8_t last_converged;
} Arm_Ik_Context_t;

/**
 * @brief 清除连续 IK 分支和当前 IMU 零位对应的参考位姿。
 * @param context 输入输出 IK 上下文。
 * @retval 无。
 */
void arm_ik_reset(Arm_Ik_Context_t *context);

/**
 * @brief 根据新机械臂 URDF 的七关节固定变换求 J7 中心位姿 IK。
 * @param context 输入输出连续解和零位映射上下文。
 * @param position 三节人体连杆末端相对肩点的位置，单位 m。
 * @param target_rotation 手背 BMI088 的目标旋转矩阵。
 * @param protocol_target 输出 J1~J7 协议角，单位 rad。
 * @param raw_target 输出兼容诊断数组，当前与 protocol_target 相同，单位 rad。
 * @param wrist_pitch_rad 可选的 J7 协议角输出（保留旧字段名），单位 rad。
 * @return 1 表示可用的七轴跟踪步，0 表示保持上一输出；精确收敛另见 last_converged。
 * @note 位置映射以机械臂第二关节旋转中心为肩锚点。人体按键零点的水平前伸姿态
 *       对应协议 J2 + ARM_IMU_NEUTRAL_J2_OFFSET_RAD，而不是协议全零；当前实现
 *       复用静态工作区，只允许由一个线程串行调用。
 */
uint8_t arm_ik_solve_protocol(Arm_Ik_Context_t *context, const float position[3], const float target_rotation[3][3],
                              float protocol_target[ARM_DUAL_IMU_PROTOCOL_DOF], float raw_target[ARM_DUAL_IMU_PROTOCOL_DOF], float *wrist_pitch_rad);

#endif /* _ARM_IK_H_ */
