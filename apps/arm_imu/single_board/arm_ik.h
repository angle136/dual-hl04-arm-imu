#ifndef _ARM_IK_H_
#define _ARM_IK_H_

#include "imu_types.h"

/**
 * @brief 六轴 URDF 逆解到 arm_small_machine 七轴协议的 APP 层适配状态。
 * @note J1~J6 保存连续协议分支，J7 保存独立手背 pitch 分支。
 */
typedef struct
{
    float   neutral_position[3];
    float   neutral_target_rotation[3][3];
    float   reference_robot_position[3];
    float   reference_robot_rotation[3][3];
    float   robot_shoulder_position[3];
    float   human_to_robot_position_rotation[3][3];
    float   position_scale;
    float   robot_target_position[3];
    float   robot_target_rotation[3][3];
    float   previous_protocol_target[ARM_DUAL_IMU_IK_DOF];
    float   previous_j7;
    float   last_position_error_m;
    float   last_rotation_error_rad;
    uint8_t neutral_reference_valid;
    uint8_t have_previous_protocol_target;
    uint8_t have_previous_j7;
    uint8_t last_iterations;
    uint8_t last_attempt;
} Arm_Ik_Context_t;

/**
 * @brief 清除连续 IK 分支和当前 IMU 零位对应的参考位姿。
 * @param context 输入输出 IK 上下文。
 * @retval 无。
 */
void arm_ik_reset(Arm_Ik_Context_t *context);

/**
 * @brief 根据 robot_dynamics.urdf 的前六关节固定变换求 IK。
 * @param context 输入输出连续解和零位映射上下文。
 * @param position 腕部目标位置，单位 m。
 * @param target_rotation 前臂目标旋转矩阵。
 * @param hand_rotation 手背旋转矩阵，仅用于 J7。
 * @param protocol_target 输出 J1~J7 协议角，单位 rad。
 * @param raw_target 输出旧板协议 raw 角，单位 rad。
 * @param wrist_pitch_rad 可选的 J7 pitch 输出，单位 rad。
 * @return 1 表示前六轴求解有效，0 表示失败；J7 仍独立更新。
 * @note 当前实现复用静态工作区，只允许由一个线程串行调用。
 */
uint8_t arm_ik_solve_protocol(Arm_Ik_Context_t *context, const float position[3], const float target_rotation[3][3], const float hand_rotation[3][3],
                              float protocol_target[ARM_DUAL_IMU_PROTOCOL_DOF], float raw_target[ARM_DUAL_IMU_PROTOCOL_DOF], float *wrist_pitch_rad);

#endif /* _ARM_IK_H_ */
