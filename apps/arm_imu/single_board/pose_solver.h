#ifndef _ARM_POSE_SOLVER_H_
#define _ARM_POSE_SOLVER_H_

#include "imu_types.h"
#include "arm_ik.h"

/**
 * @brief 三 IMU 零位矩阵、节拍控制和新机械臂 URDF 七轴逆解状态。
 */
typedef struct
{
    float                   upper_zero_transpose[3][3];
    float                   forearm_zero_transpose[3][3];
    float                   hand_zero_transpose[3][3];
    uint32_t                zero_count;
    uint32_t                last_ik_tick;
    uint8_t                 calibrated;
    uint8_t                 ik_due_immediately;
    Arm_Ik_Context_t        arm_ik;
} Arm_Pose_Solver_t;

/**
 * @brief 初始化姿态求解器为未标零状态。
 * @param solver 输入输出求解器上下文。
 * @retval 无。
 */
void arm_pose_solver_init(Arm_Pose_Solver_t *solver);

/**
 * @brief 保存当前三路 IMU 的传感器参考姿态。
 * @note 这不是机械臂 URDF 零位；三段姿态分别相对各自传感器零位计算，
 *       与原始 MATLAB 三连杆显示约定一致。
 * @param solver 输入输出求解器上下文。
 * @param upper_raw 大臂原始旋转矩阵。
 * @param forearm_raw 前臂原始旋转矩阵。
 * @param hand_raw 手背原始旋转矩阵。
 * @retval 无。
 */
void arm_pose_solver_capture_zero(Arm_Pose_Solver_t *solver, const float upper_raw[3][3], const float forearm_raw[3][3], const float hand_raw[3][3]);

/**
 * @brief 计算相对旋转、三段位置链并按周期执行 URDF 七轴 IK。
 * @param solver 输入输出求解器上下文。
 * @param upper_raw 大臂原始旋转矩阵。
 * @param forearm_raw 前臂原始旋转矩阵。
 * @param hand_raw 手背原始旋转矩阵。
 * @param now 当前 ThreadX 时基。
 * @param state 输出三 IMU 状态。
 * @return 1 表示姿态已计算，0 表示参数无效或未标零。
 */
uint8_t arm_pose_solver_solve(Arm_Pose_Solver_t *solver, const float upper_raw[3][3], const float forearm_raw[3][3], const float hand_raw[3][3],
                              uint32_t now, Arm_Dual_Imu_State_t *state);

#endif /* _ARM_POSE_SOLVER_H_ */
