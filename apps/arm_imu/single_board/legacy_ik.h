#ifndef _ARM_LEGACY_IK_H_
#define _ARM_LEGACY_IK_H_

#include "imu_types.h"

/** YUAN 六轴近似逆解的跨周期连续角状态。 */
typedef struct
{
    float   previous_joint_target[ARM_DUAL_IMU_IK_DOF];
    uint8_t have_previous_joint_target;
} Arm_Legacy_Ik_Context_t;

/**
 * @brief 清除旧版解析 IK 的连续角分支状态。
 * @param context 输入输出旧版 IK 上下文。
 * @retval 无。
 */
void arm_legacy_ik_reset(Arm_Legacy_Ik_Context_t *context);

/**
 * @brief 使用 YUAN 版几何模型求解六自由度关节目标。
 * @param context 输入输出连续角上下文。
 * @param position 目标位置，单位 m。
 * @param target_rotation 目标旋转矩阵。
 * @param joint_target 输出六轴角度，单位 rad。
 * @return 1 表示求解有效，0 表示目标超出几何范围或数值无效。
 * @note 当前主路径使用 arm_ik_solve_protocol()；此接口仅保留旧算法对照。
 */
uint8_t arm_legacy_ik_solve(Arm_Legacy_Ik_Context_t *context, const float position[3], const float target_rotation[3][3],
                            float joint_target[ARM_DUAL_IMU_IK_DOF]);

#endif /* _ARM_LEGACY_IK_H_ */
