#ifndef _ARM_IMU_TYPES_H_
#define _ARM_IMU_TYPES_H_

#include <stdint.h>

#define ARM_DUAL_IMU_IK_DOF 6U /* 仅用于 legacy_ik 与旧六轴诊断字段，当前求解使用 PROTOCOL_DOF。 */
#define ARM_DUAL_IMU_PROTOCOL_DOF 7U

/**
 * @brief 三 IMU 人体手臂映射结果。
 *
 * @note upper/forearm/hand_rotation 分别是各自 IMU 相对按键零位的姿态，
 *       与 matlab_imu_raw_pose 的棍状模型算法一致；它不是机械臂 URDF 零位。
 *       target_position_m 是相对人体肩点的三段终点；robot_target_position_m
 *       是以机器人第二关节旋转中心为肩锚点映射后的 J7 中心目标。人体按键标零
 *       的水平前伸姿态对应协议 J2 + ARM_IMU_NEUTRAL_J2_OFFSET_RAD。
 * @note protocol_joint_target_rad 对应 new_arm 标定零位和 J1/J4/J5/J7 取反约定，单位 rad。
 */
typedef struct
{
    uint32_t sequence;
    uint8_t  initialized;
    uint8_t  upper_imu_valid;
    uint8_t  forearm_imu_valid;
    uint8_t  hand_imu_valid;
    uint8_t  calibrated;
    uint8_t  pose_valid;
    uint8_t  ik_valid;
    uint8_t  ik_converged; /* 实际输出达到 5 mm / 0.025 rad；ik_valid 也允许受限跟踪、制动及静止步。 */
    uint8_t  protocol_valid;
    uint32_t zero_count;
    uint32_t upper_last_rx_tick;
    uint32_t upper_packet_count;
    uint32_t upper_frame_error_count;
    uint32_t forearm_last_rx_tick;
    uint32_t forearm_packet_count;
    uint32_t forearm_frame_error_count;
    uint32_t hand_last_update_tick;
    uint32_t hand_update_count;
    float    upper_quaternion[4];
    float    forearm_quaternion[4];
    float    hand_quaternion[4];
    float    upper_rotation[3][3];
    float    forearm_rotation[3][3];
    float    hand_rotation[3][3];
    float    elbow_position_m[3];
    float    wrist_position_m[3];
    float    target_position_m[3];
    float    robot_target_position_m[3];
    float    target_rotation[3][3];
    float    legacy_joint_target_rad[ARM_DUAL_IMU_IK_DOF]; /* compatibility mirror of protocol J1~J6 */
    float    raw_joint_target_rad[ARM_DUAL_IMU_PROTOCOL_DOF];
    float    protocol_joint_target_rad[ARM_DUAL_IMU_PROTOCOL_DOF];
    float    wrist_pitch_rad; /* 兼容旧观察变量名，现在是七轴联合逆解的 J7，不再独立取 pitch。 */
    float    ik_position_error_m;
    float    ik_rotation_error_rad;
    float    ik_position_scale;
    uint8_t  ik_iterations;
    uint8_t  ik_attempt;
#if (ARM_IMU_DEBUG_ENABLE != 0)
    /* 与本次协议角配对的三个旋转矩阵。实时姿态在两次 IK 间仍会独立刷新。 */
    float    ik_input_rotation[3][3][3];
#endif
} Arm_Dual_Imu_State_t;

#endif /* _ARM_IMU_TYPES_H_ */
