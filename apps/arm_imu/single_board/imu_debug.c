#include "bsp_def.h"

#if (ARM_IMU_DEBUG_ENABLE != 0)

#include "imu_debug.h"

#include "dual_imu.h"
#include "tx_api.h"

#if (ARM_IMU_DEBUG_RTT_ENABLE != 0)
#include "SEGGER_RTT.h"
#endif

#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#define LOG_TAG "arm_imu_debug"
#define LOG_LVL LOG_LVL_INFO
#include "ulog_def.h"

#define ARM_IMU_DEBUG_STREAM_HZ           50U
#define ARM_IMU_DEBUG_STREAM_PERIOD_TICKS (TX_TIMER_TICKS_PER_SECOND / ARM_IMU_DEBUG_STREAM_HZ)
#define ARM_IMU_DEBUG_STATUS_PERIOD_TICKS TX_TIMER_TICKS_PER_SECOND
#define ARM_IMU_DEBUG_QUATERNION_SCALE    1000000.0f
#define ARM_IMU_DEBUG_TASK_STACK_SIZE     2048U
#define ARM_IMU_DEBUG_TASK_PRIORITY       20U
#define ARM_IMU_DEBUG_FRAME_HEADER        0xAAU
#define ARM_IMU_DEBUG_FRAME_PAYLOAD_SIZE  36U
#define ARM_IMU_DEBUG_POSE_CAPACITY       256U
#define ARM_IMU_DEBUG_FRAME_SIZE          40U
#define ARM_IMU_DEBUG_FRAME_TAIL          0xFFU
#define ARM_IMU_DEBUG_STATUS_HOLD_CURRENT 0x01U
#define ARM_IMU_DEBUG_STATUS_FULL_FOLLOW  0x02U

static TX_THREAD                  g_arm_imu_debug_thread;
APPS_STACK_SECTION static uint8_t g_arm_imu_debug_stack[ARM_IMU_DEBUG_TASK_STACK_SIZE];
static Arm_Dual_Imu_State_t       g_arm_imu_debug_state;
static char g_arm_imu_debug_pose_line[ARM_IMU_DEBUG_POSE_CAPACITY + ARM_IMU_DEBUG_FRAME_SIZE];

#if (ARM_IMU_DEBUG_RTT_ENABLE != 0)
static uint8_t g_arm_imu_debug_rtt_buffer[ARM_IMU_DEBUG_RTT_BUFFER_SIZE];
static uint8_t g_arm_imu_debug_pose_rtt_buffer[ARM_IMU_DEBUG_RTT_BUFFER_SIZE];
static uint8_t g_arm_imu_debug_frame[ARM_IMU_DEBUG_FRAME_SIZE];
static float   g_arm_imu_debug_last_valid_joint[ARM_DUAL_IMU_PROTOCOL_DOF];
static uint8_t g_arm_imu_debug_sequence;
static uint8_t g_arm_imu_debug_rtt_ready;
static uint8_t g_arm_imu_debug_pose_rtt_ready;
static uint8_t g_arm_imu_debug_have_valid_joint;
static uint32_t g_arm_imu_debug_joint_zero_count;
#endif

/**
 * @brief 将调试浮点值限制在指定闭区间内。
 * @param value 输入值。
 * @param minimum 区间下限。
 * @param maximum 区间上限。
 * @return 限幅后的浮点数。
 * @note 调用关系：由四元数定点化函数调用，保证输出范围为 [-1, 1]。
 */
static float arm_imu_debug_clampf(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

/**
 * @brief 将四元数分量转换为 MATLAB 文本协议使用的定点整数。
 * @param value 输入四元数分量。
 * @return 放大 ARM_IMU_DEBUG_QUATERNION_SCALE 倍后的定点值；非有限输入返回 0。
 * @note 调用关系：由 arm_imu_debug_log_matlab_pose() 逐分量调用。
 */
static int32_t arm_imu_debug_quaternion_to_fixed(float value)
{
    if (!isfinite(value)) return 0;
    return (int32_t)(arm_imu_debug_clampf(value, -1.0f, 1.0f) * ARM_IMU_DEBUG_QUATERNION_SCALE);
}

/**
 * @brief 将三阶旋转矩阵转换为单位四元数。
 * @param rotation 输入 3x3 旋转矩阵。
 * @param quaternion 输出四元数，顺序为 w、x、y、z。
 * @retval 无。
 * @note 调用关系：由 MATLAB 位姿日志函数在相对姿态有效时调用；退化输入输出单位四元数。
 */
static void arm_imu_debug_rotation_to_quaternion(const float rotation[3][3], float quaternion[4])
{
    float trace = rotation[0][0] + rotation[1][1] + rotation[2][2];

    if (trace > 0.0f)
    {
        float scale   = 2.0f * sqrtf(trace + 1.0f);
        quaternion[0] = 0.25f * scale;
        quaternion[1] = (rotation[2][1] - rotation[1][2]) / scale;
        quaternion[2] = (rotation[0][2] - rotation[2][0]) / scale;
        quaternion[3] = (rotation[1][0] - rotation[0][1]) / scale;
    }
    else if (rotation[0][0] > rotation[1][1] && rotation[0][0] > rotation[2][2])
    {
        float scale   = 2.0f * sqrtf(1.0f + rotation[0][0] - rotation[1][1] - rotation[2][2]);
        quaternion[0] = (rotation[2][1] - rotation[1][2]) / scale;
        quaternion[1] = 0.25f * scale;
        quaternion[2] = (rotation[0][1] + rotation[1][0]) / scale;
        quaternion[3] = (rotation[0][2] + rotation[2][0]) / scale;
    }
    else if (rotation[1][1] > rotation[2][2])
    {
        float scale   = 2.0f * sqrtf(1.0f + rotation[1][1] - rotation[0][0] - rotation[2][2]);
        quaternion[0] = (rotation[0][2] - rotation[2][0]) / scale;
        quaternion[1] = (rotation[0][1] + rotation[1][0]) / scale;
        quaternion[2] = 0.25f * scale;
        quaternion[3] = (rotation[1][2] + rotation[2][1]) / scale;
    }
    else
    {
        float scale   = 2.0f * sqrtf(1.0f + rotation[2][2] - rotation[0][0] - rotation[1][1]);
        quaternion[0] = (rotation[1][0] - rotation[0][1]) / scale;
        quaternion[1] = (rotation[0][2] + rotation[2][0]) / scale;
        quaternion[2] = (rotation[1][2] + rotation[2][1]) / scale;
        quaternion[3] = 0.25f * scale;
    }

    float norm = sqrtf(quaternion[0] * quaternion[0] + quaternion[1] * quaternion[1] + quaternion[2] * quaternion[2] + quaternion[3] * quaternion[3]);
    if (!isfinite(norm) || norm < 1.0e-6f)
    {
        quaternion[0] = 1.0f;
        quaternion[1] = 0.0f;
        quaternion[2] = 0.0f;
        quaternion[3] = 0.0f;
        return;
    }
    for (uint8_t i = 0U; i < 4U; ++i) quaternion[i] /= norm;
}

/**
 * @brief 输出三 IMU 有效性、收包统计、三段位置和逆解角摘要。
 * @param state 输入一致的三 IMU 状态快照。
 * @retval 无。
 * @note 调用关系：由调试线程按 ARM_IMU_DEBUG_STATUS_PERIOD_TICKS 周期调用。
 */
static void arm_imu_debug_log_status(const Arm_Dual_Imu_State_t *state)
{
    LOG_I("valid upper=%u forearm=%u hand=%u cal=%u zero=%lu pose=%u ik=%u", (unsigned)state->upper_imu_valid, (unsigned)state->forearm_imu_valid,
          (unsigned)state->hand_imu_valid, (unsigned)state->calibrated, (unsigned long)state->zero_count, (unsigned)state->pose_valid,
          (unsigned)state->ik_valid);
    LOG_I("rx can1[pkt=%lu err=%lu] can2[pkt=%lu err=%lu] bmi088[update=%lu]", (unsigned long)state->upper_packet_count,
          (unsigned long)state->upper_frame_error_count, (unsigned long)state->forearm_packet_count, (unsigned long)state->forearm_frame_error_count,
          (unsigned long)state->hand_update_count);
    LOG_I("wrist=[%.3f %.3f %.3f] hand=[%.3f %.3f %.3f]", state->wrist_position_m[0], state->wrist_position_m[1], state->wrist_position_m[2],
          state->target_position_m[0], state->target_position_m[1], state->target_position_m[2]);
    LOG_I("robot_j7_target=[%.3f %.3f %.3f]", state->robot_target_position_m[0], state->robot_target_position_m[1], state->robot_target_position_m[2]);
    LOG_I("joint=[%.5f %.5f %.5f %.5f %.5f %.5f]", state->legacy_joint_target_rad[0], state->legacy_joint_target_rad[1],
          state->legacy_joint_target_rad[2], state->legacy_joint_target_rad[3], state->legacy_joint_target_rad[4], state->legacy_joint_target_rad[5]);
    LOG_I("ikdiag valid=%u protocol=%u try=%u iter=%u pos=%.4f rot=%.4f scale=%.3f j7=%.5f", (unsigned)state->ik_valid,
          (unsigned)state->protocol_valid, (unsigned)state->ik_attempt, (unsigned)state->ik_iterations, state->ik_position_error_m,
          state->ik_rotation_error_rad, state->ik_position_scale, state->protocol_joint_target_rad[6]);
    LOG_I("ik converged=%u (output tolerance: 5mm / 0.025rad)", (unsigned)state->ik_converged);
}

/**
 * @brief 输出 MATLAB 可解析的 ARMPOSE 文本帧。
 * @param state 输入一致的三 IMU 状态快照。
 * @return 文本行字节数，格式化失败返回 0。
 * @note 有效跟踪时使用本次 IK 输入快照。尚未标零或离线时仍保留原始姿态输出。
 */
static unsigned arm_imu_debug_log_matlab_pose(const Arm_Dual_Imu_State_t *state)
{
    float upper_pose_quaternion[4];
    float forearm_pose_quaternion[4];
    float hand_pose_quaternion[4];
    if (state->pose_valid != 0U && state->ik_valid != 0U)
    {
        arm_imu_debug_rotation_to_quaternion(state->ik_input_rotation[0], upper_pose_quaternion);
        arm_imu_debug_rotation_to_quaternion(state->ik_input_rotation[1], forearm_pose_quaternion);
        arm_imu_debug_rotation_to_quaternion(state->ik_input_rotation[2], hand_pose_quaternion);
    }
    else if (state->pose_valid != 0U)
    {
        arm_imu_debug_rotation_to_quaternion(state->upper_rotation, upper_pose_quaternion);
        arm_imu_debug_rotation_to_quaternion(state->forearm_rotation, forearm_pose_quaternion);
        arm_imu_debug_rotation_to_quaternion(state->hand_rotation, hand_pose_quaternion);
    }
    else
    {
        for (uint8_t i = 0U; i < 4U; ++i)
        {
            upper_pose_quaternion[i]   = state->upper_quaternion[i];
            forearm_pose_quaternion[i] = state->forearm_quaternion[i];
            hand_pose_quaternion[i]    = state->hand_quaternion[i];
        }
    }

    int32_t upper_quaternion[4];
    int32_t forearm_quaternion[4];
    int32_t hand_quaternion[4];
    for (uint8_t i = 0U; i < 4U; ++i)
    {
        upper_quaternion[i]   = arm_imu_debug_quaternion_to_fixed(upper_pose_quaternion[i]);
        forearm_quaternion[i] = arm_imu_debug_quaternion_to_fixed(forearm_pose_quaternion[i]);
        hand_quaternion[i]    = arm_imu_debug_quaternion_to_fixed(hand_pose_quaternion[i]);
    }

    /* 前 13 个字段保持旧协议顺序；手背有效位和四元数只追加在尾部。 */
    int pose_length = snprintf(g_arm_imu_debug_pose_line, ARM_IMU_DEBUG_POSE_CAPACITY,
                                "ARMPOSE,%lu,%u,%u,%u,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%u,%ld,%ld,%ld,%ld\r\n",
                                (unsigned long)state->sequence, (unsigned)state->upper_imu_valid, (unsigned)state->forearm_imu_valid,
                                (unsigned)state->calibrated, (unsigned long)state->zero_count, (long)upper_quaternion[0],
                                (long)upper_quaternion[1], (long)upper_quaternion[2], (long)upper_quaternion[3], (long)forearm_quaternion[0],
                                (long)forearm_quaternion[1], (long)forearm_quaternion[2], (long)forearm_quaternion[3],
                                (unsigned)state->hand_imu_valid, (long)hand_quaternion[0], (long)hand_quaternion[1], (long)hand_quaternion[2],
                                (long)hand_quaternion[3]);
    if (pose_length <= 0 || (unsigned)pose_length >= ARM_IMU_DEBUG_POSE_CAPACITY) return 0U;
    LOG_RAW("%s", g_arm_imu_debug_pose_line);
    return (unsigned)pose_length;
}

#if (ARM_IMU_DEBUG_RTT_ENABLE != 0)
/**
 * @brief 组装与板间协议兼容的七轴二进制帧。
 * @param state 与 ARMPOSE 来自同一次读取的状态快照。
 * @return 帧长度，在线但没有有效标零输出时返回 0。
 * @note 逆解暂时无效时保持最后一个有效协议角并设置 HOLD 状态。
 */
static unsigned arm_imu_debug_build_joint_frame(const Arm_Dual_Imu_State_t *state)
{
    const uint8_t all_imu_online = (state->upper_imu_valid != 0U && state->forearm_imu_valid != 0U && state->hand_imu_valid != 0U) ? 1U : 0U;
    if (g_arm_imu_debug_joint_zero_count != state->zero_count)
    {
        g_arm_imu_debug_joint_zero_count = state->zero_count;
        g_arm_imu_debug_have_valid_joint = 0U;
    }

    if (state->ik_valid != 0U)
    {
        memcpy(g_arm_imu_debug_last_valid_joint, state->protocol_joint_target_rad, sizeof(g_arm_imu_debug_last_valid_joint));
        g_arm_imu_debug_have_valid_joint = 1U;
    }
    /* 在线但尚未标零或尚无可达解时，不发默认零角；掉线时始终发送保持位。 */
    if (all_imu_online != 0U && (state->calibrated == 0U || g_arm_imu_debug_have_valid_joint == 0U)) return 0U;

    float payload[8] = {0.0f};
    if (g_arm_imu_debug_have_valid_joint != 0U)
        memcpy(payload, g_arm_imu_debug_last_valid_joint, sizeof(g_arm_imu_debug_last_valid_joint));

    g_arm_imu_debug_frame[0] = ARM_IMU_DEBUG_FRAME_HEADER;
    g_arm_imu_debug_frame[1] = ARM_IMU_DEBUG_FRAME_PAYLOAD_SIZE;
    g_arm_imu_debug_frame[2] = g_arm_imu_debug_sequence++;
    memcpy(&g_arm_imu_debug_frame[3], payload, sizeof(payload));
    const uint8_t follow_valid =
        (all_imu_online != 0U && state->calibrated != 0U && state->ik_valid != 0U && g_arm_imu_debug_have_valid_joint != 0U) ? 1U : 0U;
    const uint32_t status = follow_valid != 0U ? ARM_IMU_DEBUG_STATUS_FULL_FOLLOW : ARM_IMU_DEBUG_STATUS_HOLD_CURRENT;
    memcpy(&g_arm_imu_debug_frame[3U + sizeof(payload)], &status, sizeof(status));
    g_arm_imu_debug_frame[ARM_IMU_DEBUG_FRAME_SIZE - 1U] = ARM_IMU_DEBUG_FRAME_TAIL;

    return sizeof(g_arm_imu_debug_frame);
}

/**
 * @brief 保持通道 1 的关节帧格式，在通道 2 一次写入文本行和同周期的二进制帧。
 * @param state 本轮遥测状态快照。
 * @param pose_length 已格式化的 ARMPOSE 行长度。
 * @retval 无。
 * @note NO_BLOCK_SKIP 缓冲区空间不足时整组跳过，避免只发出姿态或关节中的一半。
 */
static void arm_imu_debug_stream_snapshot(const Arm_Dual_Imu_State_t *state, unsigned pose_length)
{
    const unsigned joint_length = arm_imu_debug_build_joint_frame(state);
    if (g_arm_imu_debug_rtt_ready != 0U && joint_length != 0U)
        (void)SEGGER_RTT_Write(ARM_IMU_DEBUG_RTT_CHANNEL, g_arm_imu_debug_frame, joint_length);

    if (g_arm_imu_debug_pose_rtt_ready == 0U || pose_length == 0U ||
        ARM_IMU_DEBUG_POSE_RTT_CHANNEL == ARM_IMU_DEBUG_RTT_CHANNEL) return;
    memcpy(&g_arm_imu_debug_pose_line[pose_length], g_arm_imu_debug_frame, joint_length);
    (void)SEGGER_RTT_Write(ARM_IMU_DEBUG_POSE_RTT_CHANNEL, g_arm_imu_debug_pose_line, pose_length + joint_length);
}
#endif

/**
 * @brief 三 IMU 调试与遥测线程入口。
 * @param thread_input ThreadX 线程入口参数，当前未使用。
 * @retval 无，线程启动后持续运行。
 * @note 调用关系：由 arm_imu_debug_init() 创建；每周期读取一次一致快照，并输出 MATLAB 文本、可选 RTT 帧和低频状态日志。
 */
static void arm_imu_debug_task_entry(ULONG thread_input)
{
    (void)thread_input;
    ULONG                status_elapsed_ticks = ARM_IMU_DEBUG_STATUS_PERIOD_TICKS;

    while (1)
    {
        uint8_t snapshot_valid = arm_dual_imu_get_state(&g_arm_imu_debug_state);
        if (snapshot_valid != 0U)
        {
            const unsigned pose_length = arm_imu_debug_log_matlab_pose(&g_arm_imu_debug_state);
#if (ARM_IMU_DEBUG_RTT_ENABLE != 0)
            arm_imu_debug_stream_snapshot(&g_arm_imu_debug_state, pose_length);
#else
            (void)pose_length;
#endif
        }
        if (status_elapsed_ticks >= ARM_IMU_DEBUG_STATUS_PERIOD_TICKS)
        {
            if (snapshot_valid != 0U)
                arm_imu_debug_log_status(&g_arm_imu_debug_state);
            else
                LOG_W("snapshot busy");
            status_elapsed_ticks = 0U;
        }
        tx_thread_sleep(ARM_IMU_DEBUG_STREAM_PERIOD_TICKS);
        status_elapsed_ticks += ARM_IMU_DEBUG_STREAM_PERIOD_TICKS;
    }
}

/**
 * @brief 初始化可选 RTT 上行缓冲区并启动三 IMU 调试线程。
 * @param 无。
 * @retval 无。
 * @note 调用关系：由 robot_control_init() 在三 IMU 主模块初始化后调用；线程创建失败只记录错误日志。
 */
void arm_imu_debug_init(void)
{
#if (ARM_IMU_DEBUG_RTT_ENABLE != 0)
    int rtt_result = SEGGER_RTT_ConfigUpBuffer(ARM_IMU_DEBUG_RTT_CHANNEL, "ArmIk", g_arm_imu_debug_rtt_buffer, sizeof(g_arm_imu_debug_rtt_buffer),
                                               SEGGER_RTT_MODE_NO_BLOCK_SKIP);
    g_arm_imu_debug_rtt_ready = (rtt_result == 0) ? 1U : 0U;
    if (rtt_result != 0) LOG_E("joint RTT channel init failed: channel=%u result=%d", (unsigned)ARM_IMU_DEBUG_RTT_CHANNEL, rtt_result);

    int pose_rtt_result = SEGGER_RTT_ConfigUpBuffer(ARM_IMU_DEBUG_POSE_RTT_CHANNEL, "ArmPose", g_arm_imu_debug_pose_rtt_buffer,
                                                    sizeof(g_arm_imu_debug_pose_rtt_buffer), SEGGER_RTT_MODE_NO_BLOCK_SKIP);
    g_arm_imu_debug_pose_rtt_ready = (pose_rtt_result == 0) ? 1U : 0U;
    if (pose_rtt_result != 0)
        LOG_E("pose RTT channel init failed: channel=%u result=%d", (unsigned)ARM_IMU_DEBUG_POSE_RTT_CHANNEL, pose_rtt_result);
#endif

    UINT status =
        tx_thread_create(&g_arm_imu_debug_thread, "arm_imu_debug", arm_imu_debug_task_entry, 0U, g_arm_imu_debug_stack, sizeof(g_arm_imu_debug_stack),
                         ARM_IMU_DEBUG_TASK_PRIORITY, ARM_IMU_DEBUG_TASK_PRIORITY, TX_NO_TIME_SLICE, TX_AUTO_START);
    if (status != TX_SUCCESS) LOG_E("debug thread create failed: %u", (unsigned)status);
}

#endif /* ARM_IMU_DEBUG_ENABLE */
