#include "arm_ik.h"

#include "imu_math.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define ARM_IK_PI                     3.14159265358979323846f
#define ARM_IK_JOINT_COUNT            ARM_DUAL_IMU_PROTOCOL_DOF
#define ARM_IK_MAX_ITERATIONS         ARM_DUAL_IMU_IK_MAX_ITERATIONS
#define ARM_IK_DAMPING                0.008f
#define ARM_IK_DAMPING_START_M        0.006f
#define ARM_IK_DAMPING_GAIN           0.09f
#define ARM_IK_EXTRA_DAMPING          0.070f
#define ARM_IK_ROTATION_WEIGHT        0.009f /* m/rad */
#define ARM_IK_ROTATION_STEP_RAD      0.085f
#define ARM_IK_MAX_OUTPUT_DELTA_RAD   0.060f
#define ARM_IK_MAX_OUTPUT_ACCEL_DELTA_RAD 0.018f
#define ARM_IK_CONTINUITY_PREDICTOR_WEIGHT 0.32f
#define ARM_IK_FINE_RANGE_M           0.0015f
#define ARM_IK_FINE_GAIN              0.25f
#define ARM_IK_POSITION_TOLERANCE_M   0.005f
#define ARM_IK_ROTATION_TOLERANCE_RAD 0.025f
#define ARM_IK_SHOULDER_JOINT_INDEX   1U /* second revolute joint is the shoulder anchor */

/* Protocol q is relative to the new arm's calibrated real zero. These signs
 * match the MATLAB viewer's current J1/J4/J5/J7 direction calibration:
 * q_urdf = q_zero + direction * q_protocol. */
static const float g_urdf_direction[ARM_IK_JOINT_COUNT] = {-1.0f, 1.0f, 1.0f, -1.0f, -1.0f, 1.0f, -1.0f};
static const float g_urdf_zero_offset[ARM_IK_JOINT_COUNT] = {
    -0.55690f, 1.65077f, 0.08600f, -0.31717f, -0.15131f, -0.10472f, -0.56549f};

/* New-arm URDF link_002_joint through link_008_joint, in metres/radians.
 * Protocol limits are intersected with both the URDF ranges and the existing
 * board-link safety envelope. */
static const float g_protocol_joint_min[ARM_IK_JOINT_COUNT] = {-3.698492f, -1.900000f, -2.180395f, -3.458762f, -2.100000f, -2.338741f, -2.000000f};
static const float g_protocol_joint_max[ARM_IK_JOINT_COUNT] = {2.584692f, 1.800000f, 3.000000f, 2.824422f, 2.414324f, 2.897246f, 2.000000f};

/* Fixed human-display -> robot-base frame map. The IMU KEY zero is a
 * horizontal-forward human pose, which corresponds to the robot protocol
 * neutral pose with J2 +90 deg, not protocol q=0. +X follows the J2-to-J7
 * neutral reach, +Z follows the viewer's world-up direction, and +Y is derived
 * as +Z cross +X. This preserves the raw-pose rod heights and pitch signs. */
static const float g_human_to_robot_local[3][3] = {
    {-0.998928947f, 0.046074535f, 0.004254024f},
    {-0.046074118f, -0.998938005f, 0.000196211f},
    {0.004258546f, 0.000000000f, 0.999990932f},
};

/* New arm URDF revolute joint origins link_002_joint through link_008_joint. */
static const float g_joint_origin_xyz[ARM_IK_JOINT_COUNT][3] = {
    {0.0f, 0.0f, -0.03325f},
    {-0.040494838f, 0.016803873f, -0.05826f},
    {0.20330127f, -0.016869924f, -0.0384f},
    {0.089584376f, -0.014304785f, -0.0074000002f},
    {0.034566566f, 0.020912018f, -0.031080723f},
    {0.083842658f, 0.041384281f, -0.0114f},
    {-0.045071787f, 0.016508606f, 0.0796f},
};

static const float g_joint_origin_rpy[ARM_IK_JOINT_COUNT][3] = {
    {0.0f, 0.0f, 0.0f},
    {-1.5707963f, 0.0f, 0.52359878f},
    {0.0f, 0.0f, 0.0f},
    {-1.5707963f, 1.3041853f, 1.4124536f},
    {-1.5707963f, 1.2668f, -1.0267244f},
    {-3.1415927f, 0.0f, 0.0f},
    {-1.5707963f, 0.96336321f, 1.2196981f},
};

/* MATLAB viewer's fixed Rx(pi) mount: source CAD -Z becomes viewer +Z. */
static const float g_urdf_to_viewer_rotation[3][3] = {
    {1.0f, 0.0f, 0.0f},
    {0.0f, -1.0f, 0.0f},
    {0.0f, 0.0f, -1.0f},
};

typedef struct
{
    float rotation[3][3];
    float position[3];
} Arm_IK_Pose_t;

typedef struct
{
    Arm_IK_Pose_t current;
    float         origin_pose_rotation[3][3];
    float         joint_rotation[3][3];
} Arm_IK_Forward_Workspace_t;

typedef struct
{
    Arm_IK_Forward_Workspace_t forward;
    Arm_IK_Pose_t              current;
    float                      joint_axis[ARM_IK_JOINT_COUNT][3];
    float                      joint_origin[ARM_IK_JOINT_COUNT][3];
    float                      neutral_rotation_transpose[3][3];
    float                      relative_rotation[3][3];
    float                      mapped_relative_rotation[3][3];
    float                      local_map_transpose[3][3];
    float                      mapped_human_position[3];
    float                      solution[ARM_IK_JOINT_COUNT];
    float                      error[6];
    float                      jacobian[6][ARM_IK_JOINT_COUNT];
    float                      normal[ARM_IK_JOINT_COUNT][ARM_IK_JOINT_COUNT];
    float                      rhs[ARM_IK_JOINT_COUNT];
    float                      system[ARM_IK_JOINT_COUNT][ARM_IK_JOINT_COUNT];
    float                      vector[ARM_IK_JOINT_COUNT];
    float                      step[ARM_IK_JOINT_COUNT];
    float                      lower[ARM_IK_JOINT_COUNT];
    float                      upper[ARM_IK_JOINT_COUNT];
    int8_t                     active[ARM_IK_JOINT_COUNT];
    float                      position_error;
    float                      rotation_error;
    uint8_t                    iterations_used;
} Arm_IK_Workspace_t;

/* IK is called only by the single arm_imu thread. Keeping its matrix workspace
 * outside the 2 KB thread stack prevents the iterative solver from corrupting
 * the saved thread context after zero calibration. */
static Arm_IK_Workspace_t g_arm_ik_workspace;
static float              g_joint_origin_rotation[ARM_IK_JOINT_COUNT][3][3];
static uint8_t            g_arm_ik_model_ready;

/**
 * @brief 将协议关节角限制在板间协议允许范围内。
 * @param joint 零基关节索引，范围为 0 至 6。
 * @param angle 输入协议角，单位 rad。
 * @return 限幅后的协议角。
 * @note 用于限制最终输出的浮点舍入误差。
 */
static float arm_ik_clamp_protocol_joint(uint8_t joint, float angle)
{
    if (angle < g_protocol_joint_min[joint]) return g_protocol_joint_min[joint];
    if (angle > g_protocol_joint_max[joint]) return g_protocol_joint_max[joint];
    return angle;
}

/**
 * @brief 计算三维向量的欧氏范数。
 * @param vector 输入三维向量。
 * @return 向量模长。
 * @note 用于位置映射、旋转轴归一化及姿态误差计算。
 */
static float arm_ik_vector_norm(const float vector[3])
{
    return sqrtf(vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]);
}

static void arm_ik_rotation_error(const float target[3][3], const float actual[3][3], float error[3]);

/**
 * @brief 计算目标位姿相对当前位姿的平移和旋转向量误差。
 * @param target_position 目标位置，单位 m。
 * @param target_rotation 目标旋转矩阵。
 * @param actual 当前正运动学位姿。
 * @param error 输出 6D 误差，前三项为 m，后三项为 rad。
 * @param position_error 输出平移误差范数，单位 m。
 * @param rotation_error 输出旋转误差范数，单位 rad。
 * @retval 无。
 */
static void arm_ik_pose_errors(const float target_position[3], const float target_rotation[3][3], const Arm_IK_Pose_t *actual,
                               float error[6], float *position_error, float *rotation_error)
{
    for (uint8_t i = 0U; i < 3U; ++i) error[i] = target_position[i] - actual->position[i];
    arm_ik_rotation_error(target_rotation, actual->rotation, &error[3]);
    *position_error = sqrtf(error[0] * error[0] + error[1] * error[1] + error[2] * error[2]);
    *rotation_error = sqrtf(error[3] * error[3] + error[4] * error[4] + error[5] * error[5]);
}

/**
 * @brief 将 URDF 的固定 RPY 原点姿态转换为旋转矩阵。
 * @param rpy 输入固定 roll、pitch、yaw，单位 rad。
 * @param rotation 输出 3x3 旋转矩阵。
 * @retval 无。
 */
static void arm_ik_rotation_rpy(const float rpy[3], float rotation[3][3])
{
    const float cr = cosf(rpy[0]);
    const float sr = sinf(rpy[0]);
    const float cp = cosf(rpy[1]);
    const float sp = sinf(rpy[1]);
    const float cy = cosf(rpy[2]);
    const float sy = sinf(rpy[2]);

    rotation[0][0] = cy * cp;
    rotation[0][1] = cy * sp * sr - sy * cr;
    rotation[0][2] = cy * sp * cr + sy * sr;
    rotation[1][0] = sy * cp;
    rotation[1][1] = sy * sp * sr + cy * cr;
    rotation[1][2] = sy * sp * cr - cy * sr;
    rotation[2][0] = -sp;
    rotation[2][1] = cp * sr;
    rotation[2][2] = cp * cr;
}

/**
 * @brief 预计算 URDF 固定关节原点的旋转矩阵。
 * @retval 无。
 * @note 只在第一次正运动学调用时执行，避免每次 IK 重复计算固定 RPY 的三角函数。
 */
static void arm_ik_prepare_model(void)
{
    if (g_arm_ik_model_ready != 0U) return;
    for (uint8_t joint = 0U; joint < ARM_IK_JOINT_COUNT; ++joint)
        arm_ik_rotation_rpy(g_joint_origin_rpy[joint], g_joint_origin_rotation[joint]);
    g_arm_ik_model_ready = 1U;
}

/**
 * @brief 根据七轴协议角执行新机械臂 URDF 链的正运动学。
 * @param protocol_q 输入 J1~J7 相对标定零位的协议角，单位 rad。
 * @param end_pose 输出 J7 旋转中心位置和 J7 坐标系旋转。
 * @param joint_axis 输出各关节在基座系中的旋转轴。
 * @param joint_origin 输出各关节在基座系中的原点位置。
 * @param workspace 输入输出正运动学临时工作区。
 * @retval 无。
 * @note 关节方向与零偏由协议角映射到 URDF 角时应用。
 */
static void arm_ik_forward(const float protocol_q[ARM_IK_JOINT_COUNT], Arm_IK_Pose_t *end_pose, float joint_axis[ARM_IK_JOINT_COUNT][3],
                           float joint_origin[ARM_IK_JOINT_COUNT][3], Arm_IK_Forward_Workspace_t *workspace)
{
    arm_ik_prepare_model();
    memset(&workspace->current, 0, sizeof(workspace->current));
    memcpy(workspace->current.rotation, g_urdf_to_viewer_rotation, sizeof(g_urdf_to_viewer_rotation));

    for (uint8_t joint = 0U; joint < ARM_IK_JOINT_COUNT; ++joint)
    {
        arm_imu_math_matrix_multiply(workspace->current.rotation, g_joint_origin_rotation[joint], workspace->origin_pose_rotation);
        arm_imu_math_matrix_vector(workspace->current.rotation, g_joint_origin_xyz[joint], joint_origin[joint]);
        for (uint8_t axis = 0U; axis < 3U; ++axis) joint_origin[joint][axis] += workspace->current.position[axis];
        joint_axis[joint][0] = workspace->origin_pose_rotation[0][2];
        joint_axis[joint][1] = workspace->origin_pose_rotation[1][2];
        joint_axis[joint][2] = workspace->origin_pose_rotation[2][2];

        arm_imu_math_rotation_z(g_urdf_direction[joint] * protocol_q[joint] + g_urdf_zero_offset[joint], workspace->joint_rotation);
        arm_imu_math_matrix_multiply(workspace->origin_pose_rotation, workspace->joint_rotation, workspace->current.rotation);
        memcpy(workspace->current.position, joint_origin[joint], sizeof(workspace->current.position));
    }
    /* The terminal position is joint_origin[6], i.e. the J7 rotation center.
     * Do not add the link_008/tool geometry offset to the target point. */
    memcpy(workspace->current.position, joint_origin[ARM_IK_JOINT_COUNT - 1U], sizeof(workspace->current.position));
    *end_pose = workspace->current;
}

/**
 * @brief 将目标与实际旋转的相对矩阵转换为旋转向量误差。
 * @param target 目标旋转矩阵。
 * @param actual 实际旋转矩阵。
 * @param error 输出基座系旋转误差向量，单位 rad。
 * @retval 无。
 * @note 小角度和接近 180 度时使用独立数值分支，避免除以接近零的 sin(angle)。
 */
static void arm_ik_rotation_error(const float target[3][3], const float actual[3][3], float error[3])
{
    float actual_transpose[3][3];
    float delta[3][3];
    arm_imu_math_matrix_transpose(actual, actual_transpose);
    arm_imu_math_matrix_multiply(target, actual_transpose, delta);

    const float cosine = arm_imu_math_clampf((delta[0][0] + delta[1][1] + delta[2][2] - 1.0f) * 0.5f, -1.0f, 1.0f);
    const float angle  = acosf(cosine);
    if (angle < 1.0e-5f)
    {
        error[0] = 0.5f * (delta[2][1] - delta[1][2]);
        error[1] = 0.5f * (delta[0][2] - delta[2][0]);
        error[2] = 0.5f * (delta[1][0] - delta[0][1]);
        return;
    }

    /* sin(pi) approaches zero, so the usual skew extraction is unstable for
     * a nearly opposite orientation. Recover a finite axis from R + I. */
    if ((ARM_IK_PI - angle) < 1.0e-3f)
    {
        uint8_t axis = 0U;
        if (delta[1][1] > delta[axis][axis]) axis = 1U;
        if (delta[2][2] > delta[axis][axis]) axis = 2U;

        float vector[3] = {delta[0][axis], delta[1][axis], delta[2][axis]};
        vector[axis] += 1.0f;
        const float vector_norm = arm_ik_vector_norm(vector);
        if (vector_norm > 1.0e-6f)
        {
            const float skew_dot = vector[0] * (delta[2][1] - delta[1][2]) +
                                   vector[1] * (delta[0][2] - delta[2][0]) +
                                   vector[2] * (delta[1][0] - delta[0][1]);
            const float scale = (skew_dot < 0.0f ? -angle : angle) / vector_norm;
            for (uint8_t i = 0U; i < 3U; ++i) error[i] = scale * vector[i];
            return;
        }
    }

    const float scale = angle / (2.0f * sinf(angle));
    error[0]          = scale * (delta[2][1] - delta[1][2]);
    error[1]          = scale * (delta[0][2] - delta[2][0]);
    error[2]          = scale * (delta[1][0] - delta[0][1]);
}

/**
 * @brief 使用带部分选主元的高斯消元求解七关节 DLS 正规方程。
 * @param matrix 输入输出系数矩阵，求解过程中会被覆盖。
 * @param vector 输入输出右端向量，求解过程中会被覆盖。
 * @param solution 输出解向量。
 * @return 1 表示求解成功，0 表示主元过小、矩阵不可稳定求解。
 */
static uint8_t arm_ik_solve_linear_7(float matrix[ARM_IK_JOINT_COUNT][ARM_IK_JOINT_COUNT], float vector[ARM_IK_JOINT_COUNT],
                                     float solution[ARM_IK_JOINT_COUNT])
{
    for (uint8_t pivot = 0U; pivot < ARM_IK_JOINT_COUNT; ++pivot)
    {
        uint8_t best = pivot;
        for (uint8_t row = (uint8_t)(pivot + 1U); row < ARM_IK_JOINT_COUNT; ++row)
        {
            if (fabsf(matrix[row][pivot]) > fabsf(matrix[best][pivot])) best = row;
        }
        if (fabsf(matrix[best][pivot]) < 1.0e-8f) return 0U;
        if (best != pivot)
        {
            for (uint8_t column = pivot; column < ARM_IK_JOINT_COUNT; ++column)
            {
                const float temp      = matrix[pivot][column];
                matrix[pivot][column] = matrix[best][column];
                matrix[best][column]  = temp;
            }
            const float temp = vector[pivot];
            vector[pivot]    = vector[best];
            vector[best]     = temp;
        }

        const float inverse_pivot = 1.0f / matrix[pivot][pivot];
        for (uint8_t column = pivot; column < ARM_IK_JOINT_COUNT; ++column) matrix[pivot][column] *= inverse_pivot;
        vector[pivot] *= inverse_pivot;
        for (uint8_t row = 0U; row < ARM_IK_JOINT_COUNT; ++row)
        {
            if (row == pivot) continue;
            const float factor = matrix[row][pivot];
            for (uint8_t column = pivot; column < ARM_IK_JOINT_COUNT; ++column)
                matrix[row][column] -= factor * matrix[pivot][column];
            vector[row] -= factor * vector[pivot];
        }
    }
    memcpy(solution, vector, sizeof(float) * ARM_IK_JOINT_COUNT);
    return 1U;
}

/**
 * @brief 计算向关节限位运动时本周期允许的最大增量。
 * @param distance 到该侧限位的剩余弧度，非负。
 * @return 还留有足够距离按步间变化上限减速至零的步长，单位 rad。
 * @note 连续 n 步最少前进 n*v - a*n*(n-1)/2。逐项求上界，直到下一步能停。
 */
static float arm_ik_braking_limit(float distance)
{
    float limit = ARM_IK_MAX_OUTPUT_DELTA_RAD;
    for (uint8_t n = 1U; (n - 1U) * ARM_IK_MAX_OUTPUT_ACCEL_DELTA_RAD < ARM_IK_MAX_OUTPUT_DELTA_RAD; ++n)
    {
        const float bound = distance / (float)n + 0.5f * (n - 1U) * ARM_IK_MAX_OUTPUT_ACCEL_DELTA_RAD;
        if (bound < limit) limit = bound;
    }
    return limit;
}

/**
 * @brief 建立本帧有界阻尼最小二乘问题，未知数是本次实际输出的关节增量。
 * @param context 上一帧关节角与实际增量。
 * @param w 保存当前 FK、误差向量、正规方程与上下界的静态工作区。
 * @note 姿态需求按角度限幅，防止手背大角度翻转挤占位置跟踪能力。
 */
static void arm_ik_build_step(const Arm_Ik_Context_t *context, Arm_IK_Workspace_t *w)
{
    /* 小误差降低跟踪增益抑制静止抖动，越过 1.5 mm 即恢复全量跟踪。
     * 保留非零增益，真实目标和最终 FK 的红线度量始终不变。 */
    const float fine = fminf(1.0f, w->position_error / ARM_IK_FINE_RANGE_M);
    const float position_gain = ARM_IK_FINE_GAIN + (1.0f - ARM_IK_FINE_GAIN) * fine;
    const float attitude_scale = w->rotation_error > ARM_IK_ROTATION_STEP_RAD ?
                                     ARM_IK_ROTATION_STEP_RAD / w->rotation_error : 1.0f;
    const float rotation_weight = ARM_IK_ROTATION_WEIGHT * ARM_IK_ROTATION_WEIGHT;
    const float damping_sq = ARM_IK_DAMPING * ARM_IK_DAMPING +
        arm_imu_math_clampf(ARM_IK_DAMPING_GAIN * (w->position_error - ARM_IK_DAMPING_START_M),
                            0.0f, ARM_IK_EXTRA_DAMPING * ARM_IK_EXTRA_DAMPING);

    for (uint8_t joint = 0U; joint < ARM_IK_JOINT_COUNT; ++joint)
    {
        const float angle = context->previous_protocol_target[joint];
        const float velocity = context->previous_protocol_delta[joint];
        const float min_step = -arm_ik_braking_limit(angle - g_protocol_joint_min[joint]);
        const float max_step = arm_ik_braking_limit(g_protocol_joint_max[joint] - angle);
        w->lower[joint] = fmaxf(min_step, velocity - ARM_IK_MAX_OUTPUT_ACCEL_DELTA_RAD);
        w->upper[joint] = fminf(max_step, velocity + ARM_IK_MAX_OUTPUT_ACCEL_DELTA_RAD);
        /* 浮点舍入可能使贴限位的制动区间相差一个末位。 */
        if (w->lower[joint] > w->upper[joint])
        {
            w->lower[joint] = arm_imu_math_clampf(velocity, min_step, max_step);
            w->upper[joint] = w->lower[joint];
        }

        const float *axis = w->joint_axis[joint];
        const float sign = g_urdf_direction[joint];
        float radius[3];
        for (uint8_t k = 0U; k < 3U; ++k)
        {
            radius[k] = w->current.position[k] - w->joint_origin[joint][k];
            w->jacobian[k + 3U][joint] = sign * axis[k];
        }
        w->jacobian[0][joint] = sign * (axis[1] * radius[2] - axis[2] * radius[1]);
        w->jacobian[1][joint] = sign * (axis[2] * radius[0] - axis[0] * radius[2]);
        w->jacobian[2][joint] = sign * (axis[0] * radius[1] - axis[1] * radius[0]);
    }

    for (uint8_t i = 0U; i < ARM_IK_JOINT_COUNT; ++i)
    {
        float rhs = damping_sq * ARM_IK_CONTINUITY_PREDICTOR_WEIGHT * context->previous_protocol_delta[i];
        for (uint8_t k = 0U; k < 3U; ++k)
        {
            rhs += position_gain * w->jacobian[k][i] * w->error[k] +
                   rotation_weight * attitude_scale * w->jacobian[k + 3U][i] * w->error[k + 3U];
        }
        w->rhs[i] = rhs;
        for (uint8_t j = 0U; j <= i; ++j)
        {
            float value = i == j ? damping_sq : 0.0f;
            for (uint8_t k = 0U; k < 3U; ++k)
            {
                value += w->jacobian[k][i] * w->jacobian[k][j] +
                         rotation_weight * w->jacobian[k + 3U][i] * w->jacobian[k + 3U][j];
            }
            w->normal[i][j] = value;
            w->normal[j][i] = value;
        }
    }
}

/**
 * @brief 用活动集法解带关节增量上下界的七维二次问题。
 * @param w 静态工作区，输出受限步长 step 和实际线性求解次数。
 * @return 1 表示得到有限且满足边界的步长，0 表示数值失败。
 * @note 每次固定越界最多的一轴，或按梯度释放一轴。所有重解共用同一预算。
 */
static uint8_t arm_ik_bounded_step(Arm_IK_Workspace_t *w)
{
    memset(w->active, 0, sizeof(w->active));
    w->iterations_used = 0U;
    while (w->iterations_used < ARM_IK_MAX_ITERATIONS)
    {
        ++w->iterations_used;
        memcpy(w->system, w->normal, sizeof(w->system));
        memcpy(w->vector, w->rhs, sizeof(w->vector));
        for (uint8_t i = 0U; i < ARM_IK_JOINT_COUNT; ++i)
        {
            if (w->active[i] == 0) continue;
            memset(w->system[i], 0, sizeof(w->system[i]));
            w->system[i][i] = 1.0f;
            w->vector[i] = w->active[i] < 0 ? w->lower[i] : w->upper[i];
        }
        if (arm_ik_solve_linear_7(w->system, w->vector, w->step) == 0U) return 0U;

        float violation = 1.0e-7f;
        uint8_t selected = ARM_IK_JOINT_COUNT;
        for (uint8_t i = 0U; i < ARM_IK_JOINT_COUNT; ++i)
        {
            if (!isfinite(w->step[i])) return 0U;
            if (w->active[i] != 0) continue;
            const float excess = fmaxf(w->lower[i] - w->step[i], w->step[i] - w->upper[i]);
            if (excess > violation)
            {
                violation = excess;
                selected = i;
            }
        }
        if (selected < ARM_IK_JOINT_COUNT)
        {
            w->active[selected] = w->step[selected] < w->lower[selected] ? -1 : 1;
            continue;
        }

        /* 自由轴已可行。梯度指向区间内部时，解锁该轴重新分配余量。 */
        violation = 1.0e-8f;
        for (uint8_t i = 0U; i < ARM_IK_JOINT_COUNT; ++i)
        {
            if (w->active[i] == 0) continue;
            float gradient = -w->rhs[i];
            for (uint8_t j = 0U; j < ARM_IK_JOINT_COUNT; ++j) gradient += w->normal[i][j] * w->step[j];
            if (w->active[i] * gradient > violation)
            {
                violation = w->active[i] * gradient;
                selected = i;
            }
        }
        if (selected == ARM_IK_JOINT_COUNT) break;
        w->active[selected] = 0;
    }

    /* 到预算上限也只允许发布本帧可行区间内的增量。 */
    if (w->iterations_used == 0U) return 0U;
    for (uint8_t i = 0U; i < ARM_IK_JOINT_COUNT; ++i)
        w->step[i] = arm_imu_math_clampf(w->step[i], w->lower[i], w->upper[i]);
    return 1U;
}

/**
 * @brief 清除标零参考和跨周期 IK 分支状态。
 * @param context 输入输出 IK 上下文。
 * @retval 无。
 * @note 以人体 IMU 按键零点对应的机械臂中立姿态计算 J7 旋转中心和基准姿态；
 *       该姿态相对协议 q=0 包含 ARM_IMU_NEUTRAL_J2_OFFSET_RAD。
 */
void arm_ik_reset(Arm_Ik_Context_t *context)
{
    if (context == NULL) return;
    memset(context, 0, sizeof(*context));
    arm_imu_math_matrix_identity(context->neutral_target_rotation);

    Arm_IK_Workspace_t *workspace = &g_arm_ik_workspace;
    memset(workspace->solution, 0, sizeof(workspace->solution));
    workspace->solution[ARM_IK_SHOULDER_JOINT_INDEX] = ARM_IMU_NEUTRAL_J2_OFFSET_RAD;
    arm_ik_forward(workspace->solution, &workspace->current, workspace->joint_axis, workspace->joint_origin, &workspace->forward);
    memcpy(context->reference_robot_shoulder_position, workspace->joint_origin[ARM_IK_SHOULDER_JOINT_INDEX],
           sizeof(context->reference_robot_shoulder_position));
    memcpy(context->reference_robot_rotation, workspace->current.rotation, sizeof(context->reference_robot_rotation));
    float home_reach[3];
    for (uint8_t i = 0U; i < 3U; ++i)
        home_reach[i] = workspace->current.position[i] - context->reference_robot_shoulder_position[i];
    const float human_reach = ARM_IMU_UPPER_LENGTH_M + ARM_IMU_FOREARM_LENGTH_M + ARM_IMU_HAND_LENGTH_M;
    context->position_scale = human_reach > 1.0e-6f ? arm_ik_vector_norm(home_reach) / human_reach : 1.0f;
    /* Start the continuous DLS branch at the physical IMU-neutral pose. */
    memcpy(context->previous_protocol_target, workspace->solution, sizeof(context->previous_protocol_target));
    context->have_previous_protocol_target = 0U; /* 中立种子尚未发布。 */
}

/**
 * @brief 保留旧调试接口中的 raw 数组，内容与当前七轴协议角相同。
 * @param protocol 输入 J1~J7 相对新机械臂标定零位的角度，单位 rad。
 * @param raw 输出当前工程使用的同一组七轴角，单位 rad。
 * @retval 无。
 */
static void arm_ik_raw_from_protocol(const float protocol[ARM_DUAL_IMU_PROTOCOL_DOF], float raw[ARM_DUAL_IMU_PROTOCOL_DOF])
{
    memcpy(raw, protocol, sizeof(float) * ARM_DUAL_IMU_PROTOCOL_DOF);
}

/**
 * @brief 用七轴阻尼最小二乘求解目标 J7 中心位置和完整手背姿态。
 * @param context 输入输出连续解和标零映射上下文。
 * @param position 三段人体手臂末端相对肩点的目标位置，单位 m。
 * @param target_rotation 手背目标旋转矩阵。
 * @param protocol_target 输出 J1~J7 协议角，单位 rad。
 * @param raw_target 输出兼容诊断字段，内容与 protocol_target 一致。
 * @param wrist_pitch_rad 可选，输出 J7 协议角，单位 rad（仅供旧日志字段兼容）。
 * @return 1 表示输出可用（有效跟踪步，包括静止和制动），0 表示保持上一输出。
 * @note last_converged 单独表示实际输出是否达到位置和姿态容差；不可达目标不冒充精确解。
 */
uint8_t arm_ik_solve_protocol(Arm_Ik_Context_t *context, const float position[3], const float target_rotation[3][3],
                              float protocol_target[ARM_DUAL_IMU_PROTOCOL_DOF], float raw_target[ARM_DUAL_IMU_PROTOCOL_DOF], float *wrist_pitch_rad)
{
    if (context == NULL) return 0U;
    context->last_converged = 0U;
    context->last_attempt = 0U;
    context->last_iterations = 0U;
    if (position == NULL || target_rotation == NULL || protocol_target == NULL || raw_target == NULL) return 0U;

    for (uint8_t axis = 0U; axis < 3U; ++axis)
    {
        if (!isfinite(position[axis])) return 0U;
        for (uint8_t column = 0U; column < 3U; ++column)
        {
            if (!isfinite(target_rotation[axis][column])) return 0U;
        }
    }
    /* Upstream quaternions are normalized. Reject a malformed matrix here
     * rather than allowing an invalid SO(3) logarithm to enter the solver. */
    for (uint8_t row = 0U; row < 3U; ++row)
    {
        for (uint8_t column = 0U; column < 3U; ++column)
        {
            float dot = 0.0f;
            for (uint8_t axis = 0U; axis < 3U; ++axis) dot += target_rotation[axis][row] * target_rotation[axis][column];
            if (fabsf(dot - (row == column ? 1.0f : 0.0f)) > 0.01f) return 0U;
        }
    }
    const float determinant = target_rotation[0][0] * (target_rotation[1][1] * target_rotation[2][2] - target_rotation[1][2] * target_rotation[2][1]) -
                              target_rotation[0][1] * (target_rotation[1][0] * target_rotation[2][2] - target_rotation[1][2] * target_rotation[2][0]) +
                              target_rotation[0][2] * (target_rotation[1][0] * target_rotation[2][1] - target_rotation[1][1] * target_rotation[2][0]);
    if (determinant < 0.99f || determinant > 1.01f) return 0U;

    Arm_IK_Workspace_t *workspace = &g_arm_ik_workspace;

    if (context->neutral_reference_valid == 0U)
    {
        memcpy(context->neutral_target_rotation, target_rotation, sizeof(context->neutral_target_rotation));
        context->neutral_reference_valid = 1U;
    }

    arm_imu_math_matrix_transpose(context->neutral_target_rotation, workspace->neutral_rotation_transpose);
    arm_imu_math_matrix_multiply(target_rotation, workspace->neutral_rotation_transpose, workspace->relative_rotation);
    arm_imu_math_matrix_transpose(g_human_to_robot_local, workspace->local_map_transpose);
    arm_imu_math_matrix_multiply(g_human_to_robot_local, workspace->relative_rotation, workspace->mapped_relative_rotation);
    arm_imu_math_matrix_multiply(workspace->mapped_relative_rotation, workspace->local_map_transpose, workspace->relative_rotation);
    /* relative_rotation 是机器人基座系中的空间旋转；它必须左乘参考姿态，
     * 与位置目标使用同一个空间变换。 */
    arm_imu_math_matrix_multiply(workspace->relative_rotation, context->reference_robot_rotation, context->robot_target_rotation);

    /* Express the human hand point relative to the robot's shoulder (J2
     * rotation center).  The fixed frame map and scale align the straight
     * forward human zero with the calibrated robot J7 home center. */
    arm_imu_math_matrix_vector(g_human_to_robot_local, position, workspace->mapped_human_position);
    for (uint8_t i = 0U; i < 3U; ++i)
        context->robot_target_position[i] = context->reference_robot_shoulder_position[i] +
                                            context->position_scale * workspace->mapped_human_position[i];

    context->last_attempt = 1U;
    arm_ik_forward(context->previous_protocol_target, &workspace->current, workspace->joint_axis, workspace->joint_origin,
                   &workspace->forward);
    arm_ik_pose_errors(context->robot_target_position, context->robot_target_rotation, &workspace->current,
                       workspace->error, &workspace->position_error, &workspace->rotation_error);
    if (!isfinite(workspace->position_error) || !isfinite(workspace->rotation_error)) return 0U;

    arm_ik_build_step(context, workspace);
    const uint8_t solved = arm_ik_bounded_step(workspace);
    context->last_iterations = workspace->iterations_used;
    if (solved == 0U) return 0U;
    for (uint8_t i = 0U; i < ARM_IK_JOINT_COUNT; ++i)
    {
        workspace->solution[i] = arm_ik_clamp_protocol_joint(i, context->previous_protocol_target[i] + workspace->step[i]);
        if (!isfinite(workspace->solution[i])) return 0U;
    }

    /* 用实际要发送的七轴角复算红线。按键后即使增量为零，也要发布 J2 +90° 的新参考。 */
    arm_ik_forward(workspace->solution, &workspace->current, workspace->joint_axis, workspace->joint_origin, &workspace->forward);
    arm_ik_pose_errors(context->robot_target_position, context->robot_target_rotation, &workspace->current,
                       workspace->error, &workspace->position_error, &workspace->rotation_error);
    if (!isfinite(workspace->position_error) || !isfinite(workspace->rotation_error)) return 0U;
    context->last_position_error_m = workspace->position_error;
    context->last_rotation_error_rad = workspace->rotation_error;
    context->last_converged = (workspace->position_error < ARM_IK_POSITION_TOLERANCE_M &&
                               workspace->rotation_error < ARM_IK_ROTATION_TOLERANCE_RAD) ? 1U : 0U;
    memcpy(protocol_target, workspace->solution, sizeof(workspace->solution));
    arm_ik_raw_from_protocol(protocol_target, raw_target);
    for (uint8_t i = 0U; i < ARM_IK_JOINT_COUNT; ++i)
        context->previous_protocol_delta[i] = workspace->solution[i] - context->previous_protocol_target[i];
    memcpy(context->previous_protocol_target, workspace->solution, sizeof(workspace->solution));
    context->have_previous_protocol_target = 1U;
    if (wrist_pitch_rad != NULL) *wrist_pitch_rad = workspace->solution[6];
    return 1U;
}
