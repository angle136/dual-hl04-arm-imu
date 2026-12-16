#include "arm_ik.h"

#include "imu_math.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define ARM_IK_PI                     3.14159265358979323846f
#define ARM_IK_JOINT_COUNT            ARM_DUAL_IMU_PROTOCOL_DOF
#define ARM_IK_MAX_ITERATIONS         ARM_DUAL_IMU_IK_MAX_ITERATIONS
#define ARM_IK_DAMPING_MIN            0.025f
#define ARM_IK_DAMPING_MAX            0.35f
#define ARM_IK_POSITION_WEIGHT        100.0f /* Red-line position is optimized before hand orientation. */
#define ARM_IK_ROTATION_WEIGHT        1.0f
#define ARM_IK_LINE_SEARCH_STEPS      4U
#define ARM_IK_MAX_STEP_RAD           0.20f
#define ARM_IK_MAX_OUTPUT_DELTA_RAD   0.06f
#define ARM_IK_MAX_OUTPUT_ACCEL_DELTA_RAD 0.09f /* Maximum change in a joint step per IK update, rad. */
#define ARM_IK_CONTINUITY_PREDICTOR_WEIGHT 0.25f
#define ARM_IK_POSITION_TOLERANCE_M   0.005f
#define ARM_IK_ROTATION_TOLERANCE_RAD 0.025f
#define ARM_IK_ORIENTATION_POSITION_SLACK_M 0.0001f
#define ARM_IK_POSITION_SMOOTH_SLACK_M 0.001f
#define ARM_IK_RECOVERY_SEEDS_PER_TICK 2U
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
    float                      continuity_target[ARM_IK_JOINT_COUNT];
    float                      position_solution[ARM_IK_JOINT_COUNT];
    float                      best_protocol[ARM_IK_JOINT_COUNT];
    float                      solution[ARM_IK_JOINT_COUNT];
    float                      error[6];
    float                      jacobian[6][ARM_IK_JOINT_COUNT];
    float                      normal[ARM_IK_JOINT_COUNT][ARM_IK_JOINT_COUNT];
    float                      rhs[ARM_IK_JOINT_COUNT];
    float                      step[ARM_IK_JOINT_COUNT];
    float                      trial_solution[ARM_IK_JOINT_COUNT];
    Arm_IK_Forward_Workspace_t trial_forward;
    float                      trial_error[6];
    float                      trial_position_error;
    float                      trial_rotation_error;
    float                      position_error;
    float                      rotation_error;
    uint8_t                    iterations_used;
    float                      candidate_protocol[ARM_DUAL_IMU_PROTOCOL_DOF];
    float                      candidate_raw[ARM_DUAL_IMU_PROTOCOL_DOF];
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
 * @note 用于种子、迭代候选和最终输出，保护下游电机命令范围。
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

/**
 * @brief Advance the small deterministic generator used for bounded IK recovery sampling.
 * @param state Input/output nonzero 32-bit generator state.
 * @return Next pseudo-random 32-bit value.
 * @note The generator is deterministic and has constant, very low execution cost.
 */
static uint32_t arm_ik_random_next(uint32_t *state)
{
    uint32_t value = *state;
    value ^= value << 13U;
    value ^= value >> 17U;
    value ^= value << 5U;
    if (value == 0U) value = 0x6D2B79F5U;
    *state = value;
    return value;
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
 * @brief 计算带任务尺度权重的位姿误差平方代价。
 * @param error 输入 6D 位姿误差。
 * @return 非负加权平方代价。
 * @note 该代价用于阻尼最小二乘线搜索的候选步比较。
 */
static float arm_ik_cost(const float error[6], float rotation_weight)
{
    const float position_cost = ARM_IK_POSITION_WEIGHT * ARM_IK_POSITION_WEIGHT *
                                (error[0] * error[0] + error[1] * error[1] + error[2] * error[2]);
    const float rotation_cost = rotation_weight * rotation_weight *
                                (error[3] * error[3] + error[4] * error[4] + error[5] * error[5]);
    return position_cost + rotation_cost;
}

/**
 * @brief 根据正规矩阵对角尺度估算阻尼因子。
 * @param normal 输入加权雅可比正规矩阵，尚未添加阻尼项。
 * @return 限幅后的阻尼系数。
 * @note 这是适合 MCU 的轻量近似，不等价于奇异值分解得到的条件数。
 */
static float arm_ik_adaptive_damping(const float normal[ARM_IK_JOINT_COUNT][ARM_IK_JOINT_COUNT])
{
    float maximum = 0.0f;
    float minimum = 1.0e30f;
    for (uint8_t i = 0U; i < ARM_IK_JOINT_COUNT; ++i)
    {
        const float diagonal = normal[i][i];
        if (diagonal > maximum) maximum = diagonal;
        if (diagonal > 1.0e-8f && diagonal < minimum) minimum = diagonal;
    }
    if (maximum < 1.0e-8f || minimum == 1.0e30f) return ARM_IK_DAMPING_MAX;

    /* The diagonal spread is a cheap singularity indicator suitable for the
     * MCU.  It is not a substitute for an SVD, but raises damping before a
     * nearly singular normal equation can produce a large joint jump. */
    float condition_proxy = sqrtf(maximum / minimum);
    condition_proxy        = arm_imu_math_clampf(condition_proxy, 1.0f, 40.0f);
    const float damping     = ARM_IK_DAMPING_MIN * (1.0f + 0.18f * condition_proxy);
    return arm_imu_math_clampf(damping, ARM_IK_DAMPING_MIN, ARM_IK_DAMPING_MAX);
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
 * @brief 从给定协议角初值迭代求解目标位姿。
 * @param target_position 目标位置，单位 m。
 * @param target_rotation 目标旋转矩阵。
 * @param protocol_q 输入输出七轴协议角，单位 rad。
 * @param workspace 静态 IK 工作区，保存雅可比、正规方程和回溯试算数据。
 * @return 1 表示误差满足阈值，0 表示线性方程失败、误差不再下降或达到迭代上限。
 * @note 每个更新步都经过有限次回溯，只有加权任务误差下降时才提交到 protocol_q。
 */
static uint8_t arm_ik_iterative_solve(const float target_position[3], const float target_rotation[3][3], float protocol_q[ARM_IK_JOINT_COUNT],
                                      const float continuity_target[ARM_IK_JOINT_COUNT], float rotation_weight,
                                      uint8_t iteration_limit, Arm_IK_Workspace_t *workspace)
{
    workspace->iterations_used = 0U;
    for (uint8_t iteration = 0U; iteration < iteration_limit; ++iteration)
    {
        arm_ik_forward(protocol_q, &workspace->current, workspace->joint_axis, workspace->joint_origin, &workspace->forward);
        arm_ik_pose_errors(target_position, target_rotation, &workspace->current, workspace->error, &workspace->position_error,
                           &workspace->rotation_error);
        workspace->iterations_used = iteration;
        if (workspace->position_error < ARM_IK_POSITION_TOLERANCE_M &&
            (rotation_weight <= 0.0f || workspace->rotation_error < ARM_IK_ROTATION_TOLERANCE_RAD)) return 1U;
        /* Count a DLS attempt even when its linear solve or line search fails. */
        workspace->iterations_used = (uint8_t)(iteration + 1U);

        for (uint8_t joint = 0U; joint < ARM_IK_JOINT_COUNT; ++joint)
        {
            float radius[3];
            float linear[3];
            for (uint8_t axis = 0U; axis < 3U; ++axis) radius[axis] = workspace->current.position[axis] - workspace->joint_origin[joint][axis];
            linear[0] = workspace->joint_axis[joint][1] * radius[2] - workspace->joint_axis[joint][2] * radius[1];
            linear[1] = workspace->joint_axis[joint][2] * radius[0] - workspace->joint_axis[joint][0] * radius[2];
            linear[2] = workspace->joint_axis[joint][0] * radius[1] - workspace->joint_axis[joint][1] * radius[0];
            for (uint8_t axis = 0U; axis < 3U; ++axis)
            {
                /* protocol_q 与 URDF q 的方向并不全部相同。位置和角速度
                 * Jacobian 必须对同一个协议变量求导，二者都要乘 direction。 */
                workspace->jacobian[axis][joint]      = g_urdf_direction[joint] * linear[axis];
                workspace->jacobian[axis + 3U][joint] = g_urdf_direction[joint] * workspace->joint_axis[joint][axis];
            }
        }

        memset(workspace->normal, 0, sizeof(workspace->normal));
        memset(workspace->rhs, 0, sizeof(workspace->rhs));
        for (uint8_t row = 0U; row < ARM_IK_JOINT_COUNT; ++row)
        {
            for (uint8_t column = 0U; column < ARM_IK_JOINT_COUNT; ++column)
            {
                for (uint8_t axis = 0U; axis < 3U; ++axis)
                    workspace->normal[row][column] += ARM_IK_POSITION_WEIGHT * ARM_IK_POSITION_WEIGHT *
                                                       workspace->jacobian[axis][row] * workspace->jacobian[axis][column];
                for (uint8_t axis = 3U; axis < 6U; ++axis)
                    workspace->normal[row][column] += rotation_weight * rotation_weight *
                                                       workspace->jacobian[axis][row] * workspace->jacobian[axis][column];
            }
            for (uint8_t axis = 0U; axis < 3U; ++axis)
                workspace->rhs[row] += ARM_IK_POSITION_WEIGHT * ARM_IK_POSITION_WEIGHT * workspace->jacobian[axis][row] * workspace->error[axis];
            for (uint8_t axis = 3U; axis < 6U; ++axis)
                workspace->rhs[row] += rotation_weight * rotation_weight * workspace->jacobian[axis][row] * workspace->error[axis];
        }

        const float damping = arm_ik_adaptive_damping(workspace->normal);
        for (uint8_t joint = 0U; joint < ARM_IK_JOINT_COUNT; ++joint)
        {
            const float damping_squared = damping * damping;
            workspace->normal[joint][joint] += damping_squared;
            workspace->rhs[joint] += damping_squared * ARM_IK_CONTINUITY_PREDICTOR_WEIGHT *
                                     (continuity_target[joint] - protocol_q[joint]);
        }

        if (arm_ik_solve_linear_7(workspace->normal, workspace->rhs, workspace->step) == 0U) return 0U;
        const float current_cost = arm_ik_cost(workspace->error, rotation_weight);
        float maximum_step = ARM_IK_MAX_STEP_RAD;
        for (uint8_t joint = 0U; joint < ARM_IK_JOINT_COUNT; ++joint)
        {
            if (!isfinite(workspace->step[joint])) return 0U;
            if (fabsf(workspace->step[joint]) > maximum_step) maximum_step = fabsf(workspace->step[joint]);
        }
        uint8_t accepted = 0U;
        for (uint8_t backtrack = 0U; backtrack < ARM_IK_LINE_SEARCH_STEPS; ++backtrack)
        {
            const float scale = (ARM_IK_MAX_STEP_RAD / maximum_step) / (float)(1U << backtrack);
            for (uint8_t joint = 0U; joint < ARM_IK_JOINT_COUNT; ++joint)
            {
                workspace->trial_solution[joint] = arm_ik_clamp_protocol_joint(joint, protocol_q[joint] + scale * workspace->step[joint]);
            }
            arm_ik_forward(workspace->trial_solution, &workspace->trial_forward.current, workspace->joint_axis, workspace->joint_origin,
                           &workspace->trial_forward);
            arm_ik_pose_errors(target_position, target_rotation, &workspace->trial_forward.current, workspace->trial_error,
                               &workspace->trial_position_error, &workspace->trial_rotation_error);
            if (arm_ik_cost(workspace->trial_error, rotation_weight) < current_cost)
            {
                memcpy(protocol_q, workspace->trial_solution, sizeof(workspace->trial_solution));
                accepted = 1U;
                break;
            }
        }
        if (accepted == 0U) return 0U;
    }

    /* 最后一次迭代会先更新 q 再退出循环，因此必须对更新后的候选解再验收一次。 */
    arm_ik_forward(protocol_q, &workspace->current, workspace->joint_axis, workspace->joint_origin, &workspace->forward);
    arm_ik_pose_errors(target_position, target_rotation, &workspace->current, workspace->error, &workspace->position_error,
                       &workspace->rotation_error);
    return (workspace->position_error < ARM_IK_POSITION_TOLERANCE_M &&
            (rotation_weight <= 0.0f || workspace->rotation_error < ARM_IK_ROTATION_TOLERANCE_RAD)) ? 1U : 0U;
}

/**
 * @brief Rate-limit a solved configuration and keep the best bounded output.
 * @param reference Previous accepted protocol joint configuration.
 * @param solution Unrestricted IK candidate configuration.
 * @param target_position Desired J7 rotation-center position.
 * @param target_rotation Desired J7 orientation.
 * @param allow_orientation_tie Allow a small position slack when orientation improves.
 * @param candidate Output protocol configuration after rate limiting.
 * @param position_error Output J7 position error for the candidate.
 * @param rotation_error Output J7 orientation error for the candidate.
 * @param workspace Static IK scratch buffers.
 * @retval 无。
 * @note All joints share one scale factor, preserving the solved joint-space direction.
 */
static void arm_ik_limit_candidate(const float reference[ARM_IK_JOINT_COUNT], const float solution[ARM_IK_JOINT_COUNT],
                                  const float target_position[3], const float target_rotation[3][3], uint8_t allow_orientation_tie,
                                  float candidate[ARM_IK_JOINT_COUNT], float *position_error, float *rotation_error,
                                  Arm_IK_Workspace_t *workspace)
{
    memcpy(candidate, reference, sizeof(workspace->candidate_protocol));
    arm_ik_forward(reference, &workspace->current, workspace->joint_axis, workspace->joint_origin, &workspace->forward);
    arm_ik_pose_errors(target_position, target_rotation, &workspace->current, workspace->error, position_error, rotation_error);

    float maximum_delta = ARM_IK_MAX_OUTPUT_DELTA_RAD;
    for (uint8_t joint = 0U; joint < ARM_IK_JOINT_COUNT; ++joint)
    {
        const float delta = fabsf(solution[joint] - reference[joint]);
        if (delta > maximum_delta) maximum_delta = delta;
    }

    for (uint8_t backtrack = 0U; backtrack < ARM_IK_LINE_SEARCH_STEPS; ++backtrack)
    {
        const float scale = (ARM_IK_MAX_OUTPUT_DELTA_RAD / maximum_delta) / (float)(1U << backtrack);
        for (uint8_t joint = 0U; joint < ARM_IK_JOINT_COUNT; ++joint)
        {
            workspace->trial_solution[joint] = arm_ik_clamp_protocol_joint(
                joint, reference[joint] + scale * (solution[joint] - reference[joint]));
        }
        arm_ik_forward(workspace->trial_solution, &workspace->trial_forward.current, workspace->joint_axis,
                       workspace->joint_origin, &workspace->trial_forward);
        arm_ik_pose_errors(target_position, target_rotation, &workspace->trial_forward.current, workspace->trial_error,
                           &workspace->trial_position_error, &workspace->trial_rotation_error);

        const uint8_t position_improved =
            workspace->trial_position_error < (*position_error - 1.0e-6f);
        const uint8_t orientation_improved =
            allow_orientation_tie != 0U &&
            workspace->trial_position_error <= (*position_error + ARM_IK_ORIENTATION_POSITION_SLACK_M) &&
            workspace->trial_rotation_error < (*rotation_error - 1.0e-5f);
        if (position_improved != 0U || orientation_improved != 0U)
        {
            memcpy(candidate, workspace->trial_solution, sizeof(workspace->candidate_protocol));
            *position_error = workspace->trial_position_error;
            *rotation_error = workspace->trial_rotation_error;
        }
    }
}

/**
 * @brief 对连续逆解输出施加二阶关节增量限制。
 * @param context 输入输出 IK 上下文，保存上一次实际发布的关节增量。
 * @param candidate 输入输出当前待发布协议角候选。
 * @param target_position 目标 J7 旋转中心位置，单位 m。
 * @param target_rotation 目标 J7 姿态。
 * @param position_error 输入输出候选红线位置误差，单位 m。
 * @param rotation_error 输入输出候选姿态误差，单位 rad。
 * @param workspace 静态 IK 工作区。
 * @retval 无。
 * @note 限制相邻控制周期的关节增量变化，并以实际 FK 红线误差复核平滑结果。
 */
static void arm_ik_smooth_output(Arm_Ik_Context_t *context, float candidate[ARM_IK_JOINT_COUNT],
                                 const float target_position[3], const float target_rotation[3][3],
                                 float *position_error, float *rotation_error, Arm_IK_Workspace_t *workspace)
{
    float maximum_delta = ARM_IK_MAX_OUTPUT_DELTA_RAD;
    for (uint8_t joint = 0U; joint < ARM_IK_JOINT_COUNT; ++joint)
    {
        const float desired_delta = candidate[joint] - context->previous_protocol_target[joint];
        const float minimum_delta = context->previous_protocol_delta[joint] - ARM_IK_MAX_OUTPUT_ACCEL_DELTA_RAD;
        const float maximum_allowed_delta = context->previous_protocol_delta[joint] + ARM_IK_MAX_OUTPUT_ACCEL_DELTA_RAD;
        const float limited_delta = arm_imu_math_clampf(desired_delta, minimum_delta, maximum_allowed_delta);
        workspace->trial_solution[joint] = arm_ik_clamp_protocol_joint(
            joint, context->previous_protocol_target[joint] + limited_delta);
        const float actual_delta = fabsf(workspace->trial_solution[joint] - context->previous_protocol_target[joint]);
        if (actual_delta > maximum_delta) maximum_delta = actual_delta;
    }

    /* Defensive guard if a future bound change causes the acceleration-limited
     * point to exceed the first-order per-update joint step. */
    if (maximum_delta > ARM_IK_MAX_OUTPUT_DELTA_RAD)
    {
        const float scale = ARM_IK_MAX_OUTPUT_DELTA_RAD / maximum_delta;
        for (uint8_t joint = 0U; joint < ARM_IK_JOINT_COUNT; ++joint)
            workspace->trial_solution[joint] = context->previous_protocol_target[joint] +
                                               scale * (workspace->trial_solution[joint] - context->previous_protocol_target[joint]);
    }

    arm_ik_forward(workspace->trial_solution, &workspace->trial_forward.current, workspace->joint_axis,
                   workspace->joint_origin, &workspace->trial_forward);
    arm_ik_pose_errors(target_position, target_rotation, &workspace->trial_forward.current, workspace->trial_error,
                       &workspace->trial_position_error, &workspace->trial_rotation_error);
    if (workspace->trial_position_error <= (*position_error + ARM_IK_POSITION_SMOOTH_SLACK_M))
    {
        memcpy(candidate, workspace->trial_solution, sizeof(workspace->candidate_protocol));
        *position_error = workspace->trial_position_error;
        *rotation_error = workspace->trial_rotation_error;
    }
    else
    {
        /* Do not bypass the acceleration bound when its limited candidate
         * would materially worsen the red-line error. Hold the previous
         * command for this cycle and let the next DLS update replan. */
        memcpy(candidate, context->previous_protocol_target, sizeof(workspace->candidate_protocol));
        arm_ik_forward(candidate, &workspace->current, workspace->joint_axis,
                       workspace->joint_origin, &workspace->forward);
        arm_ik_pose_errors(target_position, target_rotation, &workspace->current, workspace->error,
                           position_error, rotation_error);
    }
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
    context->recovery_rng_state = 0xC001D00DU;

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
    context->have_previous_protocol_target = 1U;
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
 * @return 1 表示输出可用（已收敛或代价下降的有界跟踪步），0 表示保持上一输出。
 * @note last_converged 单独表示实际输出是否达到位置和姿态容差；不可达目标不冒充精确解。
 */
uint8_t arm_ik_solve_protocol(Arm_Ik_Context_t *context, const float position[3], const float target_rotation[3][3],
                              float protocol_target[ARM_DUAL_IMU_PROTOCOL_DOF], float raw_target[ARM_DUAL_IMU_PROTOCOL_DOF], float *wrist_pitch_rad)
{
    if (context == NULL || position == NULL || target_rotation == NULL || protocol_target == NULL || raw_target == NULL) return 0U;
    context->last_converged = 0U;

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

    float previous_position_error = 0.0f;
    float previous_rotation_error = 0.0f;
    arm_ik_forward(context->previous_protocol_target, &workspace->current, workspace->joint_axis, workspace->joint_origin,
                   &workspace->forward);
    arm_ik_pose_errors(context->robot_target_position, context->robot_target_rotation, &workspace->current, workspace->error,
                       &previous_position_error, &previous_rotation_error);

    context->last_attempt = 1U;
    uint16_t iterations_total = 0U;
    for (uint8_t joint = 0U; joint < ARM_IK_JOINT_COUNT; ++joint)
    {
        workspace->continuity_target[joint] = arm_ik_clamp_protocol_joint(
            joint, context->previous_protocol_target[joint] + context->previous_protocol_delta[joint]);
    }
    memcpy(workspace->solution, context->previous_protocol_target, sizeof(workspace->solution));
    (void)arm_ik_iterative_solve(context->robot_target_position, context->robot_target_rotation, workspace->solution,
                                 workspace->continuity_target, 0.0f, ARM_IK_MAX_ITERATIONS, workspace);
    iterations_total = workspace->iterations_used;
    if (!isfinite(workspace->position_error)) return 0U;

    arm_ik_limit_candidate(context->previous_protocol_target, workspace->solution, context->robot_target_position,
                           context->robot_target_rotation, 0U, workspace->candidate_protocol,
                           &workspace->position_error, &workspace->rotation_error, workspace);
    memcpy(workspace->best_protocol, workspace->candidate_protocol, sizeof(workspace->best_protocol));
    memcpy(workspace->position_solution, workspace->solution, sizeof(workspace->position_solution));
    float best_position_error = workspace->position_error;
    float best_rotation_error = workspace->rotation_error;

    /* When the local continuous branch leaves a large red-line error, explore
     * a small number of joint-limit-bounded seeds. Only the actual rate-limited
     * J7 output is eligible to replace the continuous candidate. */
    if (best_position_error > ARM_IK_POSITION_TOLERANCE_M)
    {
        for (uint8_t seed = 0U; seed < ARM_IK_RECOVERY_SEEDS_PER_TICK; ++seed)
        {
            for (uint8_t joint = 0U; joint < ARM_IK_JOINT_COUNT; ++joint)
            {
                const uint32_t random_value = arm_ik_random_next(&context->recovery_rng_state);
                const float fraction = (float)(random_value >> 8U) * (1.0f / 16777215.0f);
                const float range = g_protocol_joint_max[joint] - g_protocol_joint_min[joint];
                workspace->solution[joint] = arm_ik_clamp_protocol_joint(
                    joint, g_protocol_joint_min[joint] + fraction * range);
            }
            (void)arm_ik_iterative_solve(context->robot_target_position, context->robot_target_rotation,
                                         workspace->solution, workspace->continuity_target, 0.0f,
                                         ARM_IK_MAX_ITERATIONS, workspace);
            iterations_total = (uint16_t)(iterations_total + workspace->iterations_used);
            if (isfinite(workspace->position_error))
            {
                arm_ik_limit_candidate(context->previous_protocol_target, workspace->solution, context->robot_target_position,
                                       context->robot_target_rotation, 0U, workspace->candidate_protocol,
                                       &workspace->position_error, &workspace->rotation_error, workspace);
                if (workspace->position_error < (best_position_error - 1.0e-6f))
                {
                    memcpy(workspace->best_protocol, workspace->candidate_protocol, sizeof(workspace->best_protocol));
                    memcpy(workspace->position_solution, workspace->solution, sizeof(workspace->position_solution));
                    best_position_error = workspace->position_error;
                    best_rotation_error = workspace->rotation_error;
                    if (best_position_error < ARM_IK_POSITION_TOLERANCE_M) break;
                }
            }
        }
    }

    /* Once the red-line objective is within tolerance, let the hand IMU
     * improve J7 orientation only when the bounded output preserves that
     * position accuracy. Position remains the primary task. */
    if (best_position_error <= ARM_IK_POSITION_TOLERANCE_M &&
        best_rotation_error > ARM_IK_ROTATION_TOLERANCE_RAD)
    {
        memcpy(workspace->solution, workspace->position_solution, sizeof(workspace->solution));
        (void)arm_ik_iterative_solve(context->robot_target_position, context->robot_target_rotation,
                                     workspace->solution, workspace->continuity_target, ARM_IK_ROTATION_WEIGHT,
                                     ARM_IK_MAX_ITERATIONS, workspace);
        iterations_total = (uint16_t)(iterations_total + workspace->iterations_used);
        if (isfinite(workspace->rotation_error))
        {
            arm_ik_limit_candidate(context->previous_protocol_target, workspace->solution, context->robot_target_position,
                                   context->robot_target_rotation, 1U, workspace->candidate_protocol,
                                   &workspace->position_error, &workspace->rotation_error, workspace);
            if (workspace->position_error <= (best_position_error + ARM_IK_ORIENTATION_POSITION_SLACK_M) &&
                workspace->position_error <= ARM_IK_POSITION_TOLERANCE_M &&
                workspace->rotation_error < (best_rotation_error - 1.0e-5f))
            {
                memcpy(workspace->best_protocol, workspace->candidate_protocol, sizeof(workspace->best_protocol));
                best_position_error = workspace->position_error;
                best_rotation_error = workspace->rotation_error;
            }
        }
    }

    memcpy(workspace->candidate_protocol, workspace->best_protocol, sizeof(workspace->candidate_protocol));
    arm_ik_smooth_output(context, workspace->candidate_protocol, context->robot_target_position,
                         context->robot_target_rotation, &best_position_error, &best_rotation_error, workspace);
    context->last_position_error_m = best_position_error;
    context->last_rotation_error_rad = best_rotation_error;
    context->last_converged = (best_position_error < ARM_IK_POSITION_TOLERANCE_M &&
                               best_rotation_error < ARM_IK_ROTATION_TOLERANCE_RAD) ? 1U : 0U;
    context->last_iterations = iterations_total > 255U ? 255U : (uint8_t)iterations_total;

    if (best_position_error >= (previous_position_error - 1.0e-6f) &&
        !(best_position_error <= ARM_IK_POSITION_TOLERANCE_M &&
          best_rotation_error < (previous_rotation_error - 1.0e-5f)))
    {
        context->last_position_error_m = previous_position_error;
        context->last_rotation_error_rad = previous_rotation_error;
        context->last_converged = (previous_position_error < ARM_IK_POSITION_TOLERANCE_M &&
                                   previous_rotation_error < ARM_IK_ROTATION_TOLERANCE_RAD) ? 1U : 0U;
        memset(context->previous_protocol_delta, 0, sizeof(context->previous_protocol_delta));
        return 0U;
    }

    arm_ik_raw_from_protocol(workspace->candidate_protocol, workspace->candidate_raw);
    for (uint8_t i = 0U; i < ARM_DUAL_IMU_PROTOCOL_DOF; ++i)
    {
        if (!isfinite(workspace->candidate_raw[i]) || !isfinite(workspace->candidate_protocol[i]))
        {
            memset(context->previous_protocol_delta, 0, sizeof(context->previous_protocol_delta));
            return 0U;
        }
    }

    /* 候选解完整通过校验后再同时提交，失败路径不会污染上一帧有效输出。 */
    memcpy(protocol_target, workspace->candidate_protocol, sizeof(workspace->candidate_protocol));
    memcpy(raw_target, workspace->candidate_raw, sizeof(workspace->candidate_raw));
    for (uint8_t i = 0U; i < ARM_IK_JOINT_COUNT; ++i)
        context->previous_protocol_delta[i] = workspace->candidate_protocol[i] -
                                              context->previous_protocol_target[i];
    memcpy(context->previous_protocol_target, workspace->candidate_protocol, sizeof(context->previous_protocol_target));
    context->have_previous_protocol_target = 1U;
    if (wrist_pitch_rad != NULL) *wrist_pitch_rad = workspace->candidate_protocol[6];
    return 1U;
}
