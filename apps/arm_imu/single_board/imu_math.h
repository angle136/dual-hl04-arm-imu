#ifndef _ARM_IMU_MATH_H_
#define _ARM_IMU_MATH_H_

#include <stdint.h>

/**
 * @brief 将浮点数限制在指定闭区间内。
 * @param value 输入值。
 * @param minimum 下限。
 * @param maximum 上限。
 * @return 限幅后的值。
 */
float arm_imu_math_clampf(float value, float minimum, float maximum);

/**
 * @brief 生成三阶单位旋转矩阵。
 * @param matrix 输出矩阵。
 * @retval 无。
 */
void arm_imu_math_matrix_identity(float matrix[3][3]);

/**
 * @brief 计算三阶矩阵的转置。
 * @param input 输入矩阵。
 * @param output 输出矩阵，不得与 input 重叠。
 * @retval 无。
 */
void arm_imu_math_matrix_transpose(const float input[3][3], float output[3][3]);

/**
 * @brief 计算两个三阶矩阵的乘积。
 * @param left 左矩阵。
 * @param right 右矩阵。
 * @param output 输出矩阵，允许与输入重叠。
 * @retval 无。
 */
void arm_imu_math_matrix_multiply(const float left[3][3], const float right[3][3], float output[3][3]);

/**
 * @brief 用三阶旋转矩阵变换三维向量。
 * @param matrix 旋转矩阵。
 * @param vector 输入向量。
 * @param output 输出向量，允许与 vector 重叠。
 * @retval 无。
 */
void arm_imu_math_matrix_vector(const float matrix[3][3], const float vector[3], float output[3]);

/**
 * @brief 校验并归一化顺序为 w、x、y、z 的四元数。
 * @param input 输入四元数。
 * @param output 输出单位四元数，允许与 input 重叠。
 * @return 1 表示有效，0 表示空指针、非有限值或模长异常。
 */
uint8_t arm_imu_math_normalize_quaternion(const float input[4], float output[4]);

/**
 * @brief 将顺序为 w、x、y、z 的单位四元数转换为旋转矩阵。
 * @param quaternion 输入单位四元数。
 * @param rotation 输出 3x3 旋转矩阵。
 * @retval 无。
 */
void arm_imu_math_quaternion_to_rotation(const float quaternion[4], float rotation[3][3]);

/**
 * @brief 构造绕 Z 轴旋转的矩阵。
 * @param angle 旋转角，单位 rad。
 * @param rotation 输出矩阵。
 * @retval 无。
 */
void arm_imu_math_rotation_z(float angle, float rotation[3][3]);

/**
 * @brief 构造绕 Y 轴旋转的矩阵。
 * @param angle 旋转角，单位 rad。
 * @param rotation 输出矩阵。
 * @retval 无。
 */
void arm_imu_math_rotation_y(float angle, float rotation[3][3]);

#endif /* _ARM_IMU_MATH_H_ */
