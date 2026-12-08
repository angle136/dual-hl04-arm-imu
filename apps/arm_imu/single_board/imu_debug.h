#ifndef _ARM_IMU_DEBUG_H_
#define _ARM_IMU_DEBUG_H_

/**
 * @brief 启动可选三 IMU RTT 遥测和周期状态日志线程。
 * @retval 无。
 * @note ARM_IMU_DEBUG_ENABLE=0 时该模块不会被 robot_control 引用。
 */
void arm_imu_debug_init(void);

#endif /* _ARM_IMU_DEBUG_H_ */
