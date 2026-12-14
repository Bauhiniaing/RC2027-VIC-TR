/**
 * @file  app_imu_test.h
 * @brief 陀螺仪 / 航向保持测试（新建的测试文件，不影响正式逻辑）
 *
 * IMU_TEST_MODE：
 *   0 = 关闭
 *   1 = 只看陀螺仪，不给电机任何指令（默认，最安全）
 *   2 = 直行 + 航向保持：底盘以 IMU_TEST_SPEED_MPS 前进，会动电机！先架空
 *
 * 模式 2 用到的前提：舵向回正完成（底盘 READY），遥控器 SW1 不在接管档。
 */
#ifndef APP_IMU_TEST_H
#define APP_IMU_TEST_H

#include <stdint.h>

#ifndef IMU_TEST_MODE
#define IMU_TEST_MODE       2
#endif

#define IMU_TEST_SPEED_MPS  0.15f   /* 模式 2 的前进速度 m/s，先小 */

void imu_test_loop(uint32_t now);   /* 主循环里调用 */

#endif /* APP_IMU_TEST_H */
