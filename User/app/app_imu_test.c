/**
 * @file  app_imu_test.c
 * @brief 陀螺仪 / 航向保持测试。模式见 app_imu_test.h。
 *
 * 串口输出走 USB 虚拟串口（printf），和 VOFA+ 共用一个口，两者只能开一个。
 */
#include "app_imu_test.h"
#include "app_chassis.h"
#include "bsp_imu.h"
#include "hipnuc_data.h"
#include "swerve_chassis.h"
#include "swerve_hw_adapter.h"
#include "main.h"
#include <stdio.h>

#define IMU_TEST_PRINT_MS   200

void imu_test_loop(uint32_t now)
{
#if IMU_TEST_MODE == 0
    (void)now;
#else
    static uint32_t last_print;

#if IMU_TEST_MODE == 2
    SwerveChassis *c = chassis_get();
    /* 每次循环都下发前进指令（底盘超时 0.1 s 会自动清零，所以必须持续发）。
     * 关中断：Swerve_SetCommand 和 1ms 中断里的 Swerve_Update 共用这份数据 */
    if (c != NULL && Swerve_GetState(c) == SWERVE_STATE_READY) {
        SwerveTwist t = { IMU_TEST_SPEED_MPS, 0.0f, 0.0f };
        __disable_irq();
        Swerve_SetCommand(c, &t, SWERVE_MODE_ROBOT);
        __enable_irq();
    }
#endif

    if (now - last_print < IMU_TEST_PRINT_MS) return;
    last_print = now;

    /* 第一行：陀螺仪本身。手动逆时针转车时 yaw 应该变大；gyz 是 Z 轴角速度 °/s */
    const hipnuc_data_t *d = imu_get();
    printf("IMU on=%d yaw=%+8.2f roll=%+6.2f pitch=%+6.2f gyz=%+7.2f\r\n",
           imu_is_online(), imu_yaw_deg(), imu_roll_deg(), imu_pitch_deg(),
           d->gyr[2] * 57.2957795f);

#if IMU_TEST_MODE == 2
    /* 第二行：底盘和航向保持。err 应该在 ±几度内；直行时 hold=1 */
    if (c != NULL) {
        SwerveTwist o = Swerve_GetOdomTwist(c);
        printf("     st=%d fault=%02lX hold=%d err=%+6.2f odom vx=%+5.2f wz=%+5.2f\r\n",
               (int)Swerve_GetState(c), (unsigned long)Swerve_GetFault(c),
               (int)SwerveAdapter_HeadingHoldActive(), SwerveAdapter_HeadingErrDeg(),
               o.vx, o.wz);
    }
#endif
#endif
}
