/**
 * @file  app_chassis.c
 * @brief 【P2 分支专用】舵轮底盘：遥控器 → 解算 → 3508 舵向 + U10 驱动。
 *        舵向光电回正完成后才开始跑。P1 不要改这个文件。
 */
#include "app_chassis.h"
#include "steer_home.h"
#include "swerve_hw_adapter.h"
#include <stdio.h>

static SwerveChassis s_chassis;
static volatile uint8_t s_swerve_ok;
static volatile uint8_t s_swerve_started;   /* 1 = 回正完成，底盘已经开始跑 */

void chassis_init(void)
{
    s_swerve_ok = SwerveAdapter_Init(&s_chassis);   /* 内部会 vesc_init() 挂 VESC 反馈 */
    if (!s_swerve_ok) printf("SwerveAdapter_Init failed!\r\n");
}

/* 本周期算出的目标本周期就发出去；回正完成前不跑，避免和 steer_home 抢 3508 */
void chassis_1ms(void)
{
    if (s_swerve_ok && steer_home_state() == HOME_DONE) {
        if (!s_swerve_started) { SwerveAdapter_Start(); s_swerve_started = 1; }   /* 换成转向用的加速度 */
        Swerve_Update(&s_chassis);
    }
}

void chassis_loop(uint32_t now)
{
    (void)now;
}

int app_swerve_diag(char *buf, unsigned len)
{
    if (!s_swerve_ok) { snprintf(buf, len, "INIT FAILED"); return 2; }
    return SwerveAdapter_Diag(&s_chassis, s_swerve_started, buf, len);
}

void app_swerve_wheel_deg(float *target, float *meas)
{
    *target = s_chassis.target[SWERVE_LCD_WHEEL].angle * 57.2957795f;
    *meas   = s_chassis.meas[SWERVE_LCD_WHEEL].angle * 57.2957795f;
}
