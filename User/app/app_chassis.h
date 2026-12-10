/**
 * @file  app_chassis.h
 * @brief 【P2 分支】舵轮底盘。P1 不改这个文件。
 */
#ifndef APP_CHASSIS_H
#define APP_CHASSIS_H
#include <stdint.h>

void chassis_init(void);           /* 开机调一次（steer_home_start 之后） */
void chassis_1ms(void);            /* 1ms 中断，必须在 motor_ctrl_update / vesc_update 之前 */
void chassis_loop(uint32_t now);   /* 主循环，底盘以后要加的非实时逻辑写这里 */

/* 给屏幕 (ui_lcd.c) 用 */
int  app_swerve_diag(char *buf, unsigned len);        /* 底盘诊断文字：0 正常 1 等待 2 故障 */
void app_swerve_wheel_deg(float *target, float *meas); /* 屏幕显示用的那个轮 目标/实际 舵角 ° */

#endif
