/**
 * @file    swerve_hw_adapter.h
 * @brief   舵轮硬件适配：把 3508（舵向）和 U10/VESC（驱动）接到 swerve_chassis 上。
 *
 *  swerve_chassis / swerve_kinematics 本身不依赖硬件；这一层是唯一知道
 *  电机、CAN、HAL 的地方。换电机只改 swerve_hw_adapter.c 里的映射和换算。
 *
 *  使用：
 *    1. 先确认下面标 TODO 的参数（轮半径、减速比、轮距轴距、电机映射、方向、零点）
 *    2. app_init 里（bsp_fdcan_init、dji_motor_init、motor_ctrl_init 之后）调用
 *         static SwerveChassis chassis;
 *         SwerveAdapter_Init(&chassis);
 *    3. 1 kHz 周期（例如 app_1ms_tick）里调用 Swerve_Update(&chassis)
 *    4. 上层用 Swerve_SetCommand(&chassis, &twist, SWERVE_MODE_ROBOT) 下发速度
 */
#ifndef SWERVE_HW_ADAPTER_H
#define SWERVE_HW_ADAPTER_H

#include <stdbool.h>
#include "swerve_chassis.h"

/* ---- TODO：实测后填写 ---- */
#define SWERVE_WHEEL_RADIUS_M   0.05f    /* 轮子半径 m（轮缘到轴心） */
#define SWERVE_DRIVE_GEAR       1.0f     /* 驱动减速比：电机转 / 轮转。直驱填 1 */
#define SWERVE_WHEELBASE_M      0.50f    /* 前后轮距 m */
#define SWERVE_TRACK_M          0.50f    /* 左右轮距 m */
#define SWERVE_STEER_MAX_RPM    200.0f   /* 舵向位置环限速，输出轴 rpm */

/**
 * @brief  初始化舵轮底盘（内部完成：VESC 反馈接收、DWT 时基、硬件接口、Swerve_Init）
 * @return Swerve_Init 的结果：false 表示参数或接口有问题
 */
bool SwerveAdapter_Init(SwerveChassis *chassis);

#endif /* SWERVE_HW_ADAPTER_H */
