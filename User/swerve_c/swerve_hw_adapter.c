/**
 * @file    swerve_hw_adapter.c
 * @brief   舵轮硬件适配实现：3508 舵向 + U10 (VESC) 驱动
 *
 *  轮位 i 的约定见 swerve_chassis.h：0 左前、1 右前、2 右后、3 左后。
 *  下面三张表决定每个轮子用哪个电机，以及方向和零点。
 */
#include "swerve_hw_adapter.h"

#include <math.h>
#include <string.h>

#include "main.h"
#include "motor_cfg.h"
#include "motor_ctrl.h"
#include "dji_motor.h"
#include "vesc.h"

#define DEG2RAD     0.0174532925f
#define RAD2DEG     57.2957795f
#define TWO_PI_F    6.28318530717959f

/* ---- TODO：电机映射（轮位 -> 舵向 3508 / 驱动 U10）。按实际安装确认 ---- */
static const int     k_steer_motor[SWERVE_WHEEL_NUM] = { MOTOR_M3508_1, MOTOR_M3508_2, MOTOR_M3508_3, MOTOR_M3508_4 };
static const vesc_idx_t k_drive_vesc[SWERVE_WHEEL_NUM] = { VESC_U10_1, VESC_U10_2, VESC_U10_3, VESC_U10_4 };

/* ---- TODO：方向。某个轮子正转时车往后走，把它的符号改成 -1 ---- */
static const float k_steer_sign[SWERVE_WHEEL_NUM] = { 1.0f, 1.0f, 1.0f, 1.0f };   /* 舵向：电机角度正方向 = 车体逆时针？ */
static const float k_drive_sign[SWERVE_WHEEL_NUM] = { 1.0f, 1.0f, 1.0f, 1.0f };   /* 驱动：正 = 轮子沿舵角方向滚动 */

/* ---- TODO：舵向零点（deg）。轮子朝车头正前时，3508 输出轴的角度 ----
 * 3508 的零点是上电时的位置。若每次上电都把轮子对正，可以填 0；
 * 否则把对正时读到的角度填进来。 */
static const float k_steer_zero_deg[SWERVE_WHEEL_NUM] = { 0.0f, 0.0f, 0.0f, 0.0f };

/* 轮位索引，作为各接口的 ctx 传回来（ctx 指向这里的元素） */
static uint8_t k_wheel_id[SWERVE_WHEEL_NUM] = { 0, 1, 2, 3 };

/* ---------------- 时基：DWT 周期计数器，微秒精度 ---------------- */
static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint32_t get_us(void)
{
    return DWT->CYCCNT / (SystemCoreClock / 1000000U);
}

/* ---------------- 舵向（3508，位置环在 motor_ctrl 里） ----------------
 * 逻辑角 a（rad）与电机输出轴角 p（deg）的关系：p = sign·a_deg + zero
 *                                             a = sign·(p - zero)            */
static void steer_set_angle(void *ctx, float rad)
{
    uint8_t w = *(const uint8_t *)ctx;
    float phys = k_steer_sign[w] * (rad * RAD2DEG) + k_steer_zero_deg[w];
    motor_ctrl_set_pos(k_steer_motor[w], phys, SWERVE_STEER_MAX_RPM);
}

static float steer_get_angle(void *ctx)
{
    uint8_t w = *(const uint8_t *)ctx;
    const dji_motor_t *m = dji_motor_get(k_steer_motor[w]);
    float deg = k_steer_sign[w] * (m->out_angle_deg - k_steer_zero_deg[w]);
    return deg * DEG2RAD;
}

static void steer_set_free(void *ctx)
{
    uint8_t w = *(const uint8_t *)ctx;
    motor_ctrl_off(k_steer_motor[w]);
}

static bool steer_is_online(void *ctx)
{
    uint8_t w = *(const uint8_t *)ctx;
    return dji_motor_is_online(k_steer_motor[w]) != 0;
}

/* ---------------- 驱动（U10 / VESC，速度用 ERPM） ----------------
 *   轮子线速 v → 轮转速 n_w = v/(2πr)·60 → 电机机械转速 = n_w·减速比
 *   ERPM = 机械转速 · 极对数                                              */
static void drive_set_speed(void *ctx, float mps)
{
    uint8_t w = *(const uint8_t *)ctx;
    float wheel_rpm = mps / (TWO_PI_F * SWERVE_WHEEL_RADIUS_M) * 60.0f;
    float erpm = k_drive_sign[w] * wheel_rpm * SWERVE_DRIVE_GEAR * VESC_POLE_PAIRS;
    vesc_set_erpm((uint8_t)k_drive_vesc[w], erpm);
}

static float drive_get_speed(void *ctx)
{
    uint8_t w = *(const uint8_t *)ctx;
    float erpm = 0.0f;
    if (!vesc_get_erpm((uint8_t)k_drive_vesc[w], &erpm)) {
        return 0.0f;    /* 掉线时由 is_online 报故障，这里给 0 即可 */
    }
    float wheel_rpm = erpm / VESC_POLE_PAIRS / SWERVE_DRIVE_GEAR;
    return k_drive_sign[w] * wheel_rpm / 60.0f * TWO_PI_F * SWERVE_WHEEL_RADIUS_M;
}

static bool drive_is_online(void *ctx)
{
    uint8_t w = *(const uint8_t *)ctx;
    float erpm;
    return vesc_get_erpm((uint8_t)k_drive_vesc[w], &erpm);
}

/* ---------------- 对外 ---------------- */
bool SwerveAdapter_Init(SwerveChassis *chassis)
{
    SwerveConfig cfg;
    SwerveHw hw;
    int i;

    if (chassis == NULL) {
        return false;
    }
    memset(&hw, 0, sizeof(hw));

    Swerve_DefaultConfig(&cfg, SWERVE_WHEELBASE_M, SWERVE_TRACK_M);
    /* TODO：cfg.max_wheel_speed 应改成实际最高轮速（m/s） */

    vesc_init();    /* 挂接 VESC 状态帧接收 */
    dwt_init();

    for (i = 0; i < SWERVE_WHEEL_NUM; i++) {
        hw.steer[i].set_angle  = steer_set_angle;
        hw.steer[i].get_angle  = steer_get_angle;
        hw.steer[i].set_free   = steer_set_free;
        hw.steer[i].is_online  = steer_is_online;
        hw.steer[i].ctx        = &k_wheel_id[i];

        hw.drive[i].set_speed  = drive_set_speed;
        hw.drive[i].get_speed  = drive_get_speed;
        hw.drive[i].is_online  = drive_is_online;
        /* set_brake / set_free / get_current 留 NULL：
         * 刹车和卸力都退化为 set_speed(0)，靠 VESC 斜坡停车 */
        hw.drive[i].ctx        = &k_wheel_id[i];
    }
    hw.get_us = get_us;

    return Swerve_Init(chassis, &cfg, &hw);
}
