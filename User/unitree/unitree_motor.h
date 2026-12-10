#ifndef __UNITREE_MOTOR_H
#define __UNITREE_MOTOR_H

/* =====================================================================
 *        宇树 GO-M8010-6 电机驱动 (RS485, 4Mbps, 板载两路 485)
 * =====================================================================
 *
 * 【硬件】达妙 DM-MC02 板载两路 RS485 (A/B 端子):
 *     UNITREE_BUS_485_1 = USART2  TX PD5 / RX PD6 / DE PD4
 *     UNITREE_BUS_485_2 = USART3  TX PD8 / RX PD9 / DE PB14
 *   串口在 CubeMX 里配 (4000000, Over Sampling 8, RS485 DE High 8/8, FIFO Enable, NVIC 开)。
 *   用哪个句柄见 unitree_motor.c 的 UNITREE_485_x_HANDLE (现在只配了 485_1 = huart2)。
 *   ⚠ stm32h7xx_it.c 的 USER CODE BEGIN USARTx_IRQn 0 里要有
 *         unitree_uart_irq(&huartx); return;
 *     CubeMX 重新生成后检查这段还在。
 *
 * 【登记表】unitree_motor.c 里的 g_unitree_cfg[], 一行一个电机: 名字、总线、电机 ID(0~14)、
 *   方向、默认刚度/阻尼。所有接口直接传电机 ID, 每个 ID 单独控制、互不影响。
 *   ID 在两路 485 之间也不能重复; 每路建议 ≤4 个 (每个电机都是 1kHz 刷新)。
 *   传了没登记的 ID: 这次调用无效, unitree_unknown_id_cnt++ (用来查 ID 写错)。
 *
 * 【调用】
 *   app_init():      unitree_init();
 *   1ms 中断里:      unitree_tick_1ms();
 *   主循环任意处:
 *     unitree_set_pos(0, 90.0f, 3.0f);   ID 0 输出轴转到 90°, 最快 3 rad/s, 用表里的 kp/kw
 *     unitree_set_speed(1, 5.0f);        ID 1 输出轴 5 rad/s
 *     unitree_set_torque(2, 2.0f);       ID 2 输出轴 2 N.m
 *     unitree_set_gain(0, kp, kw);       改 ID 0 的刚度/阻尼(转子侧, 见下)
 *     unitree_off(1);                    ID 1 卸力(FOC 模式, 所有量为 0)
 *
 * 【单位】接口都是输出轴的(已除减速比 6.33): 角度 度, 速度 rad/s, 力矩 N.m。
 *   kp / kw 是电机协议原值(转子侧, 0~25.6), 和宇树手册一致:
 *     转子力矩 = T + kp*(Pos-pos) + kw*(W-w)
 *   换到输出轴的等效刚度 ≈ kp * 6.33^2 (N.m/rad)。
 *
 * 【零点】角度相对上电后第一帧反馈。⚠ 电机单独断电重上电后编码器多圈计数会清零,
 *   零点就错了 —— 这时调 unitree_reset_zero(id) 或者整板重启。
 *
 * 【保护】50ms 收不到反馈判离线; 离线后再连上, 位置模式目标被重置为当前位置(防止猛冲)。
 * ===================================================================== */

#include "main.h"
#include <stdint.h>

#define UNITREE_GEAR_RATIO   6.33f   /* GO-M8010-6 减速比 */
#define UNITREE_OFFLINE_MS   50U

typedef enum {
    UNITREE_BUS_485_1 = 0,   /* USART2 */
    UNITREE_BUS_485_2 = 1,   /* USART3 */
    UNITREE_BUS_NUM
} unitree_bus_t;

#define UNITREE_ID_MAX       14U     /* 电机 ID 0~14 (15 是广播) */
#define UNITREE_MAX_MOTORS   8       /* 登记表最多几个电机 */

typedef enum {
    UNITREE_MODE_OFF = 0,  /* 卸力 */
    UNITREE_MODE_TORQUE,
    UNITREE_MODE_SPEED,
    UNITREE_MODE_POS,
    UNITREE_MODE_RAW,      /* unitree_set_raw 直接给协议量 */
} unitree_mode_t;

typedef struct {
    const char   *name;
    unitree_bus_t bus;
    uint8_t       id;       /* 电机 ID 0~14 (用宇树上位机改) */
    int8_t        dir;      /* 1 或 -1: 方向反了填 -1 */
    float         pos_kp;   /* 位置模式默认刚度 (转子侧) */
    float         pos_kw;   /* 位置模式默认阻尼 */
    float         spd_kw;   /* 速度模式默认阻尼 (= 速度环 P) */
} unitree_cfg_t;

/* 电机状态 (只读) */
typedef struct {
    /* 反馈, 协议原值 (转子侧) */
    uint8_t  mode;          /* 0 锁定 1 FOC 2 校准 */
    int8_t   temp;          /* ℃ */
    uint8_t  merror;        /* 0 正常 1 过热 2 过流 3 过压 4 编码器故障 */
    uint16_t force;         /* 足端力传感器 ADC */
    float    rotor_T;       /* N.m */
    float    rotor_W;       /* rad/s */
    float    rotor_pos;     /* rad (多圈) */
    /* 输出轴 (已减速比、方向、零点) */
    float    out_deg;
    float    out_rad_s;
    float    out_Nm;
    float    zero_rotor_pos;
    uint8_t  zero_ok;
    uint8_t  zero_ref_on;   /* 1 = 用 unitree_set_zero_ref 的参考转子角定零点 (方案 B) */
    float    zero_ref;      /* 参考姿态时的转子角 rad (原始值, 不含方向) */
    uint32_t rx_tick;       /* 最近一次收到反馈的 ms, 0 = 从没收到 */
    uint32_t rx_cnt, tx_cnt, timeout_cnt, err_cnt;
} unitree_motor_t;

typedef struct {
    uint32_t tx_frames, rx_frames, crc_err, uart_err, rx_bytes;
} unitree_bus_stat_t;

void unitree_init(void);
void unitree_uart_irq(UART_HandleTypeDef *huart);   /* 放在 USARTx_IRQHandler 里 */
void unitree_tick_1ms(void);
extern volatile uint32_t unitree_unknown_id_cnt;

/* 以下接口都直接传电机 ID (0~14) */

void unitree_set_pos(uint8_t id, float out_deg, float max_rad_s);   /* max_rad_s <= 0 用 UNITREE_DEFAULT_POS_SPD */
void unitree_set_speed(uint8_t id, float out_rad_s);
void unitree_set_torque(uint8_t id, float out_Nm);
void unitree_set_gain(uint8_t id, float kp, float kw);
void unitree_set_raw(uint8_t id, uint8_t mode, float rotor_T, float rotor_W, float rotor_pos, float kp, float kw);
void unitree_off(uint8_t id);
void unitree_reset_zero(uint8_t id);
/* 方案 B 零点: 转子编码器只有单圈绝对, 断电丢圈数。给出"参考姿态时的转子角"(标定一次),
 * 上电第一帧自动选最近的那一圈, 使 out_deg = 相对参考姿态的输出轴角度。
 * 前提: 上电时离参考姿态 < ±28°(输出轴, = 半圈转子 / 6.33)。 */
void unitree_set_zero_ref(uint8_t id, float ref_rotor_rad);

uint8_t  unitree_is_online(uint8_t id);
float    unitree_angle_deg(uint8_t id);
float    unitree_speed(uint8_t id);      /* 输出轴 rad/s */
float    unitree_torque(uint8_t id);     /* 输出轴 N.m */
uint8_t  unitree_is_reached(uint8_t id, float tol_deg);
unitree_mode_t unitree_mode(uint8_t id);
const unitree_motor_t *unitree_get(uint8_t id);
const unitree_cfg_t   *unitree_cfg(uint8_t id);
const unitree_bus_stat_t *unitree_bus_stat(unitree_bus_t bus);

#endif
