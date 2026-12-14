/**
 * @file  rs_test.h
 * @brief 灵足速度环 / 角度环上电自动测试（FDCAN3，私有协议，多台同时测）。
 *        ⚠ 电机必须架空！测试会连续转，角度环来回转 ±RS_TEST_POS_DEG。
 *
 * 开关：app_p1.c 里 RS_TEST_ENABLE = 1。打开时 Z 轴驱动（robstride.c）不运行。
 *
 * 流程（所有电机同时）：
 *   等电机在线（全部在线，或第一台在线后再等 3s）
 *   速度环：停止 → 速度模式 → 使能 → +SPD 3s → -SPD 3s → 0 2s
 *   角度环：停止 → CSP 模式 → 目标 = 当前 → 使能 → +DEG → 0 → -DEG → 0（每段 3s，0 = 进入角度环时的位置）
 *   完成后锁在 0 位置。RS_TEST_REPEAT = 1 则循环。
 *
 * 串口每段结束打印一行 [RS-TEST]：
 *   速度段：后半段平均转速、误差
 *   角度段：段末误差（度）、到位用时（|误差| < RS_TEST_POS_TOL_DEG 且 |速度| < 0.2 rad/s）
 */
#ifndef RS_TEST_H
#define RS_TEST_H

#include <stdint.h>

#define RS_TEST_NUM          2
#define RS_TEST_IDS          { 1, 2 }   /* 电机 CAN ID */
#define RS_TEST_SPD          5.0f       /* 速度环目标 rad/s（约 48 rpm） */
#define RS_TEST_CUR_LIMIT    3.0f       /* 速度模式电流限制 A */
#define RS_TEST_ACC          20.0f      /* 速度模式加速度 rad/s^2 */
#define RS_TEST_POS_DEG      360.0f     /* 角度环来回的角度 */
#define RS_TEST_POS_SPD      10.0f      /* CSP 限速 rad/s */
#define RS_TEST_POS_TOL_DEG  2.0f       /* 算到位的误差 */
#define RS_TEST_REPEAT       0          /* 1 = 测完从速度环重新开始 */

typedef struct {
    uint8_t  id;
    uint8_t  online;
    uint8_t  fault;      /* 1 = 测试中出过故障位，已停止 */
    float    pos_rad;    /* 0x7019 */
    float    spd_rad_s;  /* 0x701B */
    float    temp_c;
    uint8_t  fb_err;
    uint8_t  fb_mode;
    uint32_t rx_cnt;
} rs_test_motor_t;

void rs_test_init(void);
void rs_test_poll(uint32_t now);

uint8_t rs_test_active(void);                 /* rs_test_init() 调过 */
const rs_test_motor_t *rs_test_motor(int i);  /* i = 0 ~ RS_TEST_NUM-1 */
const char *rs_test_phase(void);              /* 屏幕用：当前段，如 "3/7 SPD +0.00" */
float rs_test_target(void);                   /* 当前段目标：速度 rad/s 或角度 度（相对 0 位置） */

#endif
