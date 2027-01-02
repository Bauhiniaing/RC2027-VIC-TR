/**
 * @file  rs_rc.h
 * @brief 灵足 RobStride 遥控手动正反转（FDCAN3，私有协议扩展帧，ID1 / ID2 两台同时）。
 *
 * 使能条件：SW1 拨到 2 档、SW2 拨到 1 档（该档机械臂锁住），并且遥控器在线（crsf_is_connected()）。
 *   (SW2=2 机械臂关节点动 + 按键 2/3/5/6; SW2=1 机械臂锁住, 按键 1/2 舵机, 按键 3/4 灵足; SW2=0 无功能)
 * 按键（按住才转，松开即停）：
 *   按键 RS_RC_BTN_FWD（默认 3）按住 = 两台同时正转（+RS_RC_SPD rad/s）
 *   按键 RS_RC_BTN_REV（默认 4）按住 = 两台同时反转（-RS_RC_SPD rad/s）
 *   两个同时按住 / 都不按 / 拨杆不在 2 1 / 失控 → 目标速度 0
 *
 * 速度模式：电流限制 RS_RC_CUR_LIMIT、加速度 RS_RC_ACC（减速也受它限制，松手后约
 * RS_RC_SPD/RS_RC_ACC 秒停住）。上电后自动等电机应答 → 失能 → 速度模式 → 写限流/加速度
 * → 速度目标 0 → 使能，之后才响应按键。电机反馈带故障位 → STOP 并锁存 FAULT。
 *
 * ⚠ 和 Z 轴驱动 robstride.c（电机 ID 0x02）以及 rs_test.c（ID 1、2 自动测试）不能同时开，
 *    app_p1.c 里三个开关互斥。⚠ 先架空再测！只在主循环里调用。
 */
#ifndef RS_RC_H
#define RS_RC_H

#include <stdint.h>

#define RS_RC_NUM          2
#define RS_RC_IDS          { 1, 2 }   /* 电机 CAN ID（和 rs_test 一致） */
#define RS_RC_SPD          5.0f       /* 按钮按下时的目标转速 rad/s（约 48 rpm） */
#define RS_RC_CUR_LIMIT    3.0f       /* 速度模式电流限制 A */
#define RS_RC_ACC          20.0f      /* 速度模式加速度 rad/s^2（加减速都用它） */
#define RS_RC_BTN_FWD      3          /* 正转按键编号（1~6） */
#define RS_RC_BTN_REV      4          /* 反转按键编号（1~6） */
#define RS_RC_SW1_POS      2          /* 拨杆 1 使能档位 */
#define RS_RC_SW2_POS      1          /* 拨杆 2 使能档位 (2/1 档机械臂锁住, 按键 1/2 舵机) */
#define RS_RC_PRINT        1          /* 1 = 每 500ms 串口打印一行 [RS-RC] */

typedef enum {
    RS_RC_WAIT = 0,   /* 等电机应答 */
    RS_RC_INIT,       /* 正在发初始化帧 */
    RS_RC_RUN,        /* 已使能，速度模式 */
    RS_RC_FAULT,      /* 电机反馈带故障位，已 STOP，需 rs_rc_reset() 或重新上电 */
} rs_rc_state_t;

typedef struct {
    uint8_t  id;
    uint8_t  online;
    rs_rc_state_t state;
    uint8_t  fb_err;
    uint8_t  fb_mode;
    float    pos_rad;     /* 0x7019 */
    float    spd_rad_s;   /* 0x701B */
    float    temp_c;
    float    cmd_rad_s;   /* 最近一次写给电机的速度目标 */
    uint32_t rx_cnt;
} rs_rc_motor_t;

void rs_rc_init(void);
void rs_rc_poll(uint32_t now);
void rs_rc_reset(void);                      /* 清 FAULT，重新走初始化 */

uint8_t rs_rc_active(void);                  /* rs_rc_init() 调过 */
int     rs_rc_enabled(void);                 /* 拨杆 2/2 且遥控在线 */
float   rs_rc_command(void);                 /* 当前速度目标 rad/s（正转 +，反转 -，停 0） */
const rs_rc_motor_t *rs_rc_motor(int i);     /* i = 0 ~ RS_RC_NUM-1 */
const char *rs_rc_phase(void);               /* 屏幕用短字符串 */
const char *rs_rc_state_name(rs_rc_state_t s);

#endif
