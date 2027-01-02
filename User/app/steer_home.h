/**
 * @file  steer_home.h
 * @brief 舵向电机上电回正（4 路独立）：每个 3508 朝自己的找零方向慢转，本路光电挡住的瞬间
 *        记下角度，再转回这个角度（+ 机械偏置）作为零点，之后保持在零点。
 *
 * 编号一一对应（索引 w = 0~3 即 3508 ID(w+1)；运动学角位到这里的映射见 swerve_hw_adapter.c 的 k_wheel_group[]）：
 *   w=0：MOTOR_M3508_1（ID1）+ PHOTO_CH_STEER（PE13）+ VESC 31
 *   w=1：MOTOR_M3508_2（ID2）+ PHOTO_CH_2    （PE9） + VESC 32
 *   w=2：MOTOR_M3508_3（ID3）+ PHOTO_CH_3    （PA0） + VESC 33
 *   w=3：MOTOR_M3508_4（ID4）+ PHOTO_CH_4    （PA2） + VESC 34
 *
 * 每路流程（找光电和回正分开）：
 *   等电机在线（3s 超时）→ (开机就挡着则先转出去) → 慢转找光电
 *   → 命中光电：记下触发角，停在触发点（HOME_FOUND，不转回）
 *   → 四路都找到（或 FAIL）后，按遥控器按键 1 → 四路一起转回零点（触发点 + 偏置，HOME_RETURN）→ DONE
 * 按键 1 只在“等按键”这个阶段被占用，其他时候按下不响应（留给别的功能用）。
 * 某一路失败（电机不在线 / 转了 1.2 圈还没找到光电 / 回位超时）只关掉这一路电机并标 FAIL，
 * 其他轮子照常回正；四路都结束（DONE 或 FAIL）后底盘就可以开始运行，FAIL 的轮子不出力。
 *
 * 用法：app_init() 里 steer_home_start()，app_loop() 里一直调 steer_home_poll()。
 *       回正完成后用 steer_set_angle(w, deg, rpm) 控制方向（相对零点，输出轴 °）。
 */
#ifndef STEER_HOME_H
#define STEER_HOME_H

#include <stdint.h>
#include "bsp_photo.h"

#define STEER_WHEEL_NUM      4
#define STEER_HOME_RPM       20.0f    /* 找零速度，输出轴 rpm（20rpm = 120°/s）。越慢光电定位越准 */
#define STEER_RETURN_RPM     10.0f    /* 找到光电后转回零点的限速，输出轴 rpm */
#define STEER_HOME_ACCEL     100.0f   /* 回零时的加速度上限，输出轴 rpm/s（100 = 0.2s 加到 20rpm）。
                                         嫌启停还硬就再调小；回正完成后底盘会换成 SWERVE_STEER_ACCEL */
#define STEER_HOME_OFFSET    0.0f     /* 光电触发点到"轮子朝前"的偏置，输出轴 °（四路默认相同） */
/* 每路单独的偏置（用 steer_test 测试模式量出来的角度直接填这里；正前方时屏幕 cur 显示多少就填多少）。
 * 默认用 STEER_HOME_OFFSET，改完重新编译，下次上电回零直接回到正前方 */
#define STEER_HOME_OFFSET_1  (+14.0f)   /* w=0：MOTOR_M3508_1（ID1 / PE13） 实测 */
#define STEER_HOME_OFFSET_2  (-59.0f)   /* w=1：MOTOR_M3508_2（ID2 / PE9）  实测 */
#define STEER_HOME_OFFSET_3  (+14.0f)   /* w=2：MOTOR_M3508_3（ID3 / PA0）  实测 */
#define STEER_HOME_OFFSET_4  (+14.0f)   /* w=3：MOTOR_M3508_4（ID4 / PA2）  实测 */
#define STEER_HOME_MAX_DEG   430.0f   /* 转这么多还没找到 → 失败 */
#define STEER_HOME_TOL_DEG   0.5f     /* 回位到这个误差内算完成 */

typedef enum {
    HOME_IDLE = 0,
    HOME_WAIT_ONLINE,   /* 等电机反馈 */
    HOME_LEAVE,         /* 开机就挡着：先转出光电 */
    HOME_SEEK,          /* 慢转找光电 */
    HOME_FOUND,         /* 已找到光电，停在触发点，等遥控器按键 1 触发回正 */
    HOME_RETURN,        /* 转回零点（触发点 + 偏置） */
    HOME_DONE,
    HOME_FAIL,
} steer_home_state_t;

void steer_home_start(void);
void steer_home_poll(void);

/* ---- 单路查询 / 控制（w = 0~3，越界返回 IDLE / 0） ---- */
steer_home_state_t steer_home_state(uint8_t w);
const char *steer_home_state_name(uint8_t w);
uint8_t steer_home_fail_code(uint8_t w);   /* 1 不在线  2 找不到光电  3 回位超时 */
uint8_t steer_home_ok(uint8_t w);          /* 1 = 这一路回正成功（HOME_DONE） */

/** 回正成功后：转到相对零点的角度（输出轴 °），max_rpm <= 0 用默认限速 */
void steer_set_angle(uint8_t w, float deg, float max_rpm);
/** 当前相对零点的角度（输出轴 °），没回正时返回 0 */
float steer_get_angle(uint8_t w);
/** 回正得到的零点（电机自身坐标 out_angle_deg，输出轴 °）。只有 HOME_DONE 后才有意义 */
float steer_home_zero_deg(uint8_t w);

/** 这一路对应的电机下标（MOTOR_M3508_1~4），越界返回 -1 */
int steer_home_motor(uint8_t w);
/** 这一路对应的光电通道（PE13 / PE9 / PA0 / PA2），越界返回 PHOTO_CH_NUM */
photo_ch_t steer_home_photo(uint8_t w);

/* ---- 全体状态 ---- */
uint8_t steer_home_ok_count(void);      /* 回正成功的路数 0~4 */
uint8_t steer_home_all_done(void);      /* 1 = 四路全部 DONE */
uint8_t steer_home_all_finished(void);  /* 1 = 四路都结束（DONE 或 FAIL），底盘可以开始跑 */
uint8_t steer_home_found_count(void);   /* 已找到光电、停在触发点等按键的路数 0~4 */
uint8_t steer_home_waiting_trigger(void); /* 1 = 四路都已找到或失败，正等遥控器按键 1 触发回正 */

#endif
