/**
 * @file  steer_home.h
 * @brief 舵向电机上电回正：3508 ID1 朝一个方向慢转，光电挡住的瞬间记下角度，
 *        再转回这个角度（+ 机械偏置）作为零点，之后保持在零点。
 *
 * 流程：等电机在线 → (开机就挡着则先转出去) → 慢转找光电 → 转回触发点 → 完成
 * 失败（电机不在线 / 转了 1.2 圈还没找到 / 回位超时）会关掉电机，屏幕显示 HM FAIL。
 *
 * 用法：app_init() 里 steer_home_start()，app_loop() 里一直调 steer_home_poll()。
 *       回正完成后用 steer_set_angle() 控制方向（相对零点，输出轴 °）。
 */
#ifndef STEER_HOME_H
#define STEER_HOME_H

#include <stdint.h>

#define STEER_MOTOR          MOTOR_M3508_1
#define STEER_HOME_USE_EXTI  1        /* 1 = 用 PE13 外部中断；0 = 用 PE9 轮询 */
#define STEER_HOME_DIR       (+1)     /* 找零方向，反了改 -1 */
#define STEER_HOME_RPM       20.0f    /* 找零速度，输出轴 rpm（20rpm = 120°/s）。越慢光电定位越准 */
#define STEER_RETURN_RPM     10.0f    /* 找到光电后转回零点的限速，输出轴 rpm */
#define STEER_HOME_ACCEL     100.0f   /* 回零时的加速度上限，输出轴 rpm/s（100 = 0.2s 加到 20rpm）。
                                         嫌启停还硬就再调小；回正完成后底盘会换成 SWERVE_STEER_ACCEL */
#define STEER_HOME_OFFSET    0.0f     /* 光电触发点到"轮子朝前"的偏置，输出轴 ° */
#define STEER_HOME_MAX_DEG   430.0f   /* 转这么多还没找到 → 失败 */
#define STEER_HOME_TOL_DEG   0.5f     /* 回位到这个误差内算完成 */

typedef enum {
    HOME_IDLE = 0,
    HOME_WAIT_ONLINE,   /* 等电机反馈 */
    HOME_LEAVE,         /* 开机就挡着：先转出光电 */
    HOME_SEEK,          /* 慢转找光电 */
    HOME_RETURN,        /* 转回触发点 */
    HOME_DONE,
    HOME_FAIL,
} steer_home_state_t;

void steer_home_start(void);
void steer_home_poll(void);
steer_home_state_t steer_home_state(void);
const char *steer_home_state_name(void);
uint8_t steer_home_fail_code(void);    /* 1 不在线  2 找不到光电  3 回位超时 */

/** 回正完成后：转到相对零点的角度（输出轴 °），max_rpm <= 0 用默认限速 */
void steer_set_angle(float deg, float max_rpm);
/** 当前相对零点的角度（输出轴 °），没回正时返回 0 */
float steer_get_angle(void);
/** 回正得到的零点（电机自身坐标 out_angle_deg，输出轴 °）。只有 HOME_DONE 后才有意义。
 *  舵轮适配层用它作为"轮子朝车头正前方"的角度 */
float steer_home_zero_deg(void);

/* ---------------- 360° 精度测试 ----------------
 * 回正完成后调 steer_test_360()：负载朝找零方向再转一整圈，停在 +360°。
 * 转的过程中光电会再被挡一次，记下那一刻编码器算出的角度：
 *   减速比对、没打滑 → 两次触发之间正好 360°，误差 ≈ 0
 *   误差稳定偏大/偏小 → 减速比不对；误差每次都不一样 → 打滑/间隙/光电抖动
 * 可以连续调用，每次在当前目标上再加一圈。 */
typedef struct {
    uint32_t runs;        /* 测了几次 */
    uint8_t  busy;        /* 1 = 正在转 */
    uint8_t  hit;         /* 本次转动中光电触发过 */
    float    target;      /* 当前目标（相对零点 °） */
    float    err_photo;   /* 光电两次触发之间编码器角度 - 360（°） */
    float    err_stop;    /* 停稳后 实际 - 目标（°） */
} steer_test_t;

void steer_test_360(void);
const steer_test_t *steer_test_get(void);

#endif
