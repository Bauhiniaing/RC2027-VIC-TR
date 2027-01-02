/**
 * @file  app_p1.c
 * @brief 【P1 分支专用】机械臂、电机测试、串口打印、屏幕。P2 不要改这个文件。
 *        由 app_main.c 调用 p1_init() / p1_1ms() / p1_loop()。
 *        ⚠ 先把电机架空再测！
 */
#include "app_p1.h"
#include "main.h"
#include "bsp_fdcan.h"
#include "dji_motor.h"
#include "motor_cfg.h"
#include "motor_ctrl.h"
#include "lcd.h"
#include "vofa.h"
#include "bsp_crsf.h"
#include "bsp_imu.h"
#include "DM_Motor.h"
#include "vesc.h"
#include "bsp_photo.h"
#include "bsp_lcd_key.h"
#include "ui_lcd.h"
#include "steer_home.h"
#include "arm.h"
#include "unitree_motor.h"
#include "robstride.h"
#include "rs_test.h"
#include "rs_rc.h"
#include "bsp_servo.h"
#include <stdio.h>
#include <math.h>

#define PRINT_PERIOD_MS 500  /* 打印 2Hz */

/* 1 = 用 VOFA+ 看波形调参（串口发二进制波形，状态表不再打印）；0 = 串口打印状态表 */
#define USE_VOFA        0   /* 0 = 串口每 500ms 打印电机状态文本；1 = VOFA+ 波形 */
#define VOFA_MOTOR      MOTOR_M3508_1  /* 开机默认看哪个电机，VOFA+ 里发 m=<下标> 可以换 */


/* 在这里写要测试的电机，单位都是输出轴的 */
/* ---------------- 宇树 8010 上电自转测试 ----------------
 * 1 = 上电后 ID 为 UNITREE_TEST_ID 的电机以输出轴 UNITREE_TEST_SPD 匀速转；0 = 关
 * 这个 ID 必须在 unitree_motor.c 的登记表里，否则无效。
 * 收到第一帧反馈之前驱动只发卸力帧，所以电机一连上就开始转。⚠ 先架空！测完改回 0 */
#define UNITREE_TEST_ENABLE  0
#define UNITREE_TEST_ID      0      /* 测哪个 ID 的电机 */
#define UNITREE_TEST_SPD     2.0f   /* 输出轴 rad/s（约 19 rpm），负数反转 */

/* ---------------- 达妙上电自转测试（查接线用） ----------------
 * 1 = 上电后 ID1(4340) 和 ID2(4310) 以 DM_TEST_SPD 匀速转；0 = 关
 * 电机使能完成（进入 RUN）后才会真正转。⚠ 先架空！测完改回 0 */
#define DM_TEST_ENABLE       0
#define DM_TEST_SPD          2.0f   /* 输出轴 rad/s，负数反转 */

/* ---------------- 角度环测试：8010 ID0 + 4340 ID1 + 4310 ID2 ----------------
 * 1 = 三台电机在 0° 和 ANGLE_TEST_DEG 之间来回转，每 ANGLE_TEST_PERIOD_MS 换一次目标；
 *     开了它，上面两个速度测试自动不生效。0 = 关
 * 0° = 上电位置。每次换目标前打印一行：各电机误差和是否到位。⚠ 先架空！测完改回 0 */
#define ANGLE_TEST_ENABLE    0

/* ---------------- 舵机遥控点动（TIM1_CH2 / PA9，180° 舵机） ----------------
 * 1 = SW1 拨到 2 档、SW2 拨到 1 档 且遥控在线时响应 (该档机械臂锁住):
 *     按住按键 1 = 角度增大，按住按键 2 = 角度减小，松开停在当前位置（按住转、松开停）。
 *     两个一起按 / 拨杆不在 2 1 / 失控 → 不动。按键 3/4 给灵足电机 (rs_rc.h), 不冲突。0 = 关 */
#define RC_SERVO_ENABLE      1
 *     两个一起按 / 拨杆不在 2 1 / 失控 → 不动。和机械臂 (SW 2 2 时用按键 1/2/3)、
 *     灵足电机 (SW 2 2 时用按键 4/5) 档位不同，不冲突。0 = 关 */
#define RC_SERVO_ENABLE      0     /* 底盘测试阶段关闭 */
#define RC_SERVO_SW1_POS     2        /* 拨杆 1 档位 */
#define RC_SERVO_SW2_POS     1        /* 拨杆 2 档位 (该档机械臂锁住, 按键 1/2 舵机, 3/4 灵足) */
#define RC_SERVO_BTN_POS     1        /* 按住 = 角度增大（往 180°） */
#define RC_SERVO_BTN_NEG     2        /* 按住 = 角度减小（往 0°） */
#define RC_SERVO_DIR         (+1)     /* 按键 1 实际往 0° 走就改成 -1 */
#define RC_SERVO_SPD_DEG_S   90.0f    /* 按住时角速度 °/s（0→180° 约 2s） */

/* ---------------- 灵足遥控手动正反转（见 rs_rc.h） ----------------
 * 1 = 上电等 ID1、ID2 在线并切到速度模式；SW1 拨到 2 档、SW2 拨到 1 档时 (该档机械臂锁住)，
 *     按住按键 3 = 两台同时正转，按住按键 4 = 两台同时反转，松开/失控/拨杆离开 2 1 就停。
 *     (按键 1/2 在该档给舵机；SW2=2 是机械臂关节点动, 用按键 2/3/5/6；SW2=0 无功能)
 *     这时 rs_test 和 Z 轴驱动都不运行（三者都用 ID1/ID2 或 ID2）。0 = 关。
 * ⚠ 先架空！测完改回 0 */
#define RS_RC_ENABLE         0     /* 底盘测试阶段关闭 */

/* ---------------- 灵足速度环 / 角度环测试（见 rs_test.h） ----------------
 * 1 = 上电后 ID1、ID2 先跑速度环（±5 rad/s），再跑角度环（0 → +360° → 0 → -360° → 0），
 *     串口每段打印一行 [RS-TEST]；这时 Z 轴驱动不运行。0 = 关。
 * ⚠ 先架空！测完改回 0 */
#define RS_TEST_ENABLE       0   /* 开了 RS_RC_ENABLE 时必须为 0 */

/* ---------------- 肩膀单测：上电让 8010 定住，然后向下转 ----------------
 * 1 = 启用（只动 8010，其他电机不动）；0 = 关。测完改回 0。
 * 关节角 = 8010 输出轴角 / 2（1:2 外齿）；向下 = 8010 输出轴角(m1)增大。
 * ⚠ 确认大臂下方 20° 内没有东西挡着，手放在电源开关旁 */
#define SHOULDER_TEST_ENABLE    0
#define SHOULDER_TEST_HOLD_MS   3000U    /* 先定住多久再转 */
#define SHOULDER_TEST_DEG       20.0f    /* 向下转多少度（大臂/关节角，向下为正） */
#define SHOULDER_TEST_SPD       0.2f     /* 关节角速度 rad/s（推满约 11.5°/s，20° 约 1.7s） */
#define SHOULDER_TEST_GEAR      2.0f     /* 8010 输出轴 -> 肩关节的减速比 */
/* 8010 位置模式增益（宇树协议原值，转子侧）。表里默认 kp 0.5 / kw 0.05 会来回晃：
 * kw 是阻尼，晃得厉害就加大（0.1 → 0.2 → 0.3）；跟随慢/掉角就把 kp 加大（0.5 → 1.0）。 */
#define SHOULDER_TEST_KP        1.0f
#define SHOULDER_TEST_KW        0.2f

#if SHOULDER_TEST_ENABLE
static void sh_set_pos(float deg)
{
    unitree_set_pos(0, deg, SHOULDER_TEST_SPD * SHOULDER_TEST_GEAR);
    unitree_set_gain(0, SHOULDER_TEST_KP, SHOULDER_TEST_KW);   /* set_pos 会先按表恢复默认增益，所以放后面 */
}

static void shoulder_test_poll(uint32_t now)
{
    static uint8_t  phase;      /* 0 = 等 8010 上线, 1 = 定住中, 2 = 下发了向下转, 3 = 到位 */
    static uint32_t t0;
    static float    hold_deg, tgt_deg;

    if (!unitree_is_online(0)) return;

    if (phase == 0U) {
        hold_deg = unitree_angle_deg(0);           /* 上电位置 */
        tgt_deg  = hold_deg + SHOULDER_TEST_DEG * SHOULDER_TEST_GEAR;
        t0 = now;
        sh_set_pos(hold_deg);
        printf("[SH] hold at %.2f (joint %.2f deg), down %.1f deg in %lu ms\r\n",
               hold_deg, hold_deg / SHOULDER_TEST_GEAR, SHOULDER_TEST_DEG, (unsigned long)SHOULDER_TEST_HOLD_MS);
        phase = 1U;
        return;
    }

    if (phase == 1U) {
        sh_set_pos(hold_deg);   /* 定住 */
        if (now - t0 >= SHOULDER_TEST_HOLD_MS) {
            t0 = now;
            sh_set_pos(tgt_deg);
            printf("[SH] go down: 8010 target %.2f (m1 +%.1f), now %.2f\r\n",
                   tgt_deg, SHOULDER_TEST_DEG * SHOULDER_TEST_GEAR, unitree_angle_deg(0));
            phase = 2U;
        }
        return;
    }

    if (phase == 2U) {
        sh_set_pos(tgt_deg);
        if (unitree_is_reached(0, 1.0f * SHOULDER_TEST_GEAR)) {
            printf("[SH] reached: m1 %.2f (joint %.2f deg) in %lu ms\r\n",
                   unitree_angle_deg(0), unitree_angle_deg(0) / SHOULDER_TEST_GEAR,
                   (unsigned long)(now - t0));
            phase = 3U;
        }
        return;
    }
    /* phase 3: 保持目标, 不再重复下发 */
    sh_set_pos(tgt_deg);
}
#endif

/* ---------------- 肘关节单测 (4340, FDCAN3 ID1)：上电定住，然后沿固定方向转 ----------------
 * 1 = 启用（只动 4340）；0 = 关。测完改回 0。
 * 方向固定为 m2 增大的方向（ELBOW_TEST_DEG > 0），看小臂是往上还是往下，用来定 ARM_J2_DIR。
 * ⚠ 确认小臂转动 10° 内没有东西挡着 */
#define ELBOW_TEST_ENABLE       0
#define ELBOW_TEST_ID           1U       /* 达妙 ID1 = 4340 肘 */
#define ELBOW_TEST_HOLD_MS      3000U    /* 先定住多久再转 */
#define ELBOW_TEST_DEG          (+50.0f) /* m2 增大的方向转 50°（实测 m2 增大 = 小臂往上） */
#define ELBOW_TEST_SPD          0.2f     /* rad/s（输出轴） */

#if ELBOW_TEST_ENABLE
static void elbow_test_poll(uint32_t now)
{
    static uint8_t  phase;      /* 0 = 等 4340 上线, 1 = 定住中, 2 = 已下发, 3 = 到位 */
    static uint32_t t0;
    static float    hold_deg, tgt_deg;

    if (!DM_Motor_IsOnline(ELBOW_TEST_ID)) return;

    if (phase == 0U) {
        hold_deg = DM_Motor_GetAngle(ELBOW_TEST_ID);
        tgt_deg  = hold_deg + ELBOW_TEST_DEG;
        DM_Motor_SetAngle(ELBOW_TEST_ID, hold_deg, ELBOW_TEST_SPD);
        t0 = now;
        printf("[EL] hold at %.2f deg, move %+.1f deg in %lu ms\r\n",
               hold_deg, ELBOW_TEST_DEG, (unsigned long)ELBOW_TEST_HOLD_MS);
        phase = 1U;
        return;
    }
    if (phase == 1U) {
        DM_Motor_SetAngle(ELBOW_TEST_ID, hold_deg, ELBOW_TEST_SPD);
        if (now - t0 >= ELBOW_TEST_HOLD_MS) {
            t0 = now;
            DM_Motor_SetAngle(ELBOW_TEST_ID, tgt_deg, ELBOW_TEST_SPD);
            printf("[EL] go: 4340 target %.2f (m2 %+.1f), now %.2f\r\n",
                   tgt_deg, ELBOW_TEST_DEG, DM_Motor_GetAngle(ELBOW_TEST_ID));
            phase = 2U;
        }
        return;
    }
    if (phase == 2U) {
        DM_Motor_SetAngle(ELBOW_TEST_ID, tgt_deg, ELBOW_TEST_SPD);
        if (DM_Motor_IsReached(ELBOW_TEST_ID)) {
            printf("[EL] reached: m2 %.2f in %lu ms\r\n",
                   DM_Motor_GetAngle(ELBOW_TEST_ID), (unsigned long)(now - t0));
            phase = 3U;
        }
        return;
    }
    DM_Motor_SetAngle(ELBOW_TEST_ID, tgt_deg, ELBOW_TEST_SPD);
}
#endif

/* ---------------- 2006 伸长测试：上电定住 -> 齿条伸出一段 ----------------
 * 1 = 启用（只动 2006）；0 = 关。测完改回 0。
 * 2006 输出轴角减小 = 齿条伸出（ARM_EXT_DIR = -1）。每 200ms 打印角度/转速/电流/温度。 */
#define EXT_MOVE_TEST_ENABLE    0
#define EXT_MOVE_TEST_HOLD_MS   3000U
#define EXT_MOVE_TEST_DEG       (-180.0f)  /* 输出轴角度增量，负 = 伸出；之前的全行程约 -370°，这里约一半 */
#define EXT_MOVE_TEST_SPD_RPM   15.0f      /* 输出轴限速 rpm（180° 约 2s） */

#if EXT_MOVE_TEST_ENABLE
static void ext_move_test_poll(uint32_t now)
{
    static uint8_t  phase;     /* 0 = 等 2006 上线, 1 = 定住中, 2 = 已下发, 3 = 到位 */
    static uint32_t t0, last;
    static float    hold, tgt;

    if (phase == 0U && dji_motor_is_online(MOTOR_M2006_1)) {
        const dji_motor_t *m = dji_motor_get(MOTOR_M2006_1);
        hold = m->out_angle_deg;
        tgt  = hold + EXT_MOVE_TEST_DEG;
        motor_ctrl_set_pos(MOTOR_M2006_1, hold, EXT_MOVE_TEST_SPD_RPM);
        t0 = now; last = now;
        printf("[EXT] hold at %.2f deg, extend %+.1f deg in %lu ms\r\n",
               hold, EXT_MOVE_TEST_DEG, (unsigned long)EXT_MOVE_TEST_HOLD_MS);
        phase = 1U;
        return;
    }
    if (phase >= 2U) {
        const dji_motor_t *m = dji_motor_get(MOTOR_M2006_1);
        if (now - last >= 200U) {
            last = now;
            printf("[EXT] deg %+.2f rpm %+.2f cur %d T %u%s\r\n",
                   m->out_angle_deg, m->out_speed_rpm, m->current, m->temperature,
                   phase == 3U ? " DONE" : "");
        }
        if (phase == 2U && fabsf(m->out_angle_deg - tgt) < 1.0f && fabsf(m->out_speed_rpm) < 2.0f) {
            printf("[EXT] reached %.2f deg in %lu ms\r\n", m->out_angle_deg, (unsigned long)(now - t0));
            phase = 3U;
        }
        return;
    }
    if (phase == 1U) {
        motor_ctrl_set_pos(MOTOR_M2006_1, hold, EXT_MOVE_TEST_SPD_RPM);
        if (now - t0 >= EXT_MOVE_TEST_HOLD_MS) {
            t0 = now;
            motor_ctrl_set_pos(MOTOR_M2006_1, tgt, EXT_MOVE_TEST_SPD_RPM);
            printf("[EXT] go: target %.2f deg\r\n", tgt);
            phase = 2U;
        }
    }
}
#endif

/* ---------------- 机械臂运动测试：进入 READY 后定住 3s -> 按序直线走到各姿态点, 每点停 2s ----------------
 * 1 = 启用；0 = 关。测完改回 0。
 * 第 1 点 (25,-35): 大臂从 44° 降到 25° (接近水平, 肩上重力矩变大), 小臂对地 -10°, 末端约 (911, 161) mm
 * 第 2 点 (40,-40): 回到上一轮验证过的点 (840, 355) mm */
#define ARM_MOVE_TEST_ENABLE    0
#define ARM_MOVE_TEST_HOLD_MS   3000U
#define ARM_MOVE_TEST_SETTLE_MS 2000U
#define ARM_MOVE_TEST_EXT       0.0f
static const float arm_move_seq[][2] = {
    { 25.0f, -35.0f },
    { 40.0f, -40.0f },
};
#define ARM_MOVE_SEQ_N  ((int)(sizeof(arm_move_seq) / sizeof(arm_move_seq[0])))

#if ARM_MOVE_TEST_ENABLE
static void arm_move_test_poll(uint32_t now)
{
    static uint8_t  phase;   /* 0 = 等 READY, 1 = 等 3s, 2 = 运动中, 3 = 到位保持, 4 = 全部完成 */
    static uint8_t  step;
    static uint32_t t0, last;
    float q1, q2, x, y, e;

    if (phase == 0U) {
        if (arm_state() != ARM_READY) return;
        t0 = now; last = now;
        printf("[ARM-T] READY, hold %lu ms then %d poses\r\n", (unsigned long)ARM_MOVE_TEST_HOLD_MS, ARM_MOVE_SEQ_N);
        phase = 1U;
        return;
    }
    if (phase == 1U) {
        if (now - t0 >= ARM_MOVE_TEST_HOLD_MS) {
            step = 0;
            int r = arm_move_pose(arm_move_seq[0][0], arm_move_seq[0][1], ARM_MOVE_TEST_EXT);
            printf("[ARM-T] P%d -> q1 %.1f q2 %.1f: arm_move_pose %d, GO\r\n",
                   step + 1, arm_move_seq[0][0], arm_move_seq[0][1], r);
            t0 = now; last = now;
            phase = (r == 0) ? 2U : 4U;
        }
        return;
    }
    if (phase == 2U) {
        if (now - last >= 200U) {
            last = now;
            arm_get_joint(&q1, &q2); arm_get_pos(&x, &y); arm_get_ext(&e);
            printf("[ARM-T] q1 %+6.2f q2 %+6.2f x %+7.1f y %+7.1f e %+6.1f %s\r\n",
                   q1, q2, x, y, e, arm_is_done() ? "DONE" : "...");
            if (arm_is_done()) {
                printf("[ARM-T] P%d reached in %lu ms\r\n", step + 1, (unsigned long)(now - t0));
                t0 = now; last = now;
                phase = 3U;
            }
        }
        return;
    }
    /* phase 3: 到位后每 500ms 打一次, 看静差和有没有往下沉; 停够 SETTLE_MS 走下一点 */
    if (now - last >= 500U) {
        last = now;
        arm_get_joint(&q1, &q2);
        printf("[ARM-T] P%d hold q1 %+6.2f q2 %+6.2f\r\n", step + 1, q1, q2);
    }
    if (now - t0 >= ARM_MOVE_TEST_SETTLE_MS) {
        step++;
        if (step < ARM_MOVE_SEQ_N) {
            int r = arm_move_pose(arm_move_seq[step][0], arm_move_seq[step][1], ARM_MOVE_TEST_EXT);
            printf("[ARM-T] P%d -> q1 %.1f q2 %.1f: arm_move_pose %d, GO\r\n",
                   step + 1, arm_move_seq[step][0], arm_move_seq[step][1], r);
            t0 = now; last = now;
            phase = (r == 0) ? 2U : 4U;
        } else {
            printf("[ARM-T] sequence complete, holding\r\n");
            last = now;
            phase = 4U;
        }
    }
    /* phase 4: 序列完成, 保持 (状态继续由 arm_print 每 500ms 打印) */
}
#endif
/* ---------------- 灵足 Z 轴（robstride.c，FDCAN3 ID2） ----------------
 * 1 = 正常跑 Z 轴；0 = 关闭（不初始化、不使能、不通信）。底盘测试阶段先关掉 */
#define RS_Z_ENABLE          0

/* ---------------- 机械臂 (见 arm.h) ----------------
 * 1 = 启用：串口每 500ms 打印一行 [ARM]/[ARM-CAL]（代替电机状态表）；
 *     SW1=2 且 SW2=2 档: 关节点动 —— 左摇杆前后 = 肩关节 q1 正/反转，右摇杆前后 = 肘关节 q2 正/反转
 *                        (直接驱动关节角, 不管末端; 软限位仍然生效);
 *                        按键 2/3 按住 = 伸出/缩回，按键 5/6 按住 = 4310 向下/向上，按键 1 打印一行示教点位 [TEACH]。
 *     SW1=2 且 SW2=1 档: 机械臂锁住 (原地保持, 不响应摇杆/按键 1~4);
 *                        该档按键 1/2 = 舵机, 3/4 = 灵足, 5/6 = PA10(VALVE) 高/低电平 (气缸)。
 *     原来的 SW 2/2 末端笛卡尔摇杆点动已关闭 (arm_jog 不再从遥控调用)。
 * arm.c 里 ARM_CALIBRATED = 0 时臂不会动，只打印标定数据。⚠ 第一次动先在空旷处、速度调小 */
#define ARM_ENABLE           1
#define ARM_JOG_MAX_MM_S     80.0f   /* 已停用: 原末端点动速度 */
#define ARM_ENABLE           0     /* 底盘测试阶段关闭 */
#define ARM_JOG_MAX_MM_S     80.0f   /* 摇杆推满时末端速度 */
#define ARM_JOG_DEADBAND     0.08f
#define ARM_JOG_X_SIGN       (+1)    /* 已停用 */
#define ARM_JOG_Y_SIGN       (+1)    /* 已停用 */
#define ARM_JQ1_JOG_DEG_S     10.0f   /* SW 2/2 关节点动: 左摇杆推满时肩 q1 角速度 度/秒 */
#define ARM_JQ2_JOG_DEG_S     20.0f   /* 右摇杆推满时肘 q2 角速度 度/秒 */
#define ARM_JQ1_SIGN         (+1)    /* 左摇杆前推 = q1 增大 (大臂往上转); 反了改 -1 */
#define ARM_JQ2_SIGN         (+1)    /* 右摇杆前推 = q2 增大 (小臂往上/伸直); 反了改 -1 */
#define ARM_EXT_JOG_MM_S     40.0f   /* 按键 2/3 伸缩点动速度 */
#define ARM_TOOL_JOG_DEG_S   20.0f   /* 按键 5/6 末端 4310 点动速度 度/秒 */
#define ANGLE_TEST_DEG       90.0f  /* 输出轴 度 */
#define ANGLE_TEST_SPD       2.0f   /* 转动速度 rad/s (输出轴) */
#define ANGLE_TEST_PERIOD_MS 3000U

static void test_start(void)
{
#if UNITREE_TEST_ENABLE && !ANGLE_TEST_ENABLE
    unitree_set_speed(UNITREE_TEST_ID, UNITREE_TEST_SPD);
#endif
    /* 2006 ID1 接 CAN2：输出轴转到 90°，限速 30 rpm。⚠ 板子要接电池供电，只插 USB 时 CAN 发不出去 */
    // motor_ctrl_set_pos(MOTOR_M2006_1, 90.0f, 30.0f);
    // motor_ctrl_set_speed(MOTOR_M2006_1, 60.0f); 
    /* 3508 调参：开机不动，在 VOFA+ 里发 spd=30 / pos=90 控制。3508 参数是借用 2006 的，先架空！ */
    // motor_ctrl_set_pos(MOTOR_M3508_1, 90.0f, 30.0f);

    /* 例子（去掉注释再用）：
     * motor_ctrl_set_speed(MOTOR_M3508_1, 60.0f);          // 3508 输出轴 60 rpm
     * motor_ctrl_set_pos(MOTOR_M2006_1, 90.0f, 30.0f);     // 2006 输出轴转到 90°，限速 30 rpm
     * motor_ctrl_set_open(MOTOR_M3508_2, 500);             // 直接给 500 电流
     */
}

/* ---------------- 遥控器测试：左摇杆前后 → U10(VESC) ----------------
 * 推得越多转得越快，回中停；遥控器失控时摇杆返回 0，电机停。
 * 3508 ID1 现在是舵向电机，由 steer_home.c 上电回正，摇杆不再控制它。
 * ⚠ 先把电机架空，最大速度先设小，确认方向和响应正常再加。 */
#define RC_TEST_ENABLE      1
#define RC_TEST_PERIOD_MS   10       /* 100Hz 更新目标值 */
#define RC_U10_MAX_ERPM     10000.0f /* 左摇杆推满时 U10 的电转速 ERPM（VESC 斜坡 10000 ERPM/s） */

#if RC_TEST_ENABLE
static void rc_test(void)
{
    rc_sticks_t sk = crsf_get_sticks();  /* 前推为正，-1 ~ +1，失控全 0 */

#if ARM_ENABLE
    /* 使能开关: 只有 SW1=2 且 SW2=2 档才允许控制机械臂 (关节摇杆 + 按键 2/3/5/6 + 按键 1 示教);
     * SW 2/1 档机械臂锁住 (原地保持, 按键 1/2 给舵机, 3/4 给灵足); 离开或失控 → 所有点动清零, 臂停在原地保持。 */
    int arm_en = (crsf_get_sw1() == 2 && crsf_get_sw2() == 2);

    if (arm_en) {
        /* SW 2/2 关节点动: 左摇杆前后 = 肩关节 q1 正/反转, 右摇杆前后 = 肘关节 q2 正/反转。
         * 直接驱动关节角速度 (度/秒), 推得越多转得越快, 回中停。方向反了改 ARM_JQ1_SIGN / ARM_JQ2_SIGN。
         * (原 SW 2/2 的末端笛卡尔点动已关闭) */
        float j1 = (fabsf(sk.ly) > ARM_JOG_DEADBAND) ? ARM_JQ1_SIGN * sk.ly * ARM_JQ1_JOG_DEG_S : 0.0f;
        float j2 = (fabsf(sk.ry) > ARM_JOG_DEADBAND) ? ARM_JQ2_SIGN * sk.ry * ARM_JQ2_JOG_DEG_S : 0.0f;
        arm_jog_joint(j1, j2);
    } else {
        arm_jog_joint(0.0f, 0.0f);   /* 锁住: 不给任何点动, arm_poll 保持当前关节角 */
    }

    /* 按键 2 按住 = 大臂伸出，按键 3 按住 = 缩回；都松开 = 停 */
    int ext_dir = arm_en ? (crsf_get_button(2) - crsf_get_button(3)) : 0;
    arm_jog_ext(ext_dir * ARM_EXT_JOG_MM_S);

    /* 按键 1 按下沿：打印示教点 (只在使能时; 2/1 档按键 1 是舵机) */
    static int last_k1;
    int k1 = arm_en && crsf_get_button(1);
    if (k1 && !last_k1) arm_teach();
    last_k1 = k1;

    /* 按键 5 按住 = 4310 向下转，按键 6 按住 = 4310 向上转；都松开 = 停 */
    int tool_dir = arm_en ? (crsf_get_button(6) - crsf_get_button(5)) : 0;
    arm_jog_tool(tool_dir * ARM_TOOL_JOG_DEG_S);

    /* SW 2/1 档 (机械臂锁住): 按键 5 = PA10 (VALVE, 气缸电磁阀) 输出高电平, 按键 6 = 输出低电平。
     * 按下沿切换一次, 松开后保持 (电平锁存); 拨杆离开该档也保持。上电时 GPIO 初始化是低电平。 */
    {
        static uint8_t valve_lvl;            /* 0 = 低, 1 = 高 */
        static int last_b5, last_b6;
        int valve_en = (crsf_get_sw1() == 2 && crsf_get_sw2() == 1);
        int b5 = valve_en && crsf_get_button(5);
        int b6 = valve_en && crsf_get_button(6);
        if (b5 && !last_b5 && !valve_lvl) {
            valve_lvl = 1;
            HAL_GPIO_WritePin(VALVE_GPIO_Port, VALVE_Pin, GPIO_PIN_SET);
            printf("[VALVE] PA10 = HIGH\r\n");
        }
        if (b6 && !last_b6 && valve_lvl) {
            valve_lvl = 0;
            HAL_GPIO_WritePin(VALVE_GPIO_Port, VALVE_Pin, GPIO_PIN_RESET);
            printf("[VALVE] PA10 = LOW\r\n");
        }
        last_b5 = b5; last_b6 = b6;
    }
#endif
    /* 摇杆只给机械臂和舵机用，这里不驱动 VESC */
}
#endif /* RC_TEST_ENABLE */

#if RC_SERVO_ENABLE
static void servo_rc_poll(uint32_t now)
{
    static uint32_t last, last_deg_print;
    static float deg = -1.0f;
    static int last_dir;
    if (deg < 0.0f) {
        /* 上电在中位，按当前脉宽反推角度 */
        deg = (float)(servo_get_us() - SERVO_PULSE_MIN_US) * SERVO_DEG_MAX /
              (float)(SERVO_PULSE_MAX_US - SERVO_PULSE_MIN_US);
        last = now;
    }
    uint32_t dt = now - last;
    last = now;

    int en  = crsf_is_connected() && crsf_get_sw1() == RC_SERVO_SW1_POS && crsf_get_sw2() == RC_SERVO_SW2_POS;
    int pos = en && crsf_get_button(RC_SERVO_BTN_POS);
    int neg = en && crsf_get_button(RC_SERVO_BTN_NEG);
    int dir = (pos && !neg) ? +1 : (neg && !pos) ? -1 : 0;   /* 两个一起按 = 不动 */

    if (dir != last_dir) {
        printf("[SERVO] %s  btn%u=%d btn%u=%d  deg %.1f\r\n", en ? "EN " : "OFF",
               (unsigned)RC_SERVO_BTN_POS, pos, (unsigned)RC_SERVO_BTN_NEG, neg, deg);
        last_dir = dir;
    }
    if (dir == 0 || dt == 0U) return;

    deg += (float)(RC_SERVO_DIR * dir) * RC_SERVO_SPD_DEG_S * (float)dt / 1000.0f;
    if (deg < 0.0f) deg = 0.0f;
    if (deg > SERVO_DEG_MAX) deg = SERVO_DEG_MAX;
    servo_set_deg(deg);

    if (now - last_deg_print >= 200U) {   /* 转动时 5Hz 打印角度 */
        last_deg_print = now;
        printf("[SERVO] deg %.1f  us %u\r\n", deg, (unsigned)servo_get_us());
    }
}
#endif

__attribute__((unused)) static void print_motors(void)
{
    uint32_t now = HAL_GetTick();
    printf("\r\n==== t=%lu ms ====\r\n", (unsigned long)now);

    for (int b = 1; b <= 3; b++) {
        FDCAN_HandleTypeDef *h = (b == 1) ? &hfdcan1 : (b == 2) ? &hfdcan2 : &hfdcan3;
        const bsp_fdcan_stat_t *s = bsp_fdcan_get_stat(h);
        printf("CAN%d rx=%lu tx=%lu tx_fail=%lu busoff=%lu\r\n", b,
               (unsigned long)s->rx_cnt, (unsigned long)s->tx_cnt,
               (unsigned long)s->tx_fail_cnt, (unsigned long)s->bus_off_cnt);
    }

    static const char *const k_mode[] = { "off", "open", "spd", "pos" };
    printf("%-10s %-6s bus id  %-4s %-3s %-4s %5s %6s %6s %4s %10s %9s\r\n",
           "name", "type", "st", "en", "mode", "ecd", "rpm", "cur", "T", "out_deg", "out_rpm");
    for (int i = 0; i < dji_motor_count(); i++) {
        const dji_motor_cfg_t *c = dji_motor_cfg(i);
        const dji_motor_t     *m = dji_motor_get(i);
        if (!dji_motor_is_online(i) && motor_ctrl_mode(i) == MOTOR_MODE_OFF) continue;  /* 没接也没用的不打印 */
        printf("%-10s %-6s  %d  %d  %-4s %-3s %-4s %5u %6d %6d %4u %10.2f %9.2f\r\n",
               c->name, dji_motor_type_name(c->type), bsp_fdcan_index(c->hcan), c->esc_id,
               dji_motor_is_online(i) ? "ON" : "--",
               dji_motor_is_active(i) ? "Y" : "-",
               k_mode[motor_ctrl_mode(i)],
               m->ecd, m->speed_rpm, m->current, m->temperature, m->out_angle_deg, m->out_speed_rpm);
    }

    /* 达妙电机(FDCAN3): 查"不转"时看这里
     *   pwr : PROBE=一直没收到反馈  CLR/ZERO/EN=卡在上电流程  RUN=已使能在发控制帧
     *   st  : 反馈状态码 1=使能 0=失能 8=过压 9=欠压 A=过流 B=MOS过温 C=线圈过温 D=通信丢失 E=过载
     *   rx  : 距离上次收到反馈多少 ms (never = 从没收到过)
     *   mode/pmax/vmax/tmax : 从电机读回的寄存器, mode 应为 1(MIT); 0xFF/0 = 没读到 */
    /* 宇树 8010: err 0=正常 1=过热 2=过流 3=过压 4=编码器; to=没回反馈次数 */
    for (int b = 0; b < UNITREE_BUS_NUM; b++) {
        const unitree_bus_stat_t *us = unitree_bus_stat((unitree_bus_t)b);
        printf("485_%d tx=%lu rx=%lu crc=%lu uart_err=%lu\r\n", b + 1, (unsigned long)us->tx_frames,
               (unsigned long)us->rx_frames, (unsigned long)us->crc_err, (unsigned long)us->uart_err);
    }
    printf("unitree unknown_id=%lu\r\n", (unsigned long)unitree_unknown_id_cnt);
    for (uint8_t i = 0; i <= UNITREE_ID_MAX; i++) {
        const unitree_motor_t *u = unitree_get(i);
        if (u == NULL) continue;   /* 没登记的 ID */
        printf("%-6s %s id%u T%3d err%u to=%-6lu deg%9.2f rad/s%7.2f Nm%6.2f\r\n",
               unitree_cfg(i)->name, unitree_is_online(i) ? "ON" : "--", unitree_cfg(i)->id,
               u->temp, u->merror, (unsigned long)u->timeout_cnt, u->out_deg, u->out_rad_s, u->out_Nm);
    }

    static const char *const k_pwr[] = { "PROBE", "CLR", "ZERO", "EN", "RUN" };
    printf("DM tx_drop=%lu unknown_id=%lu\r\n",
           (unsigned long)DM_Motor_TxDropCnt, (unsigned long)DM_Motor_UnknownIdCnt);
    printf("id type  pwr   st  rx(ms) mode  pmax  vmax  tmax   deg     rad/s  Nm\r\n");
    for (uint8_t id = DM_Motor_ID_MIN; id <= DM_Motor_ID_MAX; id++) {
        const DM_Motor_t *d = DM_Motor_GetMotor(id);
        if (d == NULL) continue;
        char rx[12];
        if (d->rx_tick == 0) snprintf(rx, sizeof(rx), "never");
        else snprintf(rx, sizeof(rx), "%lu", (unsigned long)(now - d->rx_tick));
        printf("%2u %-5s %-5s %X  %6s 0x%02lX %5.1f %5.1f %5.1f %7.1f %6.2f %5.2f\r\n",
               d->id, d->type == DM_J4310 ? "4310" : "4340",
               d->power_state <= DM_Motor_PWR_RUN ? k_pwr[d->power_state] : "?",
               d->state, rx, (unsigned long)d->ctrl_mode_read,
               d->pmax_read, d->vmax_read, d->tmax_read,
               d->position * 57.2957795f, d->speed, d->torque);
    }
}

void p1_init(void)
{
#if ARM_ENABLE
    arm_init();       /* 机械臂：8010 方案 B 零点，必须在 unitree_init() 之后 */
#endif
#if RS_RC_ENABLE
    rs_rc_init();     /* 灵足遥控手动正反转（ID1、ID2，SW1/SW2=2 时按键 4 正转 / 按键 5 反转），⚠ 架空 */
#elif RS_TEST_ENABLE
    rs_test_init();   /* 灵足速度环/角度环测试，⚠ 架空 */
#elif RS_Z_ENABLE
    rs_init();        /* 灵足 Z 轴（FDCAN3）：⚠ 上电时机构必须在高位，见 robstride.h */
#endif
    LCD_Init();
    lcd_key_init();   /* 屏幕五向键：PA5 ADC1_INP19，ADC 由 CubeMX 初始化 */
    ui_init();        /* 多页面显示，五向键切页，见 ui_lcd.h */
}

void p1_post_init(void)
{
    vofa_init(VOFA_MOTOR);
    test_start();
}

/* 1ms 中断里调（在电机更新之后） */
void p1_1ms(void)
{
    vofa_sample_isr();
}

void p1_loop(uint32_t now)
{
    static uint32_t last_print, last_rc;
#if RS_RC_ENABLE
    rs_rc_poll(now);  /* 灵足遥控手动正反转：按键/拨杆 → 速度目标，不阻塞 */
#elif RS_TEST_ENABLE
    rs_test_poll(now);
#elif RS_Z_ENABLE
    rs_poll(now);     /* 灵足 Z 轴：上电初始化 + 运动到位判断，不阻塞 */
#endif
#if RC_SERVO_ENABLE
    servo_rc_poll(now);   /* 舵机遥控点动：SW 2/1 时按键 1/2 按住转、松开停 */
#endif
    ui_poll(now);     /* 屏幕按键 + 页面刷新 */
#if ANGLE_TEST_ENABLE
    {
        /* 每圈都设一次目标(目标不变时只是查表); 原因同下面达妙速度测试 */
        static uint32_t sw_tick;
        static uint8_t  at_far;
        if (now - sw_tick >= ANGLE_TEST_PERIOD_MS) {
            float tgt = at_far ? ANGLE_TEST_DEG : 0.0f;
            if (sw_tick != 0U) {
                /* 换目标前打印本段结果: 误差(度)、是否到位 */
                printf("[ANGLE] tgt %.1f | 8010 err %+.2f %s | 4340 err %+.2f %s | 4310 err %+.2f %s\r\n",
                       tgt,
                       unitree_angle_deg(0) - tgt, unitree_is_reached(0, 1.0f) ? "OK" : "--",
                       DM_Motor_GetAngle(1) - tgt, DM_Motor_IsReached(1) ? "OK" : "--",
                       DM_Motor_GetAngle(2) - tgt, DM_Motor_IsReached(2) ? "OK" : "--");
            }
            sw_tick = now ? now : 1U;
            at_far = !at_far;
        }
        float tgt = at_far ? ANGLE_TEST_DEG : 0.0f;
        unitree_set_pos(0, tgt, ANGLE_TEST_SPD);
        DM_Motor_SetAngle(1, tgt, ANGLE_TEST_SPD);   /* 4340 */
        DM_Motor_SetAngle(2, tgt, ANGLE_TEST_SPD);   /* 4310 */
    }
#elif DM_TEST_ENABLE
    /* 不能放在 test_start()：main.c 在 app_init() 之后才调 DM_Motor_AllInit()，会把设定清掉。
     * 每圈设一次，目标不变时只是查表，开销很小 */
    DM_Motor_SetSpeed(1, DM_TEST_SPD);   /* 4340 */
    DM_Motor_SetSpeed(2, DM_TEST_SPD);   /* 4310 */
#endif
#if SHOULDER_TEST_ENABLE
    shoulder_test_poll(now);   /* 肩膀单测：上电定住 → 向下转 SHOULDER_TEST_DEG */
#endif
#if ELBOW_TEST_ENABLE
    elbow_test_poll(now);      /* 肘关节单测：上电定住 → 沿 m2 增大方向转 ELBOW_TEST_DEG */
#endif
#if EXT_MOVE_TEST_ENABLE
    ext_move_test_poll(now);   /* 2006 伸长测试：上电定住 → 伸出 EXT_MOVE_TEST_DEG */
#endif
#if ARM_ENABLE
    arm_poll();       /* 机械臂插补，内部 10ms 一次 */
#endif
#if ARM_MOVE_TEST_ENABLE
    arm_move_test_poll(now);   /* 首次运动测试：READY 后定住 3s → arm_move_pose */
#endif
#if RC_TEST_ENABLE
    if (now - last_rc >= RC_TEST_PERIOD_MS) {
        last_rc = now;
        rc_test();
    }
#else
    (void)last_rc;
#endif
#if USE_VOFA
    (void)last_print;
    vofa_poll();
#else
    if (now - last_print >= PRINT_PERIOD_MS) {
        last_print = now;
#if ARM_ENABLE
        arm_print();
#else
        print_motors();
#endif
    }
#endif
}
