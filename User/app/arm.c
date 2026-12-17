/**
 * @file  arm.c
 * @brief 机械臂: 零点映射、软限位、末端直线插补、摇杆点动、末端固定动作。见 arm.h。
 */
#include "arm.h"
#include "arm_kin.h"
#include "main.h"
#include "unitree_motor.h"
#include "DM_Motor.h"
#include "dji_motor.h"
#include "motor_cfg.h"
#include "motor_ctrl.h"
#include <math.h>
#include <stdio.h>

/* ============================ 配置 (TODO: 全部按实物填) ============================ */
#ifndef ARM_CALIBRATED
#define ARM_CALIBRATED      0          /* 0 = 还没标定, 只打印不动作; 标定完改 1 */
#endif

/* 几何 */
#ifndef ARM_L1_MIN_MM
#define ARM_L1_MIN_MM       300.0f     /* TODO 齿条完全缩回(上电位置)时 8010 轴 -> 4340 肘轴 */
#endif
#ifndef ARM_L2_MM
#define ARM_L2_MM           250.0f     /* TODO 4340 肘轴 -> 末端工作点 */
#endif
#ifndef ARM_ELBOW
#define ARM_ELBOW           (+1)       /* 逆解选肘: +1 = q2 > 0, -1 = q2 < 0。选和参考姿态同号的那个 */
#endif
#ifndef ARM_Q2_ABSOLUTE
/* 0 = 4310 装在肘部随大臂转, 测的是相对角 q2;
 * 1 = 4310 装在底座经带/连杆驱动小臂, 测的是小臂对地角 q1+q2 (此时 ARM_J2_REF_DEG 填对地角) */
#define ARM_Q2_ABSOLUTE     0
#endif

/* 关节 1: 8010 肩 */
#define ARM_J1_ID           0U
#define ARM_J1_REF_ROTOR    0.0f       /* TODO 参考姿态时 [ARM-CAL] 打印的 rotor (rad) */
#define ARM_J1_REF_DEG      0.0f       /* TODO 参考姿态时 q1 (大臂与水平线夹角, 度) */
#define ARM_J1_DIR          (+1)       /* TODO 电机角增大时 q1 增大 = +1, 否则 -1 */

/* 关节 2: 4340 肘 (原来是 4310, 已和末端互换) */
#define ARM_J2_ID           1U
#define ARM_J2_REF_MOTOR    0.0f       /* TODO 参考姿态时 [ARM-CAL] 打印的 m2 (度) */
#define ARM_J2_REF_DEG      0.0f       /* TODO 参考姿态时 q2 (度) */
#define ARM_J2_DIR          (+1)       /* TODO */

/* 大臂伸缩: 2006 + 齿轮齿条。⚠ 上电时必须完全缩回 (上电位置 = 伸出 0mm) */
#define ARM_EXT_MOTOR       MOTOR_M2006_1   /* TODO 实际接的是哪个 2006 */
#define ARM_EXT_MM_PER_DEG  0.1745f    /* TODO 输出轴转 1° 齿条走多少 mm = π*分度圆直径/360 (例: d=20mm -> 0.1745) */
#define ARM_EXT_DIR         (+1)       /* TODO 2006 输出轴角增大时齿条伸出 = +1, 否则 -1 */
#define ARM_EXT_MAX_MM      150.0f     /* TODO 最大伸出量 (软限位) */
#define ARM_EXT_SPD_MM_S    60.0f      /* 伸缩速度 */
#define ARM_EXT_REACH_MM    1.0f       /* 到位容差 */
#define ARM_EXT_BOOT_TOL_MM 5.0f       /* 上电时伸缩读数允许偏差 */

/* 末端 4310 (原来是 4340, 已和肘互换) */
#define ARM_TOOL_ID         2U
#define ARM_TOOL_SPD        3.0f       /* rad/s */

/* 软限位 (关节角, 度) TODO 按机械干涉填 */
#define ARM_Q1_MIN_DEG      (-10.0f)
#define ARM_Q1_MAX_DEG      (120.0f)
#define ARM_Q2_MIN_DEG      (-150.0f)
#define ARM_Q2_MAX_DEG      (150.0f)

/* 运动 */
#define ARM_PERIOD_MS       10U
#define ARM_LIN_SPD_MM_S    150.0f     /* arm_move_to 末端直线速度 */
#define ARM_JOINT_MAX_SPD   8.0f       /* 发给电机的限速 rad/s, 要比插补需要的快, 只作保护 */
#define ARM_REACH_TOL_DEG   1.0f
#define ARM_BOOT_TOL_DEG    15.0f      /* 上电时 8010 离参考姿态允许偏差 (理论极限 28°) */
#define ARM_OFFLINE_MS      500U
/* ================================================================================ */

#define D2R  0.0174532925f
#define R2D  57.2957795f

/* l1 不是常数: = ARM_L1_MIN_MM + 伸缩指令 s_ecmd, 每个周期更新 */
static arm_kin_t s_kin = { ARM_L1_MIN_MM, ARM_L2_MM, ARM_ELBOW };

static arm_state_t s_state;
static arm_fault_t s_fault;
static float s_cx, s_cy;          /* 当前插补点 (指令) */
static float s_pq1, s_pq2;        /* 上一次下发的关节角 (度), 用来算关节速度 */
static float s_tx, s_ty;          /* 目标点 */
static float s_jvx, s_jvy;        /* 点动速度, 非 0 = 点动中 */
static uint8_t s_jog;
static float s_ecmd;              /* 伸缩当前指令 (mm, 按斜坡走) */
static float s_etgt;              /* 伸缩目标 (mm) */
static float s_ejog;              /* 伸缩点动速度 mm/s, 非 0 = 点动中 */
static uint32_t s_tick, s_offline_since;

/* ---------- 关节角 <-> 电机角 ---------- */
static float j1_motor(float q1_deg) { return ARM_J1_DIR * (q1_deg - ARM_J1_REF_DEG); }
static float j2_motor(float q1_deg, float q2_deg)
{
#if ARM_Q2_ABSOLUTE
    float phi = q1_deg + q2_deg;
#else
    float phi = q2_deg; (void)q1_deg;
#endif
    return ARM_J2_REF_MOTOR + ARM_J2_DIR * (phi - ARM_J2_REF_DEG);
}

static int online(void)
{
    return unitree_is_online(ARM_J1_ID) && DM_Motor_IsOnline(ARM_J2_ID) && dji_motor_is_online(ARM_EXT_MOTOR);
}

/* 伸缩量 mm <-> 2006 输出轴角 (相对上电位置) */
static float ext_motor_deg(float mm) { return ARM_EXT_DIR * mm / ARM_EXT_MM_PER_DEG; }

static float ext_meas_mm(void)
{
    const dji_motor_t *m = dji_motor_get(ARM_EXT_MOTOR);
    return m ? ARM_EXT_DIR * m->out_angle_deg * ARM_EXT_MM_PER_DEG : 0.0f;
}

static int ext_ok(float mm) { return mm >= 0.0f && mm <= ARM_EXT_MAX_MM; }

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

int arm_get_joint(float *q1_deg, float *q2_deg)
{
    if (!online()) return -1;
    float q1 = ARM_J1_REF_DEG + ARM_J1_DIR * unitree_angle_deg(ARM_J1_ID);
    float p  = ARM_J2_REF_DEG + ARM_J2_DIR * (DM_Motor_GetAngle(ARM_J2_ID) - ARM_J2_REF_MOTOR);
#if ARM_Q2_ABSOLUTE
    p -= q1;
#endif
    *q1_deg = q1;
    *q2_deg = p;
    return 0;
}

int arm_get_ext(float *mm)
{
    if (!dji_motor_is_online(ARM_EXT_MOTOR)) return -1;
    *mm = ext_meas_mm();
    return 0;
}

int arm_get_pos(float *x_mm, float *y_mm)
{
    float q1, q2;
    if (arm_get_joint(&q1, &q2)) return -1;
    arm_kin_t k = s_kin;
    k.l1 = ARM_L1_MIN_MM + ext_meas_mm();   /* 实测位置用实测伸缩量 */
    arm_kin_fk(&k, q1 * D2R, q2 * D2R, x_mm, y_mm);
    return 0;
}

static int joint_ok(float q1_deg, float q2_deg)
{
    return q1_deg >= ARM_Q1_MIN_DEG && q1_deg <= ARM_Q1_MAX_DEG &&
           q2_deg >= ARM_Q2_MIN_DEG && q2_deg <= ARM_Q2_MAX_DEG;
}

/* 点 (x,y) 能不能到: 能就给出关节角(度) */
static int solve_l1(float l1, float x, float y, float *q1_deg, float *q2_deg)
{
    float q1, q2;
    arm_kin_t k = s_kin;
    k.l1 = l1;
    if (arm_kin_ik(&k, x, y, &q1, &q2)) {
#ifdef ARM_DEBUG
        printf("[DBG] ik fail x=%.2f y=%.2f\r\n", x, y);
#endif
        return -1;
    }
    q1 *= R2D; q2 *= R2D;
    if (!joint_ok(q1, q2)) {
#ifdef ARM_DEBUG
        printf("[DBG] limit x=%.2f y=%.2f q1=%.2f q2=%.2f\r\n", x, y, q1, q2);
#endif
        return -1;
    }
    *q1_deg = q1; *q2_deg = q2;
    return 0;
}

/* 用当前大臂长度解 */
static int solve(float x, float y, float *q1_deg, float *q2_deg)
{
    return solve_l1(s_kin.l1, x, y, q1_deg, q2_deg);
}

static void send_joint(float q1_deg, float q2_deg)
{
    unitree_set_pos(ARM_J1_ID, j1_motor(q1_deg), ARM_JOINT_MAX_SPD);
    DM_Motor_SetAngle(ARM_J2_ID, j2_motor(q1_deg, q2_deg), ARM_JOINT_MAX_SPD);
    /* 伸缩指令本身已按斜坡走, 这里限速给斜坡速度的 2 倍只作保护 */
    float rpm = 2.0f * ARM_EXT_SPD_MM_S / ARM_EXT_MM_PER_DEG / 6.0f;   /* deg/s -> rpm */
    motor_ctrl_set_pos(ARM_EXT_MOTOR, ext_motor_deg(s_ecmd), rpm);
}

static void fault(arm_fault_t f)
{
    s_state = ARM_FAULT;
    s_fault = f;
    unitree_off(ARM_J1_ID);
    motor_ctrl_off(ARM_EXT_MOTOR);
    printf("[ARM] FAULT %d\r\n", (int)f);
}

/* ---------- 接口 ---------- */
void arm_init(void)
{
#if ARM_CALIBRATED
    unitree_set_zero_ref(ARM_J1_ID, ARM_J1_REF_ROTOR);
    s_state = ARM_WAIT;
#else
    s_state = ARM_UNCAL;
#endif
    s_fault = ARM_FAULT_NONE;
}

int arm_move_to(float x, float y)
{
    float q1, q2;
    if (s_state != ARM_READY) return -2;
    if (solve(x, y, &q1, &q2)) return -1;
    s_jog = 0;
    s_tx = x; s_ty = y;
    return 0;
}

int arm_move_joint(float q1_deg, float q2_deg)
{
    float x, y;
    if (!joint_ok(q1_deg, q2_deg)) return -1;
    arm_kin_fk(&s_kin, q1_deg * D2R, q2_deg * D2R, &x, &y);
    return arm_move_to(x, y);
}

int arm_set_ext(float mm)
{
    float q1, q2;
    if (s_state != ARM_READY) return -2;
    if (!ext_ok(mm)) return -1;
    /* 伸缩完成后当前目标点必须还够得着 (中间过程每步再检查) */
    if (solve_l1(ARM_L1_MIN_MM + mm, s_tx, s_ty, &q1, &q2)) return -1;
    s_ejog = 0;
    s_etgt = mm;
    return 0;
}

int arm_move_pose(float q1_deg, float q2_deg, float ext_mm)
{
    float x, y, a, b;
    if (s_state != ARM_READY) return -2;
    if (!joint_ok(q1_deg, q2_deg) || !ext_ok(ext_mm)) return -1;
    arm_kin_t k = s_kin;
    k.l1 = ARM_L1_MIN_MM + ext_mm;
    arm_kin_fk(&k, q1_deg * D2R, q2_deg * D2R, &x, &y);
    /* 插补和伸缩同时进行: 目标点在现在的长度下也必须可达 */
    if (solve(x, y, &a, &b)) return -1;
    s_jog = 0; s_ejog = 0;
    s_tx = x; s_ty = y;
    s_etgt = ext_mm;
    return 0;
}

void arm_jog_ext(float v_mm_s)
{
    if (s_state != ARM_READY) return;
    if (v_mm_s == 0.0f) {
        if (s_ejog != 0.0f) { s_etgt = s_ecmd; s_ejog = 0; }   /* 松手停在原地 */
        return;
    }
    s_ejog = v_mm_s;
}

void arm_jog(float vx, float vy)
{
    if (s_state != ARM_READY) return;
    if (vx == 0.0f && vy == 0.0f) {
        if (s_jog) { s_tx = s_cx; s_ty = s_cy; s_jog = 0; }   /* 松手就停在原地 */
        return;
    }
    s_jog = 1;
    s_jvx = vx; s_jvy = vy;
}

void arm_tool(float deg)
{
    DM_Motor_SetAngle(ARM_TOOL_ID, deg, ARM_TOOL_SPD);
}

void arm_poll(void)
{
    uint32_t now = HAL_GetTick();
    if (now - s_tick < ARM_PERIOD_MS) return;
    float dt = (now - s_tick) * 0.001f;
    if (dt > 0.05f) dt = 0.05f;
    s_tick = now;

    switch (s_state) {
    case ARM_WAIT: {
        float q1, q2;
        if (!online()) break;
        /* 8010 上电位置检查: 离参考姿态太远说明圈数可能选错了 */
        if (fabsf(unitree_angle_deg(ARM_J1_ID)) > ARM_BOOT_TOL_DEG) { fault(ARM_FAULT_BOOT_POSE); break; }
        /* 2006 零点 = 上电位置, 读数应接近 0; 偏太多说明电调重启过 */
        if (fabsf(ext_meas_mm()) > ARM_EXT_BOOT_TOL_MM) { fault(ARM_FAULT_BOOT_POSE); break; }
        s_ecmd = s_etgt = 0.0f; s_ejog = 0;
        s_kin.l1 = ARM_L1_MIN_MM;
        arm_get_joint(&q1, &q2);
        if (!joint_ok(q1, q2)) { fault(ARM_FAULT_POSE_LIMIT); break; }
        /* 从当前位置开始, 目标 = 当前, 不会突跳 */
        arm_kin_fk(&s_kin, q1 * D2R, q2 * D2R, &s_cx, &s_cy);
        s_tx = s_cx; s_ty = s_cy;
        s_jog = 0;
        send_joint(q1, q2);
        s_pq1 = q1; s_pq2 = q2;
        s_offline_since = 0;
        s_state = ARM_READY;
        printf("[ARM] ready at x=%.1f y=%.1f (q1=%.1f q2=%.1f)\r\n", s_cx, s_cy, q1, q2);
        break;
    }
    case ARM_READY: {
        if (!online()) {
            if (s_offline_since == 0) s_offline_since = now ? now : 1;
            else if (now - s_offline_since > ARM_OFFLINE_MS) fault(ARM_FAULT_OFFLINE);
            break;
        }
        s_offline_since = 0;

        /* 伸缩: 指令按斜坡逼近目标; 末端点不动, 关节角跟着新 l1 重解。
         * 新长度下当前点够不着/超限位就停止伸缩 */
        {
            float spd = ARM_EXT_SPD_MM_S;
            if (s_ejog != 0.0f) {
                spd = fabsf(s_ejog);
                if (spd > ARM_EXT_SPD_MM_S) spd = ARM_EXT_SPD_MM_S;
                s_etgt = (s_ejog > 0.0f) ? ARM_EXT_MAX_MM : 0.0f;   /* 点动 = 朝端点走, 松手停 */
            }
            float lim = spd * dt;
            float ne = s_ecmd + clampf(s_etgt - s_ecmd, -lim, lim);
            float tq1, tq2;
            if (ne != s_ecmd) {
                if (solve_l1(ARM_L1_MIN_MM + ne, s_cx, s_cy, &tq1, &tq2) == 0) {
                    s_ecmd = ne;
                    s_kin.l1 = ARM_L1_MIN_MM + ne;
                } else {
                    s_etgt = s_ecmd;
                }
            }
        }

        float q1, q2;
        if (s_jog) {
            /* 点动: 目标点往前推一步; 下一步够不着就不推 */
            float nx = s_cx + s_jvx * dt, ny = s_cy + s_jvy * dt;
            if (solve(nx, ny, &q1, &q2) == 0) { s_tx = nx; s_ty = ny; }
            else                              { s_tx = s_cx; s_ty = s_cy; }
        }
        /* 直线插补: 当前点以 ARM_LIN_SPD 向目标点走。步长按关节速度上限再缩:
         * 靠近伸直(奇异)时同样的末端位移要转很大角度, 不缩的话电机限速跟不上, 末端会落后于指令 */
        float base = (s_jog ? sqrtf(s_jvx * s_jvx + s_jvy * s_jvy) : ARM_LIN_SPD_MM_S);
        float step = base * dt;
        float nx = s_cx, ny = s_cy;
        int ok = 1;
        for (int it = 0; it < 4; it++) {
            float dx = s_tx - s_cx, dy = s_ty - s_cy;
            float d = sqrtf(dx * dx + dy * dy);
            /* 按比例走: 最后一段离目标太近(或步长被缩)时也不会一次跳满到目标 */
            float frac = (d > 1e-4f) ? step / d : 1.0f;
            if (frac > 1.0f) frac = 1.0f;
            nx = s_cx + dx * frac;
            ny = s_cy + dy * frac;

            if (solve(nx, ny, &q1, &q2)) { ok = 0; break; }   /* 够不着/超限位 */

            /* 这一步需要的关节速度 / 上限 (q 是度, 限速是 rad/s, 要换成度/秒) */
            float lim_deg = dt * ARM_JOINT_MAX_SPD * R2D;
            float r1 = fabsf(q1 - s_pq1) / lim_deg;
            float r2 = fabsf(q2 - s_pq2) / lim_deg;
            float r = (r1 > r2) ? r1 : r2;
#ifdef ARM_DEBUG
            {
                static int dbg_n;
                if (dbg_n++ < 60)
                    printf("[DBG] it=%d d=%.2f step=%.3f frac=%.3f q1=%.3f q2=%.3f pq1=%.3f pq2=%.3f r=%.3f\r\n",
                           it, d, step, frac, q1, q2, s_pq1, s_pq2, r);
            }
#endif
            /* 容差 1.001: 缩小步长后 r 是渐近趋近 1 的, 严格 <=1 永远判不过 */
            if (r <= 1.001f) break;
            step /= r;   /* 超了就缩步长重算 */
        }

        if (ok) {
            s_cx = nx; s_cy = ny;
            s_pq1 = q1; s_pq2 = q2;
        } else {
            /* 路径中间穿过了不可达/超限区域: 停在原地 */
            s_tx = s_cx; s_ty = s_cy;
            solve(s_cx, s_cy, &q1, &q2);
        }
        send_joint(q1, q2);
        break;
    }
    default:
        break;
    }
}

arm_state_t arm_state(void) { return s_state; }
arm_fault_t arm_fault(void) { return s_fault; }

const char *arm_state_name(void)
{
    static const char *const k[] = { "UNCAL", "WAIT", "READY", "FAULT" };
    return s_state <= ARM_FAULT ? k[s_state] : "?";
}

uint8_t arm_is_done(void)
{
    if (s_state != ARM_READY || s_jog || s_ejog != 0.0f) return 0;
    if (s_cx != s_tx || s_cy != s_ty || s_ecmd != s_etgt) return 0;
    return unitree_is_reached(ARM_J1_ID, ARM_REACH_TOL_DEG) && DM_Motor_IsReached(ARM_J2_ID) &&
           fabsf(ext_meas_mm() - s_ecmd) <= ARM_EXT_REACH_MM;
}

void arm_print(void)
{
    const unitree_motor_t *u = unitree_get(ARM_J1_ID);
    if (s_state == ARM_UNCAL) {
        printf("[ARM-CAL] 8010 %s rotor %+9.4f m1 %+8.2f | 4340 %s m2 %+8.2f | 4310 %s m %+8.2f | 2006 %s ext %+7.1fmm\r\n",
               unitree_is_online(ARM_J1_ID) ? "ON" : "--", u ? u->rotor_pos : 0.0f,
               unitree_angle_deg(ARM_J1_ID),
               DM_Motor_IsOnline(ARM_J2_ID) ? "ON" : "--", DM_Motor_GetAngle(ARM_J2_ID),
               DM_Motor_IsOnline(ARM_TOOL_ID) ? "ON" : "--", DM_Motor_GetAngle(ARM_TOOL_ID),
               dji_motor_is_online(ARM_EXT_MOTOR) ? "ON" : "--", ext_meas_mm());
        return;
    }
    float q1 = 0, q2 = 0, x = 0, y = 0;
    arm_get_joint(&q1, &q2);
    arm_get_pos(&x, &y);
    printf("[ARM] %-5s f%d | q1 %+7.2f q2 %+7.2f e %6.1f | x %+7.1f y %+7.1f | cmd %+7.1f %+7.1f e %6.1f | tgt %+7.1f %+7.1f e %6.1f%s\r\n",
           arm_state_name(), (int)s_fault, q1, q2, ext_meas_mm(), x, y, s_cx, s_cy, s_ecmd, s_tx, s_ty, s_etgt,
           arm_is_done() ? " DONE" : "");
}

void arm_teach(void)
{
    float q1, q2, x, y;
    if (arm_get_joint(&q1, &q2) || arm_get_pos(&x, &y)) { printf("[TEACH] motors offline\r\n"); return; }
    printf("[TEACH] { %.2ff, %.2ff, %.1ff },   /* arm_move_pose(q1,q2,ext); x %.1f y %.1f, tool %.2f */\r\n",
           q1, q2, ext_meas_mm(), x, y, DM_Motor_GetAngle(ARM_TOOL_ID));
}
