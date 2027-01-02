#include "motor_ctrl.h"
#include "dji_motor.h"
#include "main.h"
#include <string.h>
#include <math.h>

/* ---------------- 默认参数（转子单位，来自 F4 Motor_PID_Init） ---------------- */

static const motor_pid_param_t k_default[DJI_TYPE_NUM] = {
    /* 3508：F4 里没有调过，原先借用 2006 参数；舵向力气调大：
     *   speed.kp 1000→1500（动态响应更硬）、ki 6→8、max_iout 2000→6000（静态保持力矩 ×3）；
     *   pos.kp 0.2→0.3（位置误差修正更快）。max_out 16384 已是协议满量程（±20A）。
     *   转向抖动/嗡嗡响就把 speed.kp、pos.kp 往回降 */
    [DJI_M3508] = {
        .speed = { .kp = 1500.0f, .ki = 8.0f, .kd = 0.0f, .max_out = 16384.0f, .max_iout = 6000.0f },
        .pos   = { .kp = 0.3f, .ki = 0.0f, .kd = 0.006f, .max_out = 400.0f, .max_dout = 100.0f },
    },
    /* 2006：F4 PID_2006 = {1000, 6, 0, 0.2, 0, 0.006}，max_out = {10000, 400}，max_I_D = {2000, 100} */
    [DJI_M2006] = {
        .speed = { .kp = 1000.0f, .ki = 6.0f, .kd = 0.0f, .max_out = 10000.0f, .max_iout = 2000.0f },
        .pos   = { .kp = 0.2f, .ki = 0.0f, .kd = 0.006f, .max_out = 400.0f, .max_dout = 100.0f },
    },
    /* 6020：F4 PID_6020 = {40, 3, 0, 0.2, 0, 0}，max_out = {3000, 180}，max_I_D = {1000, 100} */
    [DJI_GM6020] = {
        .speed = { .kp = 40.0f, .ki = 3.0f, .kd = 0.0f, .max_out = 3000.0f, .max_iout = 1000.0f },
        .pos   = { .kp = 0.2f, .ki = 0.0f, .kd = 0.0f, .max_out = 180.0f, .max_dout = 100.0f },
    },
};

/* 减速比统一由 dji_motor_gear() 给出（配置表可以按电机单独设置） */

#define MAX_MOTORS 24
#define CTRL_DT_S  0.001f   /* motor_ctrl_update 的调用周期 */

typedef struct {
    volatile motor_mode_t mode;
    volatile float  set_rotor_rps;  /* 速度模式目标 */
    volatile float  set_rotor_deg;  /* 位置模式目标 */
    volatile float  limit_rotor_rps;/* 位置模式限速 */
    volatile int16_t open_out;
    pid_t spd, pos;

    /* 轨迹规划（motor_ctrl_set_accel 打开，0 = 关闭，行为和原来一样）。
     * 速度模式：目标速度按加速度上限斜坡变化。
     * 位置模式：梯形速度曲线（限加速度 + 限速），参考点 ref_deg 平滑走向目标，
     *           位置环跟踪参考点，并把参考速度作为前馈加到速度环。 */
    volatile float accel_rps2;      /* 加速度上限，转子 rps/s */
    float   ref_deg;                /* 参考位置，转子 ° */
    float   ref_rps;                /* 参考速度，转子 rps */
    uint8_t ref_valid;              /* 0 = 下个周期从实际位置/速度重新初始化参考点 */
} ctrl_t;

static ctrl_t s_ctrl[MAX_MOTORS];

static int valid(int idx)
{
    return idx >= 0 && idx < dji_motor_count() && idx < MAX_MOTORS;
}

void motor_ctrl_init(void)
{
    memset(s_ctrl, 0, sizeof(s_ctrl));
    for (int i = 0; i < dji_motor_count() && i < MAX_MOTORS; i++) {
        const motor_pid_param_t *p = &k_default[dji_motor_cfg(i)->type];
        pid_init(&s_ctrl[i].spd, &p->speed);
        pid_init(&s_ctrl[i].pos, &p->pos);
    }
}

/* 切模式时清积分，防止切换瞬间冲一下（F4 没做） */
static void switch_mode(ctrl_t *c, motor_mode_t m)
{
    if (c->mode != m) {
        pid_reset(&c->spd);
        pid_reset(&c->pos);
        c->mode = m;
        c->ref_valid = 0;   /* 换模式后参考点从当前实际状态出发，不会跳 */
    }
}

void motor_ctrl_off(int idx)
{
    if (!valid(idx)) return;
    __disable_irq();
    switch_mode(&s_ctrl[idx], MOTOR_MODE_OFF);
    dji_motor_release(idx);
    __enable_irq();
}

void motor_ctrl_set_open(int idx, int16_t out)
{
    if (!valid(idx)) return;
    __disable_irq();
    s_ctrl[idx].open_out = out;
    switch_mode(&s_ctrl[idx], MOTOR_MODE_OPEN);
    __enable_irq();
}

void motor_ctrl_set_speed(int idx, float shaft_rpm)
{
    if (!valid(idx)) return;
    float g = dji_motor_gear(idx);
    __disable_irq();
    s_ctrl[idx].set_rotor_rps = shaft_rpm * g / 60.0f;  /* 输出轴 rpm -> 转子 rps */
    switch_mode(&s_ctrl[idx], MOTOR_MODE_SPEED);
    __enable_irq();
}

void motor_ctrl_set_pos(int idx, float shaft_deg, float max_shaft_rpm)
{
    if (!valid(idx)) return;
    float g = dji_motor_gear(idx);
    __disable_irq();
    s_ctrl[idx].set_rotor_deg   = shaft_deg * g;        /* 输出轴 ° -> 转子 ° */
    s_ctrl[idx].limit_rotor_rps = (max_shaft_rpm > 0.0f) ? max_shaft_rpm * g / 60.0f : 0.0f;
    switch_mode(&s_ctrl[idx], MOTOR_MODE_POS);
    __enable_irq();
}

void motor_ctrl_set_param(int idx, const motor_pid_param_t *param)
{
    if (!valid(idx) || param == NULL) return;
    __disable_irq();
    pid_init(&s_ctrl[idx].spd, &param->speed);
    pid_init(&s_ctrl[idx].pos, &param->pos);
    __enable_irq();
}

void motor_ctrl_set_gains(int idx, int pos_loop, float kp, float ki, float kd)
{
    if (!valid(idx)) return;
    pid_t *p = pos_loop ? &s_ctrl[idx].pos : &s_ctrl[idx].spd;
    __disable_irq();
    p->p.kp = kp;
    p->p.ki = ki;
    p->p.kd = kd;
    __enable_irq();
}

void motor_ctrl_set_accel(int idx, float shaft_rpm_per_s)
{
    if (!valid(idx)) return;
    float a = (shaft_rpm_per_s > 0.0f) ? shaft_rpm_per_s * dji_motor_gear(idx) / 60.0f : 0.0f;
    s_ctrl[idx].accel_rps2 = a;     /* 单个 float 写入是原子的，不用关中断 */
}

float motor_ctrl_gear(int idx)
{
    return valid(idx) ? dji_motor_gear(idx) : 1.0f;
}

motor_mode_t motor_ctrl_mode(int idx)
{
    return valid(idx) ? s_ctrl[idx].mode : MOTOR_MODE_OFF;
}

const pid_t *motor_ctrl_speed_pid(int idx) { return valid(idx) ? &s_ctrl[idx].spd : NULL; }
const pid_t *motor_ctrl_pos_pid(int idx)   { return valid(idx) ? &s_ctrl[idx].pos : NULL; }

static float clamp_sym(float x, float lim)
{
    if (x > lim)  return lim;
    if (x < -lim) return -lim;
    return x;
}

/* 梯形速度规划走一步（1ms）：参考点 ref_deg 以不超过 vmax、amax 的速度走向 target。
 * 每一步取「当前距离下还能刹得住的最大速度」sqrt(2·a·|e|) 和 vmax 中的较小值作为期望速度，
 * 实际速度再按加速度上限逼近它 → 起步匀加速、中段匀速、末段匀减速。
 * 单位：内部用转子 ° 和 °/s。 */
static void profile_step(ctrl_t *c, float target_deg, float vmax_rps)
{
    const float amax = c->accel_rps2 * 360.0f;    /* °/s² */
    const float vmax = vmax_rps * 360.0f;         /* °/s  */
    float v = c->ref_rps * 360.0f;
    float e = target_deg - c->ref_deg;

    float v_des = sqrtf(2.0f * amax * fabsf(e));
    if (v_des > vmax) v_des = vmax;
    if (e < 0.0f) v_des = -v_des;

    v += clamp_sym(v_des - v, amax * CTRL_DT_S);
    c->ref_deg += v * CTRL_DT_S;

    /* 越过目标、且速度已经很小（正常减速到终点就是这样）→ 直接落在目标上。
     * 速度还大（目标突然改到很近的地方）→ 不硬停，让它冲过去再按曲线平滑回来 */
    if ((target_deg - c->ref_deg) * e <= 0.0f && fabsf(v) <= 4.0f * amax * CTRL_DT_S) {
        c->ref_deg = target_deg;
        v = 0.0f;
    }
    c->ref_rps = v / 360.0f;
}

void motor_ctrl_update(void)
{
    for (int i = 0; i < dji_motor_count() && i < MAX_MOTORS; i++) {
        ctrl_t *c = &s_ctrl[i];
        if (c->mode == MOTOR_MODE_OFF) continue;

        /* 离线：输出 0 并清积分，重新上线时不会突然冲出去 */
        if (!dji_motor_is_online(i)) {
            pid_reset(&c->spd);
            pid_reset(&c->pos);
            c->ref_valid = 0;   /* 重新上线后从实际位置出发 */
            dji_motor_set_output(i, 0);
            continue;
        }

        const dji_motor_t *m = dji_motor_get(i);
        float rotor_rps = (float)m->speed_rpm / 60.0f;  /* F4: msg->speed / 60.0f */
        float out = 0.0f;

        switch (c->mode) {
        case MOTOR_MODE_OPEN:
            out = c->open_out;
            break;
        case MOTOR_MODE_SPEED: {
            float set = c->set_rotor_rps;
            if (c->accel_rps2 > 0.0f) {
                if (!c->ref_valid) { c->ref_rps = rotor_rps; c->ref_valid = 1; }
                c->ref_rps += clamp_sym(set - c->ref_rps, c->accel_rps2 * CTRL_DT_S);
                set = c->ref_rps;
            }
            out = pid_calc(&c->spd, set, rotor_rps);
            break;
        }
        case MOTOR_MODE_POS:
            if (c->accel_rps2 > 0.0f) {
                /* 规划模式：位置环跟踪平滑的参考点，参考速度做前馈 */
                float vmax = (c->limit_rotor_rps > 0.0f) ? c->limit_rotor_rps : c->pos.p.max_out;
                if (!c->ref_valid) {
                    /* 从实际位置和实际速度出发（不截到 vmax：比如从 20rpm 找零切到 10rpm 回位，
                     * 超出的部分由 profile_step 按加速度慢慢减下来，而不是一下截断） */
                    c->ref_deg = m->angle_deg;
                    c->ref_rps = rotor_rps;
                    c->ref_valid = 1;
                }
                profile_step(c, c->set_rotor_deg, vmax);
                float def = c->pos.p.max_out;
                c->pos.p.max_out = vmax;     /* 修正量也不超过限速 */
                float corr = pid_calc(&c->pos, c->ref_deg, m->angle_deg);
                c->pos.p.max_out = def;
                out = pid_calc(&c->spd, c->ref_rps + corr, rotor_rps);
            } else {
                /* 原 F4 行为：目标直接给位置环。限速 = 临时替换位置环输出上限（F4: pid->out_max_out = setspeed） */
                float def = c->pos.p.max_out;
                if (c->limit_rotor_rps > 0.0f) c->pos.p.max_out = c->limit_rotor_rps;
                float spd_set = pid_calc(&c->pos, c->set_rotor_deg, m->angle_deg);
                c->pos.p.max_out = def;
                out = pid_calc(&c->spd, spd_set, rotor_rps);
            }
            break;
        default:
            break;
        }
        dji_motor_set_output(i, (int16_t)out);
    }
    dji_motor_send_all();
}
