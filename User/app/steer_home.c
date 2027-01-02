#include "steer_home.h"
#include "main.h"
#include "motor_cfg.h"
#include "motor_ctrl.h"
#include "bsp_photo.h"
#include "bsp_crsf.h"

#define TRIGGER_BTN  1   /* 触发回正的遥控器按键号（只在等按键阶段占用） */

#define WAIT_ONLINE_MS  3000
#define RETURN_MS       3000
#define RETURN_RPM      STEER_RETURN_RPM

/* ---- 轮位 -> 舵向 3508 / 光电（一一对应：ID1..4 ↔ PE13/PE9/PA0/PA2） ----
 * 改顺序时这里和 swerve_hw_adapter.c 的 k_drive_vesc 要保持同一套轮位顺序 */
static const int        k_motor[STEER_WHEEL_NUM] = {
    MOTOR_M3508_1, MOTOR_M3508_2, MOTOR_M3508_3, MOTOR_M3508_4,
};
static const photo_ch_t k_photo[STEER_WHEEL_NUM] = {
    PHOTO_CH_STEER, PHOTO_CH_2, PHOTO_CH_3, PHOTO_CH_4,   /* PE13, PE9, PA0, PA2 */
};
/* 每路找零方向：某一路反了把对应元素改 -1 */
static const float k_dir[STEER_WHEEL_NUM] = { +1.0f, +1.0f, +1.0f, +1.0f };
/* 每路光电触发点到"轮子朝前"的偏置，输出轴 ° */
static const float k_offset_deg[STEER_WHEEL_NUM] = {
    STEER_HOME_OFFSET_1, STEER_HOME_OFFSET_2, STEER_HOME_OFFSET_3, STEER_HOME_OFFSET_4,
};

typedef struct {
    steer_home_state_t state;
    uint8_t  fail;
    uint32_t t0;
    float    start_deg;              /* 开始找零时的角度 */
    float    zero_deg;               /* 零点（电机自身坐标，输出轴 °） */
    volatile float   hit_deg;        /* 光电触发瞬间的角度（EXTI 中断写） */
    volatile uint8_t hit;
    volatile uint8_t armed;
} steer_wheel_t;

static steer_wheel_t s_w[STEER_WHEEL_NUM];

/* 在中断里执行：只记下角度。光电通道和轮位一一对应（按表查，改表也不会错） */
static void on_photo(photo_ch_t ch)
{
    for (uint8_t w = 0; w < STEER_WHEEL_NUM; w++) {
        if (k_photo[w] != ch) continue;
        steer_wheel_t *x = &s_w[w];
        if (!x->armed) return;
        x->hit_deg = dji_motor_get(k_motor[w])->out_angle_deg;
        x->hit = 1;
        x->armed = 0;
        return;
    }
}

static uint8_t blocked(uint8_t w)
{
    return photo_raw(k_photo[w]);
}

static void fail(uint8_t w, uint8_t code)
{
    steer_wheel_t *x = &s_w[w];
    x->armed = 0;
    motor_ctrl_off(k_motor[w]);     /* 只关这一路，其他轮子不受影响 */
    x->fail = code;
    x->state = HOME_FAIL;
}

static void start_seek(uint8_t w)
{
    steer_wheel_t *x = &s_w[w];
    x->hit = 0;
    x->armed = 1;
    x->start_deg = dji_motor_get(k_motor[w])->out_angle_deg;
    motor_ctrl_set_speed(k_motor[w], k_dir[w] * STEER_HOME_RPM);
    x->state = HOME_SEEK;
}

void steer_home_start(void)
{
    uint32_t now = HAL_GetTick();
    for (uint8_t w = 0; w < STEER_WHEEL_NUM; w++) {
        steer_wheel_t *x = &s_w[w];
        x->state = HOME_IDLE;
        x->fail = 0;
        x->hit = 0;
        x->armed = 0;
        x->start_deg = 0.0f;
        x->zero_deg = 0.0f;
        x->hit_deg = 0.0f;
        photo_set_cb(k_photo[w], on_photo);
        motor_ctrl_set_accel(k_motor[w], STEER_HOME_ACCEL);   /* 启停走斜坡，不再一下打满电流 */
        x->t0 = now;
        x->state = HOME_WAIT_ONLINE;
    }
}

static void poll_wheel(uint8_t w, uint32_t now)
{
    steer_wheel_t *x = &s_w[w];
    int motor = k_motor[w];
    float ang = dji_motor_get(motor)->out_angle_deg;

    switch (x->state) {
    case HOME_WAIT_ONLINE:
        if (dji_motor_is_online(motor)) {
            if (blocked(w)) {
                /* 开机就挡着：先往同方向转出去，再正常找边沿 */
                x->start_deg = ang;
                motor_ctrl_set_speed(motor, k_dir[w] * STEER_HOME_RPM);
                x->state = HOME_LEAVE;
            } else {
                start_seek(w);
            }
        } else if (now - x->t0 > WAIT_ONLINE_MS) {
            fail(w, 1);     /* 这一路电机不在线：只放弃这一路 */
        }
        break;

    case HOME_LEAVE:
        if (!dji_motor_is_online(motor)) {
            fail(w, 1);
        } else if (!blocked(w)) {
            start_seek(w);
        } else if (__builtin_fabsf(ang - x->start_deg) > STEER_HOME_MAX_DEG) {
            fail(w, 2);
        }
        break;

    case HOME_SEEK:
        if (!dji_motor_is_online(motor)) {
            fail(w, 1);
        } else if (x->hit) {
            /* 命中光电：记下零点，但先停在触发点，等按键 1 再回正 */
            x->zero_deg = x->hit_deg + k_offset_deg[w];
            motor_ctrl_set_pos(motor, x->hit_deg, RETURN_RPM);
            x->state = HOME_FOUND;
        } else if (__builtin_fabsf(ang - x->start_deg) > STEER_HOME_MAX_DEG) {
            fail(w, 2);
        }
        break;

    case HOME_FOUND:
        /* 停在触发点保持，等按键 1（由 poll_trigger_button 统一切到 RETURN） */
        if (!dji_motor_is_online(motor)) {
            fail(w, 1);
        }
        break;

    case HOME_RETURN:
        if (!dji_motor_is_online(motor)) {
            fail(w, 1);
        } else if (__builtin_fabsf(ang - x->zero_deg) < STEER_HOME_TOL_DEG) {
            x->state = HOME_DONE;   /* 位置环继续保持在零点 */
        } else if (now - x->t0 > RETURN_MS) {
            fail(w, 3);
        }
        break;

    case HOME_IDLE:
    case HOME_DONE:
    case HOME_FAIL:
    default:
        break;
    }
}

/* 遥控器按键 1：只在“四路都已找到或失败、还有轮子在等”的时候占用，按下的上升沿触发所有
 * HOME_FOUND 的轮子一起转回零点。其他时候按键 1 不响应（留给别的功能） */
static void poll_trigger_button(uint32_t now)
{
    static uint8_t prev;
    uint8_t btn = (uint8_t)(crsf_get_button(TRIGGER_BTN) != 0);
    uint8_t edge = (uint8_t)(btn && !prev);
    prev = btn;
    if (!edge || !steer_home_waiting_trigger()) return;

    for (uint8_t w = 0; w < STEER_WHEEL_NUM; w++) {
        steer_wheel_t *x = &s_w[w];
        if (x->state != HOME_FOUND) continue;
        motor_ctrl_set_pos(k_motor[w], x->zero_deg, RETURN_RPM);
        x->t0 = now;
        x->state = HOME_RETURN;
    }
}

void steer_home_poll(void)
{
    uint32_t now = HAL_GetTick();
    for (uint8_t w = 0; w < STEER_WHEEL_NUM; w++) {
        poll_wheel(w, now);
    }
    poll_trigger_button(now);
}

steer_home_state_t steer_home_state(uint8_t w) { return (w < STEER_WHEEL_NUM) ? s_w[w].state : HOME_IDLE; }
uint8_t steer_home_fail_code(uint8_t w) { return (w < STEER_WHEEL_NUM) ? s_w[w].fail : 0; }
uint8_t steer_home_ok(uint8_t w) { return (w < STEER_WHEEL_NUM) && s_w[w].state == HOME_DONE ? 1u : 0u; }
float steer_home_zero_deg(uint8_t w) { return (w < STEER_WHEEL_NUM) ? s_w[w].zero_deg : 0.0f; }
int steer_home_motor(uint8_t w) { return (w < STEER_WHEEL_NUM) ? k_motor[w] : -1; }
photo_ch_t steer_home_photo(uint8_t w) { return (w < STEER_WHEEL_NUM) ? k_photo[w] : PHOTO_CH_NUM; }

const char *steer_home_state_name(uint8_t w)
{
    static const char *const k[] = { "IDLE", "WAIT", "LEAVE", "SEEK", "FOUND", "RET", "DONE", "FAIL" };
    if (w >= STEER_WHEEL_NUM) return "?";
    unsigned s = (unsigned)s_w[w].state;
    return s < sizeof(k) / sizeof(k[0]) ? k[s] : "?";
}

uint8_t steer_home_ok_count(void)
{
    uint8_t n = 0;
    for (uint8_t w = 0; w < STEER_WHEEL_NUM; w++) {
        if (s_w[w].state == HOME_DONE) n++;
    }
    return n;
}

uint8_t steer_home_all_done(void)
{
    return steer_home_ok_count() == STEER_WHEEL_NUM ? 1u : 0u;
}

uint8_t steer_home_all_finished(void)
{
    for (uint8_t w = 0; w < STEER_WHEEL_NUM; w++) {
        steer_home_state_t s = s_w[w].state;
        if (s != HOME_DONE && s != HOME_FAIL) return 0u;
    }
    return 1u;
}

uint8_t steer_home_found_count(void)
{
    uint8_t n = 0;
    for (uint8_t w = 0; w < STEER_WHEEL_NUM; w++) {
        if (s_w[w].state == HOME_FOUND) n++;
    }
    return n;
}

/* 四路都已找到（FOUND/DONE）或失败，且至少一路还在 FOUND 等按键 */
uint8_t steer_home_waiting_trigger(void)
{
    uint8_t found = 0;
    for (uint8_t w = 0; w < STEER_WHEEL_NUM; w++) {
        steer_home_state_t s = s_w[w].state;
        if (s == HOME_FOUND) found = 1;
        else if (s != HOME_DONE && s != HOME_FAIL) return 0u;
    }
    return found;
}

void steer_set_angle(uint8_t w, float deg, float max_rpm)
{
    if (w >= STEER_WHEEL_NUM || s_w[w].state != HOME_DONE) return;
    motor_ctrl_set_pos(k_motor[w], s_w[w].zero_deg + deg, max_rpm);
}

float steer_get_angle(uint8_t w)
{
    if (w >= STEER_WHEEL_NUM || s_w[w].state != HOME_DONE) return 0.0f;
    return dji_motor_get(k_motor[w])->out_angle_deg - s_w[w].zero_deg;
}
