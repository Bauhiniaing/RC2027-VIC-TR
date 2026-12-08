#include "steer_home.h"
#include "main.h"
#include "motor_cfg.h"
#include "motor_ctrl.h"
#include "bsp_photo.h"

#define WAIT_ONLINE_MS  3000
#define RETURN_MS       3000
#define RETURN_RPM      STEER_RETURN_RPM

static steer_home_state_t s_state = HOME_IDLE;
static uint8_t  s_fail;
static uint32_t s_t0;
static float    s_start_deg;           /* 开始找零时的角度 */
static float    s_zero_deg;            /* 零点（电机自身坐标，输出轴 °） */
static volatile float   s_hit_deg;     /* 光电触发瞬间的角度 */
static volatile uint8_t s_hit;
static volatile uint8_t s_armed;

static steer_test_t s_test;
static float s_last_hit_deg;           /* 上一次光电触发的角度（电机坐标），测试用 */
static float s_test_from_deg;          /* 本次测试开始转的位置 */

/* 在中断里执行：只记下角度 */
static void on_photo(void)
{
    if (!s_armed) return;
    s_hit_deg = dji_motor_get(STEER_MOTOR)->out_angle_deg;
    s_hit = 1;
    s_armed = 0;
}

static uint8_t blocked(void)
{
#if STEER_HOME_USE_EXTI
    return photo_exti_raw();
#else
    return photo_poll()->state;
#endif
}

static void fail(uint8_t code)
{
    s_armed = 0;
    motor_ctrl_off(STEER_MOTOR);
    s_fail = code;
    s_state = HOME_FAIL;
}

static void start_seek(void)
{
    s_hit = 0;
    s_armed = 1;
    s_start_deg = dji_motor_get(STEER_MOTOR)->out_angle_deg;
    motor_ctrl_set_speed(STEER_MOTOR, STEER_HOME_DIR * STEER_HOME_RPM);
    s_state = HOME_SEEK;
}

void steer_home_start(void)
{
#if STEER_HOME_USE_EXTI
    photo_set_exti_cb(on_photo);
#else
    photo_set_poll_cb(on_photo);
#endif
    motor_ctrl_set_accel(STEER_MOTOR, STEER_HOME_ACCEL);   /* 启停走斜坡，不再一下打满电流 */
    s_fail = 0;
    s_t0 = HAL_GetTick();
    s_state = HOME_WAIT_ONLINE;
}

void steer_home_poll(void)
{
    uint32_t now = HAL_GetTick();
    float ang = dji_motor_get(STEER_MOTOR)->out_angle_deg;

    if (s_state > HOME_WAIT_ONLINE && s_state < HOME_DONE && !dji_motor_is_online(STEER_MOTOR)) {
        fail(1);
        return;
    }

    switch (s_state) {
    case HOME_WAIT_ONLINE:
        if (dji_motor_is_online(STEER_MOTOR)) {
            if (blocked()) {
                /* 开机就挡着：先往同方向转出去，再正常找边沿 */
                s_start_deg = ang;
                motor_ctrl_set_speed(STEER_MOTOR, STEER_HOME_DIR * STEER_HOME_RPM);
                s_state = HOME_LEAVE;
            } else {
                start_seek();
            }
        } else if (now - s_t0 > WAIT_ONLINE_MS) {
            fail(1);
        }
        break;

    case HOME_LEAVE:
        if (!blocked()) start_seek();
        else if (__builtin_fabsf(ang - s_start_deg) > STEER_HOME_MAX_DEG) fail(2);
        break;

    case HOME_SEEK:
        if (s_hit) {
            s_last_hit_deg = s_hit_deg;
            s_zero_deg = s_hit_deg + STEER_HOME_OFFSET;
            motor_ctrl_set_pos(STEER_MOTOR, s_zero_deg, RETURN_RPM);
            s_t0 = now;
            s_state = HOME_RETURN;
        } else if (__builtin_fabsf(ang - s_start_deg) > STEER_HOME_MAX_DEG) {
            fail(2);
        }
        break;

    case HOME_RETURN:
        if (__builtin_fabsf(ang - s_zero_deg) < STEER_HOME_TOL_DEG) {
            s_state = HOME_DONE;   /* 位置环继续保持在零点 */
        } else if (now - s_t0 > RETURN_MS) {
            fail(3);
        }
        break;

    case HOME_DONE:
        if (!s_test.busy) break;
        /* 离开起点 30° 之后才开始等光电，避开起点附近光电边缘的抖动 */
        if (!s_armed && !s_test.hit && !s_hit &&
            __builtin_fabsf(ang - s_test_from_deg) > 30.0f) {
            s_armed = 1;
        }
        if (s_hit) {
            s_hit = 0;
            s_test.hit = 1;
            s_test.err_photo = __builtin_fabsf(s_hit_deg - s_last_hit_deg) - 360.0f;
            s_last_hit_deg = s_hit_deg;
        }
        if (__builtin_fabsf(ang - (s_zero_deg + s_test.target)) < STEER_HOME_TOL_DEG) {
            if (now - s_t0 > 500) {          /* 到位后再等 0.5s 停稳 */
                s_armed = 0;
                s_test.err_stop = ang - (s_zero_deg + s_test.target);
                s_test.busy = 0;
                s_test.runs++;
            }
        } else {
            s_t0 = now;
        }
        break;

    default:
        break;
    }
}

steer_home_state_t steer_home_state(void) { return s_state; }
uint8_t steer_home_fail_code(void) { return s_fail; }

const char *steer_home_state_name(void)
{
    static const char *const k[] = { "IDLE", "WAIT", "LEAVE", "SEEK", "RET", "DONE", "FAIL" };
    return k[s_state];
}

void steer_set_angle(float deg, float max_rpm)
{
    if (s_state != HOME_DONE) return;
    motor_ctrl_set_pos(STEER_MOTOR, s_zero_deg + deg, max_rpm);
}

void steer_test_360(void)
{
    if (s_state != HOME_DONE || s_test.busy) return;
    s_hit = 0;
    s_armed = 0;
    s_test.hit = 0;
    s_test.busy = 1;
    s_test_from_deg = dji_motor_get(STEER_MOTOR)->out_angle_deg;
    s_test.target += STEER_HOME_DIR * 360.0f;
    s_t0 = HAL_GetTick();
    motor_ctrl_set_pos(STEER_MOTOR, s_zero_deg + s_test.target, STEER_HOME_RPM);
}

const steer_test_t *steer_test_get(void) { return &s_test; }

float steer_home_zero_deg(void) { return s_zero_deg; }

float steer_get_angle(void)
{
    if (s_state != HOME_DONE) return 0.0f;
    return dji_motor_get(STEER_MOTOR)->out_angle_deg - s_zero_deg;
}
