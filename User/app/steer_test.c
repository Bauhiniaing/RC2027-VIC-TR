/**
 * @file  steer_test.c
 * @brief 舵向角度测试模式实现（见 steer_test.h）。STEER_TEST_ENABLE = 0 时不编译。
 */
#include "steer_test.h"

#if STEER_TEST_ENABLE

#include "steer_home.h"
#include "dji_motor.h"
#include <stdio.h>

#define TGT_LIMIT_DEG  180.0f   /* 目标角限幅 ±180°（相对零点） */

static const float k_step[] = { 1.0f, 5.0f, 10.0f };
#define STEP_NUM ((uint8_t)(sizeof(k_step) / sizeof(k_step[0])))

static uint8_t s_step_idx;
static uint8_t s_sel = 0xFF;
static float   s_tgt[STEER_WHEEL_NUM];
static char    s_msg[24] = "wait home..";

/* 从 from 开始按 dir 方向找下一个回零成功的轮子；from = 0xFF 表示从头找 */
static uint8_t next_done(uint8_t from, int dir)
{
    for (uint8_t i = 0; i < STEER_WHEEL_NUM; i++) {
        int w;
        if (from == 0xFF) w = (dir > 0) ? (int)i : (int)(STEER_WHEEL_NUM - 1 - i);
        else              w = (int)(from + (int8_t)dir * (int)(i + 1));
        w %= (int)STEER_WHEEL_NUM;
        if (w < 0) w += (int)STEER_WHEEL_NUM;
        if (steer_home_ok((uint8_t)w)) return (uint8_t)w;
    }
    return 0xFF;
}

static void apply(uint8_t w)
{
    if (w >= STEER_WHEEL_NUM || !steer_home_ok(w)) return;
    steer_set_angle(w, s_tgt[w], STEER_TEST_RPM);
    snprintf(s_msg, sizeof(s_msg), "W%u tgt %+.1f", (unsigned)(w + 1), s_tgt[w]);
}

void steer_test_init(void)
{
    s_step_idx = 0;
    s_sel = 0xFF;
    for (uint8_t w = 0; w < STEER_WHEEL_NUM; w++) s_tgt[w] = 0.0f;
    snprintf(s_msg, sizeof(s_msg), "wait home..");
}

void steer_test_poll(uint32_t now)
{
    (void)now;
    if (!steer_home_all_finished()) return;
    if (s_sel == 0xFF) {
        s_sel = next_done(0xFF, +1);
        if (s_sel == 0xFF) snprintf(s_msg, sizeof(s_msg), "no wheel DONE");
        else               snprintf(s_msg, sizeof(s_msg), "W%u tgt %+.1f", (unsigned)(s_sel + 1), s_tgt[s_sel]);
    }
}

void steer_test_on_key(lcd_key_evt_t e)
{
    if (!steer_home_all_finished()) { snprintf(s_msg, sizeof(s_msg), "wait home.."); return; }
    if (s_sel == 0xFF) s_sel = next_done(0xFF, +1);
    if (s_sel == 0xFF) { snprintf(s_msg, sizeof(s_msg), "no wheel DONE"); return; }

    const float step = k_step[s_step_idx];
    switch (e.key) {
    case LCD_KEY_MID:
        if (e.type == LCD_KEY_CLICK) {
            s_step_idx = (uint8_t)((s_step_idx + 1U) % STEP_NUM);
            snprintf(s_msg, sizeof(s_msg), "step %u deg", (unsigned)(int)k_step[s_step_idx]);
        } else if (e.type == LCD_KEY_LONG) {
            s_tgt[s_sel] = 0.0f;
            apply(s_sel);
        }
        break;
    case LCD_KEY_LEFT:
        if (e.type == LCD_KEY_CLICK || e.type == LCD_KEY_REPEAT) {
            s_tgt[s_sel] -= step;
            if (s_tgt[s_sel] < -TGT_LIMIT_DEG) s_tgt[s_sel] = -TGT_LIMIT_DEG;
            apply(s_sel);
        }
        break;
    case LCD_KEY_RIGHT:
        if (e.type == LCD_KEY_CLICK || e.type == LCD_KEY_REPEAT) {
            s_tgt[s_sel] += step;
            if (s_tgt[s_sel] > TGT_LIMIT_DEG) s_tgt[s_sel] = TGT_LIMIT_DEG;
            apply(s_sel);
        }
        break;
    case LCD_KEY_UP:
        if (e.type == LCD_KEY_CLICK) {
            uint8_t w = next_done(s_sel, -1);
            if (w != 0xFF) s_sel = w;
            snprintf(s_msg, sizeof(s_msg), "W%u tgt %+.1f", (unsigned)(s_sel + 1), s_tgt[s_sel]);
        }
        break;
    case LCD_KEY_DOWN:
        if (e.type == LCD_KEY_CLICK) {
            uint8_t w = next_done(s_sel, +1);
            if (w != 0xFF) s_sel = w;
            snprintf(s_msg, sizeof(s_msg), "W%u tgt %+.1f", (unsigned)(s_sel + 1), s_tgt[s_sel]);
        }
        break;
    default:
        break;
    }
}

uint8_t steer_test_sel(void) { return s_sel; }
float steer_test_target(uint8_t w) { return (w < STEER_WHEEL_NUM) ? s_tgt[w] : 0.0f; }
uint8_t steer_test_step(void) { return (uint8_t)(int)k_step[s_step_idx]; }
const char *steer_test_msg(void) { return s_msg; }

#endif /* STEER_TEST_ENABLE */
