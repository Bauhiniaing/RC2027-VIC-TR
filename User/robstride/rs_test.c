/**
 * @file  rs_test.c
 * @brief 灵足速度环 / 角度环测试（见 rs_test.h）。只在主循环里跑，rs_rx_cb 在 FDCAN 中断里。
 */
#include "rs_test.h"
#include "bsp_fdcan.h"
#include "main.h"
#include <stdio.h>
#include <string.h>

#define FDCAN           (&hfdcan3)
#define HOST_ID         0xFDU

#define T_FEEDBACK      0x02U
#define T_ENABLE        0x03U
#define T_STOP          0x04U
#define T_READ          0x11U
#define T_WRITE         0x12U

#define IDX_RUN_MODE    0x7005U
#define IDX_SPD_REF     0x700AU
#define IDX_LOC_REF     0x7016U
#define IDX_LIMIT_SPD   0x7017U
#define IDX_LIMIT_CUR   0x7018U
#define IDX_MECH_POS    0x7019U
#define IDX_MECH_VEL    0x701BU
#define IDX_ACC_RAD     0x7022U
#define MODE_SPEED      2U
#define MODE_CSP        5U

#define READ_PERIOD_MS  10U    /* 每台每 10ms 读一个参数，位置/速度轮流 → 各 20ms 一次 */
#define READ_TIMEOUT_MS 50U
#define OFFLINE_MS      300U
#define WAIT_EXTRA_MS   3000U  /* 第一台在线后最多再等多久 */
#define REACH_SPD       0.2f

#define DEG2RAD         0.01745329251994329577f
#define RAD2DEG         57.2957795130823208768f

typedef enum { K_SPD, K_POS } kind_t;
typedef struct { kind_t kind; float val; uint32_t ms; } step_t;

static const step_t k_steps[] = {
    { K_SPD,  RS_TEST_SPD,     3000U },
    { K_SPD, -RS_TEST_SPD,     3000U },
    { K_SPD,  0.0f,            2000U },
    { K_POS,  RS_TEST_POS_DEG, 3000U },
    { K_POS,  0.0f,            3000U },
    { K_POS, -RS_TEST_POS_DEG, 3000U },
    { K_POS,  0.0f,            3000U },
};
#define STEP_NUM ((int)(sizeof(k_steps) / sizeof(k_steps[0])))

/* 中断写 */
typedef struct {
    volatile uint16_t req_idx;
    volatile uint8_t  ready;
    volatile float    val;
    volatile uint8_t  fb_err, fb_mode;
    volatile float    temp;
    volatile uint32_t rx_cnt;
} rx_t;

/* 主循环用 */
typedef struct {
    uint32_t req_tick, last_req, last_reply;
    uint16_t next_idx;
    float    zero;             /* 角度环 0 位置 rad */
    float    spd_sum;
    uint32_t spd_n;
    uint32_t reach_ms;         /* 0 = 还没到位 */
} st_t;

static const uint8_t k_ids[RS_TEST_NUM] = RS_TEST_IDS;
static rx_t            s_rx[RS_TEST_NUM];
static st_t            s_st[RS_TEST_NUM];
static rs_test_motor_t s_m[RS_TEST_NUM];

static uint8_t  s_active;
static int      s_step = -1;    /* -1 = 等电机在线；STEP_NUM = 完成 */
static uint32_t s_step_tick, s_first_online;
static char     s_phase[24];

/* ================================================================ 收发 */

static int find(uint8_t id)
{
    for (int i = 0; i < RS_TEST_NUM; i++) if (k_ids[i] == id) return i;
    return -1;
}

static uint8_t rs_rx_cb(FDCAN_HandleTypeDef *h, const can_frame_t *f)
{
    (void)h;
    if (!f->is_ext || f->len != 8U || (f->id & 0xFFU) != HOST_ID) return 0;
    int i = find((uint8_t)((f->id >> 8) & 0xFFU));
    if (i < 0) return 0;
    rx_t *r = &s_rx[i];
    uint8_t type = (uint8_t)((f->id >> 24) & 0x1FU);
    r->rx_cnt++;
    if (type == T_FEEDBACK) {
        r->fb_err  = (uint8_t)((f->id >> 16) & 0x3FU);
        r->fb_mode = (uint8_t)((f->id >> 22) & 0x03U);
        r->temp    = (float)(((uint16_t)f->data[6] << 8) | f->data[7]) * 0.1f;
    } else if (type == T_READ && ((f->id >> 16) & 0xFFU) == 0U) {
        uint16_t idx = (uint16_t)(f->data[0] | ((uint16_t)f->data[1] << 8));
        uint32_t raw;
        float v;
        memcpy(&raw, &f->data[4], 4);
        if (r->req_idx == 0U || idx != r->req_idx || (raw & 0x7F800000UL) == 0x7F800000UL) return 1;
        memcpy(&v, &f->data[4], 4);
        r->val = v;
        r->ready = 1U;
    }
    return 1;
}

static void send(int i, uint8_t type, const uint8_t d[8])
{
    uint32_t id = ((uint32_t)type << 24) | ((uint32_t)HOST_ID << 8) | k_ids[i];
    uint32_t t0 = HAL_GetTick();
    while (HAL_FDCAN_GetTxFifoFreeLevel(FDCAN) == 0U && (HAL_GetTick() - t0) < 2U) {
    }
    (void)bsp_fdcan_send_ext(FDCAN, id, d, 8U);
}

static void cmd(int i, uint8_t type)
{
    uint8_t d[8] = {0};
    send(i, type, d);
}

static void write_f(int i, uint16_t idx, float v)
{
    uint8_t d[8] = {0};
    d[0] = (uint8_t)idx;
    d[1] = (uint8_t)(idx >> 8);
    memcpy(&d[4], &v, 4);
    send(i, T_WRITE, d);
}

static void write_u8(int i, uint16_t idx, uint8_t v)
{
    uint8_t d[8] = {0};
    d[0] = (uint8_t)idx;
    d[1] = (uint8_t)(idx >> 8);
    d[4] = v;
    send(i, T_WRITE, d);
}

static void read_poll(int i, uint32_t now)
{
    rx_t *r = &s_rx[i];
    st_t *s = &s_st[i];
    if (r->req_idx != 0U) {
        if (r->ready) {
            if (r->req_idx == IDX_MECH_POS) s_m[i].pos_rad = r->val;
            else                            s_m[i].spd_rad_s = r->val;
            r->req_idx = 0U;
            s->last_reply = now;
        } else if (now - s->req_tick >= READ_TIMEOUT_MS) {
            r->req_idx = 0U;
        }
    }
    if (r->req_idx == 0U && now - s->last_req >= READ_PERIOD_MS) {
        uint8_t d[8] = {0};
        d[0] = (uint8_t)s->next_idx;
        d[1] = (uint8_t)(s->next_idx >> 8);
        r->ready = 0U;
        r->req_idx = s->next_idx;
        s->req_tick = s->last_req = now;
        send(i, T_READ, d);
        s->next_idx = s->next_idx == IDX_MECH_POS ? IDX_MECH_VEL : IDX_MECH_POS;
    }
    s_m[i].online  = s->last_reply != 0U && (now - s->last_reply) < OFFLINE_MS;
    s_m[i].fb_err  = r->fb_err;
    s_m[i].fb_mode = r->fb_mode;
    s_m[i].temp_c  = r->temp;
    s_m[i].rx_cnt  = r->rx_cnt;
}

/* ================================================================ 测试流程 */

static uint8_t usable(int i) { return s_m[i].online && !s_m[i].fault; }

/* 切模式：先停止（失能才能切），写参数，再使能。启动时 / 换段类型时调一次，会阻塞几 ms */
static void setup_mode(kind_t k)
{
    for (int i = 0; i < RS_TEST_NUM; i++) {
        if (!usable(i)) continue;
        cmd(i, T_STOP);
        if (k == K_SPD) {
            write_u8(i, IDX_RUN_MODE, MODE_SPEED);
            write_f(i, IDX_LIMIT_CUR, RS_TEST_CUR_LIMIT);
            write_f(i, IDX_ACC_RAD, RS_TEST_ACC);
            write_f(i, IDX_SPD_REF, 0.0f);
        } else {
            s_st[i].zero = s_m[i].pos_rad;
            write_u8(i, IDX_RUN_MODE, MODE_CSP);
            write_f(i, IDX_LIMIT_SPD, RS_TEST_POS_SPD);
            write_f(i, IDX_LOC_REF, s_st[i].zero);   /* 目标 = 当前，使能不跳 */
        }
        cmd(i, T_ENABLE);
    }
    printf("[RS-TEST] ---- %s loop ----\r\n", k == K_SPD ? "SPEED" : "ANGLE");
}

static void start_step(int n, uint32_t now)
{
    const step_t *st = &k_steps[n];
    if (n == 0 || k_steps[n - 1].kind != st->kind) setup_mode(st->kind);
    for (int i = 0; i < RS_TEST_NUM; i++) {
        s_st[i].spd_sum = 0.0f;
        s_st[i].spd_n = 0U;
        s_st[i].reach_ms = 0U;
        if (!usable(i)) continue;
        if (st->kind == K_SPD) write_f(i, IDX_SPD_REF, st->val);
        else                   write_f(i, IDX_LOC_REF, s_st[i].zero + st->val * DEG2RAD);
    }
    s_step = n;
    s_step_tick = now;
}

static void sample(uint32_t now)
{
    const step_t *st = &k_steps[s_step];
    uint32_t t = now - s_step_tick;
    for (int i = 0; i < RS_TEST_NUM; i++) {
        if (!usable(i)) continue;
        st_t *s = &s_st[i];
        if (st->kind == K_SPD) {
            if (t >= st->ms / 2U) { s->spd_sum += s_m[i].spd_rad_s; s->spd_n++; }   /* 后半段，跳过加速 */
        } else if (s->reach_ms == 0U) {
            float err = (s_m[i].pos_rad - s->zero) * RAD2DEG - st->val;
            if (err < 0.0f) err = -err;
            float v = s_m[i].spd_rad_s < 0.0f ? -s_m[i].spd_rad_s : s_m[i].spd_rad_s;
            if (err < RS_TEST_POS_TOL_DEG && v < REACH_SPD) s->reach_ms = t ? t : 1U;
        }
    }
}

static void report(void)
{
    const step_t *st = &k_steps[s_step];
    printf("[RS-TEST] %d/%d %s tgt %+8.2f", s_step + 1, STEP_NUM,
           st->kind == K_SPD ? "SPD rad/s" : "POS deg  ", st->val);
    for (int i = 0; i < RS_TEST_NUM; i++) {
        const st_t *s = &s_st[i];
        if (s_m[i].fault)        { printf(" | id%u FAULT e%02X", k_ids[i], s_m[i].fb_err); continue; }
        if (!s_m[i].online)      { printf(" | id%u offline", k_ids[i]); continue; }
        if (st->kind == K_SPD) {
            float avg = s->spd_n ? s->spd_sum / (float)s->spd_n : 0.0f;
            printf(" | id%u avg %+6.2f err %+5.2f", k_ids[i], avg, avg - st->val);
        } else {
            float err = (s_m[i].pos_rad - s->zero) * RAD2DEG - st->val;
            if (s->reach_ms) printf(" | id%u err %+6.2f reach %4lums", k_ids[i], err, (unsigned long)s->reach_ms);
            else             printf(" | id%u err %+6.2f NOT REACHED", k_ids[i], err);
        }
    }
    printf("\r\n");
}

void rs_test_init(void)
{
    for (int i = 0; i < RS_TEST_NUM; i++) {
        s_m[i].id = k_ids[i];
        s_st[i].next_idx = IDX_MECH_POS;
    }
    bsp_fdcan_register_rx(FDCAN, rs_rx_cb);
    s_active = 1U;
    s_step = -1;
}

void rs_test_poll(uint32_t now)
{
    if (!s_active) return;
    for (int i = 0; i < RS_TEST_NUM; i++) read_poll(i, now);

    /* 故障位：停掉那一台，其它继续 */
    for (int i = 0; i < RS_TEST_NUM; i++) {
        if (s_m[i].online && !s_m[i].fault && s_m[i].fb_err) {
            s_m[i].fault = 1U;
            cmd(i, T_STOP);
            printf("[RS-TEST] id%u FAULT err 0x%02X, stopped\r\n", k_ids[i], s_m[i].fb_err);
        }
    }

    if (s_step < 0) {
        int on = 0;
        for (int i = 0; i < RS_TEST_NUM; i++) on += s_m[i].online;
        if (on && s_first_online == 0U) s_first_online = now ? now : 1U;
        if (on == RS_TEST_NUM || (on && now - s_first_online >= WAIT_EXTRA_MS)) {
            printf("[RS-TEST] start, %d/%d online\r\n", on, RS_TEST_NUM);
            start_step(0, now);
        }
        return;
    }
    if (s_step >= STEP_NUM) return;

    sample(now);
    if (now - s_step_tick >= k_steps[s_step].ms) {
        report();
        if (s_step + 1 < STEP_NUM) {
            start_step(s_step + 1, now);
        } else if (RS_TEST_REPEAT) {
            start_step(0, now);
        } else {
            s_step = STEP_NUM;
            printf("[RS-TEST] done, holding at 0\r\n");
        }
    }
}

uint8_t rs_test_active(void) { return s_active; }

const rs_test_motor_t *rs_test_motor(int i)
{
    return (i >= 0 && i < RS_TEST_NUM) ? &s_m[i] : NULL;
}

float rs_test_target(void)
{
    return (s_step >= 0 && s_step < STEP_NUM) ? k_steps[s_step].val : 0.0f;
}

const char *rs_test_phase(void)
{
    if (s_step < 0)              snprintf(s_phase, sizeof(s_phase), "WAIT ONLINE");
    else if (s_step >= STEP_NUM) snprintf(s_phase, sizeof(s_phase), "DONE");
    else snprintf(s_phase, sizeof(s_phase), "%d/%d %s %+.1f", s_step + 1, STEP_NUM,
                  k_steps[s_step].kind == K_SPD ? "SPD" : "POS", k_steps[s_step].val);
    return s_phase;
}
