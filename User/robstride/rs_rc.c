/**
 * @file  rs_rc.c
 * @brief 灵足遥控手动正反转（见 rs_rc.h）。只在主循环里跑，rs_rx_cb 在 FDCAN 中断里。
 *        收发和初始化帧序列沿用 rs_test.c，改成速度模式 + 按键点动。
 */
#include "rs_rc.h"
#include "bsp_fdcan.h"
#include "bsp_crsf.h"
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
#define IDX_LIMIT_CUR   0x7018U
#define IDX_MECH_POS    0x7019U
#define IDX_MECH_VEL    0x701BU
#define IDX_ACC_RAD     0x7022U
#define MODE_SPEED      2U

#define READ_PERIOD_MS  10U    /* 每台每 10ms 读一个参数，位置/速度轮流 → 各 20ms 一次 */
#define READ_TIMEOUT_MS 50U
#define OFFLINE_MS      300U
#define INIT_STEP_MS    2U     /* 初始化每帧间隔 */
#define TX_WAIT_MS      2U     /* 发送 FIFO 满时最多等多久 */
#define REF_REFRESH_MS  100U   /* 速度目标没变也每 100ms 重发一次，防止丢帧后电机保持旧目标 */
#define PRINT_PERIOD_MS 500U

#define RAD2DEG         57.2957795130823208768f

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
    uint8_t  init_step;
    uint32_t init_tick;
    uint8_t  init_done;
    uint8_t  sent_valid;
    float    sent;              /* 最近一次成功写下去的速度目标 */
    uint32_t sent_tick;
} st_t;

static const uint8_t k_ids[RS_RC_NUM] = RS_RC_IDS;
static rx_t            s_rx[RS_RC_NUM];
static st_t            s_st[RS_RC_NUM];
static rs_rc_motor_t   s_m[RS_RC_NUM];

static uint8_t  s_active;
static int      s_dir;          /* +1 正转，-1 反转，0 停 */
static uint8_t  s_enabled;
static float    s_cmd;
static char     s_phase[20];

/* ================================================================ 收发 */

static int find(uint8_t id)
{
    for (int i = 0; i < RS_RC_NUM; i++) if (k_ids[i] == id) return i;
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

static int send(int i, uint8_t type, const uint8_t d[8])
{
    uint32_t id = ((uint32_t)type << 24) | ((uint32_t)HOST_ID << 8) | k_ids[i];
    uint32_t t0 = HAL_GetTick();
    while (HAL_FDCAN_GetTxFifoFreeLevel(FDCAN) == 0U && (HAL_GetTick() - t0) < TX_WAIT_MS) {
    }
    return bsp_fdcan_send_ext(FDCAN, id, d, 8U) == 0 ? 0 : -1;
}

static int cmd(int i, uint8_t type)
{
    uint8_t d[8] = {0};
    return send(i, type, d);
}

static int write_f(int i, uint16_t idx, float v)
{
    uint8_t d[8] = {0};
    d[0] = (uint8_t)idx;
    d[1] = (uint8_t)(idx >> 8);
    memcpy(&d[4], &v, 4);
    return send(i, T_WRITE, d);
}

static int write_u8(int i, uint16_t idx, uint8_t v)
{
    uint8_t d[8] = {0};
    d[0] = (uint8_t)idx;
    d[1] = (uint8_t)(idx >> 8);
    d[4] = v;
    return send(i, T_WRITE, d);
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
        (void)send(i, T_READ, d);
        s->next_idx = s->next_idx == IDX_MECH_POS ? IDX_MECH_VEL : IDX_MECH_POS;
    }
    s_m[i].online  = s->last_reply != 0U && (now - s->last_reply) < OFFLINE_MS;
    s_m[i].fb_err  = r->fb_err;
    s_m[i].fb_mode = r->fb_mode;
    s_m[i].temp_c  = r->temp;
    s_m[i].rx_cnt  = r->rx_cnt;
}

/* ================================================================ 状态机 */

static void enter_wait(int i)
{
    st_t *s = &s_st[i];
    s->init_step = 0U;
    s->init_done = 0U;
    s->sent_valid = 0U;
    s_m[i].state = RS_RC_WAIT;
    s_m[i].cmd_rad_s = 0.0f;
}

/* 待机 / 掉线 / 复位时都发"目标 0 + 失能"，速度保持在当前值不掉力 */
static void stop_motor(int i)
{
    (void)write_f(i, IDX_SPD_REF, 0.0f);
    (void)cmd(i, T_STOP);
}

static void init_step_fn(int i, uint32_t now)
{
    st_t *s = &s_st[i];
    if (now - s->init_tick < INIT_STEP_MS) return;

    int r = 0;
    switch (s->init_step) {
    case 0: r = cmd(i, T_STOP); break;                              /* 先失能才能切模式 / 清旧目标 */
    case 1: r = write_u8(i, IDX_RUN_MODE, MODE_SPEED); break;
    case 2: r = write_f(i, IDX_LIMIT_CUR, RS_RC_CUR_LIMIT); break;
    case 3: r = write_f(i, IDX_ACC_RAD, RS_RC_ACC); break;
    case 4: r = write_f(i, IDX_SPD_REF, 0.0f); break;               /* 使能前目标归零，按键没按不会动 */
    case 5: r = cmd(i, T_ENABLE); break;
    default:
        s->init_done = 1U;
        s->sent = 0.0f;
        s->sent_valid = 1U;
        s->sent_tick = now;
        s_m[i].cmd_rad_s = 0.0f;
        s_m[i].state = RS_RC_RUN;
        printf("[RS-RC] id%u RUN (speed mode, %.1f rad/s, %+.1fA, acc %.0f)\r\n",
               k_ids[i], RS_RC_SPD, RS_RC_CUR_LIMIT, RS_RC_ACC);
        return;
    }
    if (r != 0) return;    /* 发送 FIFO 满：下一步重试这一帧 */
    s->init_tick = now;
    s->init_step++;
}

static void poll_motor(int i, uint32_t now)
{
    st_t *s = &s_st[i];
    rs_rc_motor_t *m = &s_m[i];

    switch (m->state) {
    case RS_RC_WAIT:
        if (!m->online) break;
        s->init_step = 0U;
        s->init_tick = now - INIT_STEP_MS;
        m->state = RS_RC_INIT;
        printf("[RS-RC] id%u found, init\r\n", k_ids[i]);
        break;

    case RS_RC_INIT:
        init_step_fn(i, now);
        break;

    case RS_RC_RUN:
        if (!m->online) {
            /* 电机掉线：尽量发一次目标 0 + 停止；回来后重新初始化 */
            printf("[RS-RC] id%u offline, restart\r\n", k_ids[i]);
            stop_motor(i);
            enter_wait(i);
            break;
        }
        if (m->fb_err != 0U) {
            m->state = RS_RC_FAULT;
            stop_motor(i);
            m->cmd_rad_s = 0.0f;
            printf("[RS-RC] id%u FAULT err 0x%02X, stopped\r\n", k_ids[i], m->fb_err);
            break;
        }
        if (!s->sent_valid || s->sent != s_cmd || now - s->sent_tick >= REF_REFRESH_MS) {
            if (write_f(i, IDX_SPD_REF, s_cmd) == 0) {
                s->sent = s_cmd;
                s->sent_valid = 1U;
                s->sent_tick = now;
                m->cmd_rad_s = s_cmd;
            }
        }
        break;

    case RS_RC_FAULT:
    default:
        break;
    }
}

void rs_rc_init(void)
{
    for (int i = 0; i < RS_RC_NUM; i++) {
        s_m[i].id = k_ids[i];
        enter_wait(i);
        s_st[i].next_idx = IDX_MECH_POS;
    }
    s_dir = 0;
    s_enabled = 0U;
    s_cmd = 0.0f;
    bsp_fdcan_register_rx(FDCAN, rs_rx_cb);
    s_active = 1U;
}

void rs_rc_reset(void)
{
    for (int i = 0; i < RS_RC_NUM; i++) {
        if (s_m[i].state == RS_RC_FAULT) enter_wait(i);
    }
}

const char *rs_rc_state_name(rs_rc_state_t s)
{
    switch (s) {
    case RS_RC_WAIT:  return "WAIT";
    case RS_RC_INIT:  return "INIT";
    case RS_RC_RUN:   return "RUN";
    case RS_RC_FAULT: return "FAULT";
    default:          return "?";
    }
}

/* 按键和拨杆每圈都读（主循环 4ms 级），不依赖 read_poll 的 20ms 节拍 */
static void rc_input_poll(void)
{
    int en = crsf_is_connected() &&
             crsf_get_sw1() == RS_RC_SW1_POS && crsf_get_sw2() == RS_RC_SW2_POS;
    int fwd = en && crsf_get_button(RS_RC_BTN_FWD);
    int rev = en && crsf_get_button(RS_RC_BTN_REV);
    int dir = (fwd && !rev) ? +1 : (rev && !fwd) ? -1 : 0;   /* 同时按 = 停 */

    if (en != s_enabled || dir != s_dir) {
        printf("[RS-RC] %s  btn%u=%d btn%u=%d  cmd %+.1f rad/s\r\n",
               en ? "EN " : "OFF", (unsigned)RS_RC_BTN_FWD, fwd,
               (unsigned)RS_RC_BTN_REV, rev, dir * RS_RC_SPD);
    }
    s_enabled = (uint8_t)en;
    s_dir = dir;
    s_cmd = (float)dir * RS_RC_SPD;
}

void rs_rc_poll(uint32_t now)
{
    static uint32_t last_print;
    if (!s_active) return;
    rc_input_poll();
    for (int i = 0; i < RS_RC_NUM; i++) read_poll(i, now);   /* 在线检测 + 位置/速度显示 */
    for (int i = 0; i < RS_RC_NUM; i++) poll_motor(i, now);
#if RS_RC_PRINT
    if (now - last_print >= PRINT_PERIOD_MS) {
        last_print = now;
        printf("[RS-RC] sw %d/%d cmd %+.1f", crsf_get_sw1(), crsf_get_sw2(), s_cmd);
        for (int i = 0; i < RS_RC_NUM; i++) {
            const rs_rc_motor_t *m = &s_m[i];
            printf(" | id%u %s %s e%02X spd %+5.2f tgt %+4.1f", m->id, m->online ? "ON" : "--",
                   rs_rc_state_name(m->state), m->fb_err, m->spd_rad_s, m->cmd_rad_s);
        }
        printf("\r\n");
    }
#endif
}

const char *rs_rc_phase(void)
{
    uint8_t run = 0U, fault = 0U;
    for (int i = 0; i < RS_RC_NUM; i++) {
        if (s_m[i].state == RS_RC_RUN) run++;
        if (s_m[i].state == RS_RC_FAULT) fault++;
    }
    if (fault && run == 0U) snprintf(s_phase, sizeof(s_phase), "FAULT");
    else if (run == 0U)     snprintf(s_phase, sizeof(s_phase), "WAIT");
    else if (!s_enabled)    snprintf(s_phase, sizeof(s_phase), "SW 2/2?");
    else                    snprintf(s_phase, sizeof(s_phase), "%s %+.1f", s_dir > 0 ? "FWD" : s_dir < 0 ? "REV" : "STOP", s_cmd);
    return s_phase;
}

uint8_t rs_rc_active(void) { return s_active; }
int     rs_rc_enabled(void) { return s_enabled; }
float   rs_rc_command(void) { return s_cmd; }

const rs_rc_motor_t *rs_rc_motor(int i)
{
    return (i >= 0 && i < RS_RC_NUM) ? &s_m[i] : NULL;
}
