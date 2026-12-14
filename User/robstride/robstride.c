/**
 * @file  robstride.c
 * @brief 灵足 RobStride Z 轴（见 robstride.h）。
 *
 * 和 Oct_race（F4）版的区别：
 *  - HAL_CAN_AddTxMessage(&hcan2) → bsp_fdcan_send_ext(&hfdcan3)，接收用 bsp_fdcan_register_rx 挂回调
 *  - 阻塞的 RobStride_Z_MoveTo() 拆成 rs_z_move() + rs_poll() 状态机，主循环不再卡住
 *  - 初始化先发停止帧再切模式（单片机复位、电机没断电时电机还在使能状态，直接切模式会被拒）
 *  - 先写目标位置 = 当前位置，再使能（避免使能瞬间追旧目标）
 *  - 多解析了类型 2 反馈帧：温度、故障位、模式
 *
 * 线程模型：rs_rx_cb 在 FDCAN 接收中断里，只写 volatile 变量；其余全部在主循环。
 * FDCAN3 上的达妙也只在主循环发送，所以这里发送不用关中断。
 */
#include "robstride.h"
#include "bsp_fdcan.h"
#include "main.h"
#include <stdio.h>
#include <string.h>

/* ---------------- 协议 ---------------- */
#define RS_TYPE_FEEDBACK    0x02U
#define RS_TYPE_ENABLE      0x03U
#define RS_TYPE_STOP        0x04U
#define RS_TYPE_READ        0x11U
#define RS_TYPE_WRITE       0x12U

#define RS_IDX_RUN_MODE     0x7005U
#define RS_IDX_LOC_REF      0x7016U   /* 目标位置 rad */
#define RS_IDX_LIMIT_SPD    0x7017U   /* CSP 限速 rad/s */
#define RS_IDX_MECH_POS     0x7019U   /* 多圈机械角 rad */
#define RS_IDX_MECH_VEL     0x701BU   /* 转速 rad/s */
#define RS_MODE_CSP         5U

/* ---------------- 机构 ---------------- */
#define RS_Z_SPEED          50.0f     /* CSP 限速 rad/s（0~50，取上限，约 32 mm/s） */
#define RS_Z_LEAD_MM        4.0f      /* 导程，输出轴:丝杠 = 1:1 */
#define RS_Z_STROKE_MM      60.0f     /* 高位 → 低位 */
#define RS_Z_LOW_TO_MID_MM  35.0f     /* 低位 → 中位 */
#define RS_Z_DIR            1.0f      /* 往下 = mechPos 变大；实测反了改成 -1 */

#define RS_2PI              6.28318530717958647692f
#define RS_DEG2RAD          0.01745329251994329577f
#define RS_POS_TOL          (5.0f * RS_DEG2RAD)   /* 到位误差 */
#define RS_SPD_TOL          0.1f                  /* 到位速度 rad/s */
#define RS_PROGRESS_RAD     (0.5f * RS_DEG2RAD)   /* 算"前进了"的最小量 */
#define RS_SETTLE_SAMPLES   3U

/* ---------------- 时间 ---------------- */
#define RS_PROBE_MS         200U   /* PROBE 时读位置的周期 */
#define RS_IDLE_POLL_MS     100U   /* READY 时读位置/速度（刷屏 + 掉线检测） */
#define RS_MOVE_POLL_MS     20U    /* MOVING 时读位置+速度 */
#define RS_REPLY_TIMEOUT_MS 100U   /* 单次读没应答就放弃，下次再读 */
#define RS_OFFLINE_MS       500U
#define RS_STALL_MS         7000U
#define RS_INIT_STEP_MS     2U     /* 初始化每帧间隔 */
#define RS_TX_WAIT_MS       2U     /* 发送 FIFO 满时最多等多久 */

/* ---------------- 接收（中断写，主循环读） ---------------- */
static volatile uint16_t s_req_idx;     /* 正在等哪个参数，0 = 没在等 */
static volatile uint8_t  s_reply_ready;
static volatile float    s_reply_val;
static volatile uint32_t s_rx_cnt;
static volatile uint8_t  s_fb_err, s_fb_mode;
static volatile float    s_fb_temp;

/* ---------------- 主循环状态 ---------------- */
static rs_z_state_t s_state;
static rs_fault_t   s_fault;
static rs_info_t    s_info;
static uint32_t s_req_tick, s_last_req, s_last_reply;
static uint16_t s_next_idx = RS_IDX_MECH_POS;
static uint8_t  s_new_pos, s_new_spd;

static uint8_t  s_high_valid;
static float    s_high;            /* 高位 mechPos */
static rs_z_pos_t s_at = RS_Z_NONE, s_target = RS_Z_NONE;
static float    s_target_rad, s_best_err;
static uint32_t s_move_tick, s_last_progress;
static uint8_t  s_settled, s_settling;
static uint8_t  s_init_step;
static uint32_t s_init_tick;

/* ================================================================ 收发 */

static uint8_t rs_rx_cb(FDCAN_HandleTypeDef *hfdcan, const can_frame_t *f)
{
    (void)hfdcan;
    if (!f->is_ext || f->len != 8U) return 0;
    if (((f->id >> 8) & 0xFFU) != RS_MOTOR_ID || (f->id & 0xFFU) != RS_HOST_ID) return 0;

    uint8_t type = (uint8_t)((f->id >> 24) & 0x1FU);
    s_rx_cnt++;

    if (type == RS_TYPE_FEEDBACK) {
        s_fb_err  = (uint8_t)((f->id >> 16) & 0x3FU);
        s_fb_mode = (uint8_t)((f->id >> 22) & 0x03U);
        s_fb_temp = (float)(((uint16_t)f->data[6] << 8) | f->data[7]) * 0.1f;
    } else if (type == RS_TYPE_READ) {
        uint16_t idx = (uint16_t)(f->data[0] | ((uint16_t)f->data[1] << 8));
        uint32_t raw;
        if (((f->id >> 16) & 0xFFU) != 0U) return 1;          /* bit23~16 非 0 = 读失败 */
        if (s_req_idx == 0U || idx != s_req_idx) return 1;
        memcpy(&raw, &f->data[4], 4);
        if ((raw & 0x7F800000UL) == 0x7F800000UL) return 1;   /* NaN / Inf */
        float v;
        memcpy(&v, &f->data[4], 4);
        s_reply_val = v;
        s_reply_ready = 1U;
    }
    return 1;
}

static int rs_send(uint8_t type, const uint8_t data[8])
{
    uint32_t id = ((uint32_t)type << 24) | ((uint32_t)RS_HOST_ID << 8) | RS_MOTOR_ID;
    uint32_t t0 = HAL_GetTick();
    while (HAL_FDCAN_GetTxFifoFreeLevel(RS_FDCAN) == 0U && (HAL_GetTick() - t0) < RS_TX_WAIT_MS) {
    }
    if (bsp_fdcan_send_ext(RS_FDCAN, id, data, 8U) != 0) {
        s_info.tx_fail++;
        return -1;
    }
    return 0;
}

static int rs_write_float(uint16_t idx, float v)
{
    uint8_t d[8] = {0};
    d[0] = (uint8_t)idx;
    d[1] = (uint8_t)(idx >> 8);
    memcpy(&d[4], &v, 4);
    return rs_send(RS_TYPE_WRITE, d);
}

static int rs_write_u8(uint16_t idx, uint8_t v)
{
    uint8_t d[8] = {0};
    d[0] = (uint8_t)idx;
    d[1] = (uint8_t)(idx >> 8);
    d[4] = v;
    return rs_send(RS_TYPE_WRITE, d);
}

static int rs_read_start(uint16_t idx, uint32_t now)
{
    uint8_t d[8] = {0};
    d[0] = (uint8_t)idx;
    d[1] = (uint8_t)(idx >> 8);
    s_reply_ready = 0U;
    s_req_idx = idx;
    s_req_tick = now;
    s_last_req = now;
    if (rs_send(RS_TYPE_READ, d) != 0) {
        s_req_idx = 0U;
        return -1;
    }
    return 0;
}

/* ================================================================ 状态机 */

static float rs_absf(float v) { return v < 0.0f ? -v : v; }

static float rs_offset_rad(rs_z_pos_t p)
{
    float mm;
    switch (p) {
    case RS_Z_LOW:  mm = RS_Z_STROKE_MM; break;
    case RS_Z_MID:  mm = RS_Z_STROKE_MM - RS_Z_LOW_TO_MID_MM; break;
    default:        mm = 0.0f; break;
    }
    return RS_Z_DIR * mm / RS_Z_LEAD_MM * RS_2PI;
}

static void rs_fail(rs_fault_t f)
{
    if (s_state == RS_Z_FAULT) return;
    s_state = RS_Z_FAULT;
    s_fault = f;
    s_at = RS_Z_NONE;
    /* 限速写 0：保持使能和保持力矩。CAN 断了这帧也发不出去 */
    (void)rs_write_float(RS_IDX_LIMIT_SPD, 0.0f);
    printf("[RS] FAULT %s  pos %.3f tgt %.3f spd %.3f err 0x%02X tx_fail %lu\r\n",
           rs_z_fault_name(), s_info.pos_rad, s_target_rad, s_info.spd_rad_s,
           s_fb_err, (unsigned long)s_info.tx_fail);
}

/* 初始化：一次发一帧，帧间隔 RS_INIT_STEP_MS，不阻塞主循环 */
static void rs_init_step(uint32_t now)
{
    if (now - s_init_tick < RS_INIT_STEP_MS) return;
    s_init_tick = now;

    uint8_t zero[8] = {0};
    int r = 0;
    switch (s_init_step) {
    case 0: r = rs_send(RS_TYPE_STOP, zero); break;                    /* 先失能才能切模式 */
    case 1: r = rs_write_u8(RS_IDX_RUN_MODE, RS_MODE_CSP); break;
    case 2: r = rs_write_float(RS_IDX_LIMIT_SPD, RS_Z_SPEED); break;
    case 3: r = rs_write_float(RS_IDX_LOC_REF, s_high); break;        /* 目标 = 当前，使能后不动 */
    case 4: r = rs_send(RS_TYPE_ENABLE, zero); break;
    default:
        s_high_valid = 1U;
        s_target_rad = s_high;
        s_at = s_target = RS_Z_HIGH;
        s_last_reply = now;
        s_state = RS_Z_READY;
        printf("[RS] READY  high = %.4f rad\r\n", s_high);
        return;
    }
    if (r != 0) { rs_fail(RS_FAULT_TX); return; }
    s_init_step++;
}

static void rs_move_sample(uint32_t now)
{
    float err = rs_absf(s_target_rad - s_info.pos_rad);
    if (s_best_err - err >= RS_PROGRESS_RAD) {
        s_best_err = err;
        s_last_progress = now;
    }
    if (err <= RS_POS_TOL && rs_absf(s_info.spd_rad_s) <= RS_SPD_TOL) {
        /* 第一次进入到位区给一次完整的确认窗口，之后抖动不再续时间 */
        if (!s_settling) { s_settling = 1U; s_last_progress = now; }
        if (++s_settled >= RS_SETTLE_SAMPLES) {
            s_at = s_target;
            s_state = RS_Z_READY;
            printf("[RS] at %s  %lu ms\r\n", rs_z_pos_name(s_at), (unsigned long)(now - s_move_tick));
        }
    } else {
        s_settled = 0U;
    }
}

void rs_init(void)
{
    bsp_fdcan_register_rx(RS_FDCAN, rs_rx_cb);
    rs_z_reset();
}

void rs_z_reset(void)
{
    s_req_idx = 0U;
    s_reply_ready = 0U;
    s_fb_err = 0U;
    s_new_pos = s_new_spd = 0U;
    s_high_valid = 0U;
    s_at = s_target = RS_Z_NONE;
    s_fault = RS_FAULT_NONE;
    s_init_step = 0U;
    s_last_req = HAL_GetTick() - RS_PROBE_MS;   /* 马上发第一次探测 */
    s_state = RS_Z_PROBE;
}

void rs_poll(uint32_t now)
{
    /* 1. 收应答 / 应答超时 */
    if (s_req_idx != 0U) {
        if (s_reply_ready) {
            uint16_t idx = s_req_idx;
            float v = s_reply_val;
            s_req_idx = 0U;
            s_last_reply = now;
            if (idx == RS_IDX_MECH_POS) { s_info.pos_rad = v; s_new_pos = 1U; }
            else if (idx == RS_IDX_MECH_VEL) { s_info.spd_rad_s = v; s_new_spd = 1U; }
        } else if (now - s_req_tick >= RS_REPLY_TIMEOUT_MS) {
            s_req_idx = 0U;
        }
    }

    s_info.online  = s_last_reply != 0U && (now - s_last_reply) < RS_OFFLINE_MS;
    s_info.rx_cnt  = s_rx_cnt;
    s_info.fb_err  = s_fb_err;
    s_info.fb_mode = s_fb_mode;
    s_info.temp_c  = s_fb_temp;

    /* 2. 状态机 */
    switch (s_state) {
    case RS_Z_PROBE:
        if (s_new_pos) {
            s_new_pos = 0U;
            s_high = s_info.pos_rad;   /* ⚠ 机构此时必须在高位 */
            s_init_step = 0U;
            s_init_tick = now - RS_INIT_STEP_MS;
            s_state = RS_Z_INIT;
            printf("[RS] found motor, pos %.4f rad, init\r\n", s_high);
        } else if (s_req_idx == 0U && now - s_last_req >= RS_PROBE_MS) {
            (void)rs_read_start(RS_IDX_MECH_POS, now);
        }
        return;

    case RS_Z_INIT:
        rs_init_step(now);
        return;

    case RS_Z_READY:
    case RS_Z_MOVING:
        if (!s_info.online) { rs_fail(RS_FAULT_OFFLINE); return; }
        if (s_fb_err != 0U) { rs_fail(RS_FAULT_MOTOR); return; }
        break;

    case RS_Z_FAULT:
    default:
        /* 继续低频读位置，屏幕上还能看到数值 */
        break;
    }

    if (s_state == RS_Z_MOVING) {
        if (s_new_pos && s_new_spd) {
            s_new_pos = s_new_spd = 0U;
            rs_move_sample(now);
        }
        if (s_state == RS_Z_MOVING && now - s_last_progress >= RS_STALL_MS) {
            rs_fail(RS_FAULT_STALL);
            return;
        }
    }

    /* 3. 轮流读位置 / 速度。MOVING 时读完位置马上读速度，凑成一次采样 */
    if (s_req_idx == 0U) {
        uint32_t period = s_state == RS_Z_MOVING ? RS_MOVE_POLL_MS : RS_IDLE_POLL_MS;
        uint8_t go = (s_state == RS_Z_MOVING && s_next_idx == RS_IDX_MECH_VEL) ||
                     (now - s_last_req >= period);
        if (go && rs_read_start(s_next_idx, now) == 0)
            s_next_idx = (s_next_idx == RS_IDX_MECH_POS) ? RS_IDX_MECH_VEL : RS_IDX_MECH_POS;
    }
}

int rs_z_move(rs_z_pos_t p)
{
    if (p != RS_Z_LOW && p != RS_Z_HIGH && p != RS_Z_MID) return -1;
    if (s_state != RS_Z_READY && s_state != RS_Z_MOVING) return -2;

    s_target_rad = s_high + rs_offset_rad(p);
    if (rs_write_float(RS_IDX_LOC_REF, s_target_rad) != 0) {
        rs_fail(RS_FAULT_TX);
        return -2;
    }
    uint32_t now = HAL_GetTick();
    s_target = p;
    s_at = RS_Z_NONE;
    s_best_err = rs_absf(s_target_rad - s_info.pos_rad);
    s_move_tick = s_last_progress = now;
    s_settled = s_settling = 0U;
    s_new_pos = s_new_spd = 0U;
    s_state = RS_Z_MOVING;
    return 0;
}

/* ================================================================ 查询 */

rs_z_state_t rs_z_state(void) { return s_state; }
rs_fault_t   rs_z_fault(void) { return s_fault; }
rs_z_pos_t   rs_z_at(void)    { return s_state == RS_Z_READY ? s_at : RS_Z_NONE; }
rs_z_pos_t   rs_z_target(void) { return s_target; }
const rs_info_t *rs_info(void) { return &s_info; }

const char *rs_z_state_name(void)
{
    static const char *const k[] = { "PROBE", "INIT", "READY", "MOVING", "FAULT" };
    return (unsigned)s_state < 5U ? k[s_state] : "?";
}

const char *rs_z_fault_name(void)
{
    static const char *const k[] = { "none", "offline", "tx fail", "stall", "motor err" };
    return (unsigned)s_fault < 5U ? k[s_fault] : "?";
}

const char *rs_z_pos_name(rs_z_pos_t p)
{
    switch (p) {
    case RS_Z_LOW:  return "LOW";
    case RS_Z_HIGH: return "HIGH";
    case RS_Z_MID:  return "MID";
    default:        return "--";
    }
}

int rs_z_depth_mm(float *mm)
{
    if (!s_high_valid || mm == NULL) return -1;
    *mm = RS_Z_DIR * (s_info.pos_rad - s_high) / RS_2PI * RS_Z_LEAD_MM;
    return 0;
}
