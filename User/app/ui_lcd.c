/**
 * @file  ui_lcd.c
 * @brief 屏幕多页面显示（见 ui_lcd.h）
 *
 * 刷新方式：每行固定宽度、末尾补空格覆盖旧字，不清屏，避免闪烁；只有换页时整屏清一次。
 * 加新内容：在对应的 page_xxx() 里用 row(行号, 颜色, "格式", ...) 写一行即可，行号 0~11。
 */
#include "ui_lcd.h"
#include "main.h"
#include "lcd.h"
#include "bsp_lcd_key.h"
#include "bsp_fdcan.h"
#include "bsp_crsf.h"
#include "bsp_imu.h"
#include "bsp_photo.h"
#include "dji_motor.h"
#include "motor_cfg.h"
#include "motor_ctrl.h"
#include "DM_Motor.h"
#include "unitree_motor.h"
#include "steer_home.h"
#include "steer_test.h"
#include "arm.h"
#include "app_chassis.h"
#include "vesc.h"
#include "robstride.h"
#include "rs_test.h"
#include "rs_rc.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

#define UI_REFRESH_MS  200   /* 屏幕刷新 5Hz */
#define UI_FONT        16
#define UI_X           4     /* 左边距 */
#define UI_COLS        34    /* 每行字符数：(280 - 4*2) / 8 */
#define UI_HEAD_Y      0
#define UI_BODY_Y      20
#define UI_ROW_H       17
#define UI_ROWS        12    /* 正文 12 行：y = 20 ~ 223 */
#define UI_FOOT_Y      224

#define C_OK    GREEN
#define C_WARN  YELLOW
#define C_BAD   RED
#define C_TXT   WHITE
#define C_DIM   GRAY
#define C_HEAD_BG DARKBLUE

#define DM_ONLINE_MS 100U    /* 达妙这么久没反馈算离线 */
#define CAN_IDLE_MS  500U    /* CAN 这么久没收到帧算空闲 */

/* 页面顺序和 lcd_key_t 一一对应：MID=总览 UP=遥控 DOWN=电机 LEFT=传感器 RIGHT=机构 */
typedef enum { PAGE_SUM = 0, PAGE_RC, PAGE_MOTOR, PAGE_SENSOR, PAGE_MECH, PAGE_NUM } ui_page_t;

static const char *const k_title[PAGE_NUM] = { "SUMMARY", "RC", "MOTOR", "SENSOR", "MECH" };
static const char *const k_tab[PAGE_NUM]   = { "*SUM", "^RC", "vMOT", "<SNS", ">MECH" };

static ui_page_t s_page = PAGE_SUM;
static uint32_t  s_last_key, s_last_draw;

/* ---------------------------------------------------------------- 绘图工具 */

/* 第 i 行正文，自动补空格到整行宽度（覆盖上次更长的内容） */
static void row(int i, uint16_t fc, const char *fmt, ...)
{
    if (i < 0 || i >= UI_ROWS) return;
    char buf[UI_COLS + 16];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n < 0) n = 0;
    if (n > UI_COLS) n = UI_COLS;
    memset(buf + n, ' ', (size_t)(UI_COLS - n));
    buf[UI_COLS] = '\0';
    LCD_ShowString(UI_X, (uint16_t)(UI_BODY_Y + i * UI_ROW_H), (const uint8_t *)buf, fc, BLACK, UI_FONT, 0);
}

static void draw_header_title(const char *title, uint32_t now)
{
    uint32_t t = now / 1000;
    char buf[UI_COLS + 16];
    snprintf(buf, sizeof(buf), "[%s]", title);
    int n = (int)strlen(buf);
    /* 右侧运行时间 */
    char up[16];
    snprintf(up, sizeof(up), "%02lu:%02lu:%02lu", (unsigned long)(t / 3600 % 100),
             (unsigned long)(t / 60 % 60), (unsigned long)(t % 60));
    int un = (int)strlen(up);
    memset(buf + n, ' ', (size_t)(UI_COLS - n));
    memcpy(buf + UI_COLS - un, up, (size_t)un);
    buf[UI_COLS] = '\0';
    LCD_ShowString(UI_X, UI_HEAD_Y + 1, (const uint8_t *)buf, WHITE, C_HEAD_BG, UI_FONT, 0);
}
#if STEER_TEST_ENABLE
#define UI_UNUSED __attribute__((unused))   /* 测试模式下这些页面不显示，代码保留方便切回 */
#else
#define UI_UNUSED
#endif


static UI_UNUSED void draw_header(uint32_t now)
{
    draw_header_title(k_title[s_page], now);
}

/* 底部页签：当前页反色 */
static void draw_footer(void)
{
    uint16_t x = UI_X;
    for (int p = 0; p < PAGE_NUM; p++) {
        uint8_t cur = (p == (int)s_page);
        LCD_ShowString(x, UI_FOOT_Y, (const uint8_t *)k_tab[p], cur ? BLACK : C_DIM, cur ? CYAN : BLACK, UI_FONT, 0);
        x += (uint16_t)(strlen(k_tab[p]) * 8 + 8);
    }
}

static void draw_frame(void)
{
    LCD_Fill(0, 0, LCD_W, LCD_H, BLACK);
    LCD_Fill(0, 0, LCD_W, 18, C_HEAD_BG);
    if (!STEER_TEST_ENABLE) draw_footer();   /* 测试模式没有页签（只有一页） */
}

/* ---------------------------------------------------------------- 状态汇总小工具 */

static FDCAN_HandleTypeDef *can_handle(int b)
{
    return (b == 1) ? &hfdcan1 : (b == 2) ? &hfdcan2 : &hfdcan3;
}

/* CAN 是否在收帧：rx 计数最近 CAN_IDLE_MS 内涨过 */
static uint8_t can_active(int b, uint32_t now)
{
    static uint32_t last_rx[4], last_chg[4];
    uint32_t rx = bsp_fdcan_get_stat(can_handle(b))->rx_cnt;
    if (rx != last_rx[b]) { last_rx[b] = rx; last_chg[b] = now; }
    return rx != 0 && (now - last_chg[b]) < CAN_IDLE_MS;
}

static void dji_count(int *online, int *total)
{
    *online = 0;
    *total = dji_motor_count();
    for (int i = 0; i < *total; i++) *online += dji_motor_is_online(i);
}

static uint8_t dm_is_online(const DM_Motor_t *d, uint32_t now)
{
    return d->rx_tick != 0 && (now - d->rx_tick) < DM_ONLINE_MS;
}

static void dm_count(uint32_t now, int *online, int *total)
{
    *online = *total = 0;
    for (uint8_t id = DM_Motor_ID_MIN; id <= DM_Motor_ID_MAX; id++) {
        const DM_Motor_t *d = DM_Motor_GetMotor(id);
        if (d == NULL) continue;
        (*total)++;
        *online += dm_is_online(d, now);
    }
}

static void unitree_count(int *online, int *total)
{
    *online = *total = 0;
    for (uint8_t i = 0; i <= UNITREE_ID_MAX; i++) {
        if (unitree_get(i) == NULL) continue;
        (*total)++;
        *online += unitree_is_online(i);
    }
}

/* x/y 在线：全在线绿，部分黄，全离线红，没登记灰 */
static uint16_t count_color(int on, int total)
{
    if (total == 0) return C_DIM;
    return on == total ? C_OK : on ? C_WARN : C_BAD;
}

static const char *arm_fault_name(arm_fault_t f)
{
    switch (f) {
    case ARM_FAULT_NONE:       return "none";
    case ARM_FAULT_BOOT_POSE:  return "boot pose";
    case ARM_FAULT_OFFLINE:    return "motor offline";
    case ARM_FAULT_POSE_LIMIT: return "joint limit";
    default:                   return "?";
    }
}

static uint16_t arm_color(void)
{
    switch (arm_state()) {
    case ARM_READY: return C_OK;
    case ARM_FAULT: return C_BAD;
    default:        return C_WARN;
    }
}

/* 灵足 Z 轴：READY 绿，FAULT 红，其它（PROBE/INIT/MOVING）黄 */
static uint16_t z_color(void)
{
    switch (rs_z_state()) {
    case RS_Z_READY: return C_OK;
    case RS_Z_FAULT: return C_BAD;
    default:         return C_WARN;
    }
}

/* 一行 Z 状态：READY 显示停在哪，MOVING 显示目标，FAULT 显示原因；后面跟深度 mm */
static void z_row(int i, const char *label)
{
    float mm;
    char d[12];
    if (rs_rc_active()) {     /* 灵足遥控手动模式：Z 轴不运行，这行显示使能/方向/故障 */
        int flt = 0;
        for (int k = 0; k < RS_RC_NUM; k++) if (rs_rc_motor(k)->state == RS_RC_FAULT) flt = 1;
        row(i, flt ? C_BAD : (rs_rc_enabled() ? C_OK : C_WARN), "RSRC %s", rs_rc_phase());
        return;
    }
    if (rs_test_active()) {   /* 灵足测试中：Z 轴不运行，这行显示测试进度 */
        row(i, C_WARN, "RSTEST %s", rs_test_phase());
        return;
    }
    if (rs_z_depth_mm(&mm) == 0) snprintf(d, sizeof(d), "%5.1fmm", mm);
    else                         snprintf(d, sizeof(d), "  --");
    switch (rs_z_state()) {
    case RS_Z_READY:
        row(i, z_color(), "%s READY %-4s %s", label, rs_z_pos_name(rs_z_at()), d); break;
    case RS_Z_MOVING:
        row(i, z_color(), "%s ->%-4s     %s", label, rs_z_pos_name(rs_z_target()), d); break;
    case RS_Z_FAULT:
        row(i, z_color(), "%s FAULT %s", label, rs_z_fault_name()); break;
    default:
        row(i, z_color(), "%s %s", label, rs_z_state_name()); break;
    }
}

static uint16_t steer_color(uint8_t w)
{
    steer_home_state_t s = steer_home_state(w);
    return s == HOME_DONE ? C_OK : s == HOME_FAIL ? C_BAD : C_WARN;
}

/* ---------------------------------------------------------------- 中键：总览 */
static UI_UNUSED void page_summary(uint32_t now)
{
    int on, tot;

    if (crsf_is_connected())
        row(0, C_OK, "RC     OK   LQ %3u%%  -%udBm", crsf_get_link()->up_lq, crsf_get_link()->up_rssi1);
    else
        row(0, C_BAD, "RC     LOST");

    /* CAN：ok = 正在收帧，-- = 没帧，BO = 出现过 bus-off */
    char cs[3][4];
    uint16_t cc = C_OK;
    for (int b = 1; b <= 3; b++) {
        const bsp_fdcan_stat_t *s = bsp_fdcan_get_stat(can_handle(b));
        if (s->bus_off_cnt) { strcpy(cs[b - 1], "BO"); cc = C_BAD; }
        else if (can_active(b, now)) strcpy(cs[b - 1], "ok");
        else { strcpy(cs[b - 1], "--"); if (cc == C_OK) cc = C_WARN; }
    }
    row(1, cc, "CAN    1:%s  2:%s  3:%s", cs[0], cs[1], cs[2]);

    dji_count(&on, &tot);
    row(2, count_color(on, tot), "DJI    %d/%d online", on, tot);
    dm_count(now, &on, &tot);
    row(3, count_color(on, tot), "DM     %d/%d online", on, tot);
    unitree_count(&on, &tot);
    row(4, count_color(on, tot), "8010   %d/%d online", on, tot);

    if (imu_is_online())
        row(5, C_OK, "IMU    OK   Y %+7.1f", imu_yaw_deg());
    else
        row(5, C_BAD, "IMU    LOST");

    uint8_t p0 = photo_raw(PHOTO_CH_STEER), p1 = photo_raw(PHOTO_CH_2);
    uint8_t p2 = photo_raw(PHOTO_CH_3),     p3 = photo_raw(PHOTO_CH_4);
    row(6, (p0 || p1 || p2 || p3) ? C_WARN : C_TXT, "PHOTO 13:%d 9:%d 0:%d 2:%d", p0, p1, p2, p3);

    {
        uint8_t ok = steer_home_ok_count();
        int first_fail = -1;
        for (uint8_t w = 0; w < STEER_WHEEL_NUM; w++) {
            if (steer_home_state(w) == HOME_FAIL) { first_fail = w; break; }
        }
        if (ok == STEER_WHEEL_NUM)
            row(7, C_OK, "STEER  %u/%u DONE", ok, (unsigned)STEER_WHEEL_NUM);
        else if (steer_home_waiting_trigger())
            row(7, C_WARN, "STEER  %u/%u press B1", steer_home_found_count(), (unsigned)STEER_WHEEL_NUM);
        else if (first_fail >= 0)
            row(7, C_BAD, "STEER  %u/%u FAIL W%u c%u", ok, (unsigned)STEER_WHEEL_NUM,
                (unsigned)(first_fail + 1), steer_home_fail_code((uint8_t)first_fail));
        else
            row(7, C_WARN, "STEER  %u/%u homing..", ok, (unsigned)STEER_WHEEL_NUM);
    }

    if (arm_state() == ARM_FAULT)
        row(8, C_BAD, "ARM    FAULT %s", arm_fault_name(arm_fault()));
    else
        row(8, arm_color(), "ARM    %s", arm_state_name());

    {
        char d[24];
        int lv = app_swerve_diag(d, sizeof(d));
        row(9, lv == 0 ? C_OK : lv == 1 ? C_WARN : C_BAD, "CHASS  %s", d);
    }
    z_row(10, "Z     ");
    row(11, C_DIM, "lcd key: %-5s adc %4u", lcd_key_name(lcd_key_now()), lcd_key_raw());
}

/* ---------------------------------------------------------------- 上键：遥控器 */
static UI_UNUSED void page_rc(uint32_t now)
{
    (void)now;
    const crsf_link_t *lk = crsf_get_link();
    const crsf_stat_t *st = crsf_get_stat();
    uint8_t ok = (uint8_t)crsf_is_connected();

    row(0, ok ? C_OK : C_BAD, "Link   %s", ok ? "CONNECTED" : "LOST (failsafe)");
    row(1, ok ? C_TXT : C_DIM, "Up     LQ %3u%%  -%3udBm  SNR %+d", lk->up_lq, lk->up_rssi1, lk->up_snr);
    row(2, ok ? C_TXT : C_DIM, "Down   LQ %3u%%  -%3udBm", lk->down_lq, lk->down_rssi);
    row(3, st->crc_err ? C_WARN : C_TXT, "rx %-8lu ok %-7lu crc %lu",
        (unsigned long)st->rx_bytes, (unsigned long)st->frames_ok, (unsigned long)st->crc_err);
    row(4, C_TXT, "CH1-4  %4u %4u %4u %4u", crsf_get_us(0), crsf_get_us(1), crsf_get_us(2), crsf_get_us(3));
    row(5, C_TXT, "CH5-8  %4u %4u %4u %4u", crsf_get_us(4), crsf_get_us(5), crsf_get_us(6), crsf_get_us(7));

    /* 换算后的摇杆：前推、右推都应该是正数 */
    rc_sticks_t sk = crsf_get_sticks();
    row(6, CYAN, "L stick  x %+5.2f  y %+5.2f", sk.lx, sk.ly);
    row(7, CYAN, "R stick  x %+5.2f  y %+5.2f", sk.rx, sk.ry);
    row(8, C_TXT, "SW1 %d   SW2 %d", crsf_get_sw1(), crsf_get_sw2());
    row(9, C_TXT, "KEY 1-6  %d %d %d %d %d %d",
        crsf_get_button(1), crsf_get_button(2), crsf_get_button(3),
        crsf_get_button(4), crsf_get_button(5), crsf_get_button(6));
    row(10, C_TXT, "");
    row(11, C_DIM, "uart err %lu", (unsigned long)st->uart_err);
}

/* ---------------------------------------------------------------- 下键：电机 */
static UI_UNUSED void page_motor(uint32_t now)
{
    int r = 0;

    for (int b = 1; b <= 3; b++) {
        const bsp_fdcan_stat_t *s = bsp_fdcan_get_stat(can_handle(b));
        row(r++, s->bus_off_cnt ? C_BAD : can_active(b, now) ? C_OK : C_DIM,
            "CAN%d rx%-8lu tx%-8lu bo%lu", b,
            (unsigned long)s->rx_cnt, (unsigned long)s->tx_cnt, (unsigned long)s->bus_off_cnt);
    }

    /* 大疆：只列在线的或正在控制的 */
    for (int i = 0; i < dji_motor_count() && r < UI_ROWS; i++) {
        uint8_t on = dji_motor_is_online(i);
        if (!on && motor_ctrl_mode(i) == MOTOR_MODE_OFF) continue;
        const dji_motor_t *m = dji_motor_get(i);
        row(r++, on ? C_OK : C_BAD, "%-8.8s %s %8.1fd %6.1frpm",
            dji_motor_cfg(i)->name, on ? "ON" : "--", m->out_angle_deg, m->out_speed_rpm);
    }

    /* 达妙：pwr 状态 + 角度 + 速度 */
    static const char *const k_pwr[] = { "PROBE", "CLR", "ZERO", "EN", "RUN" };
    for (uint8_t id = DM_Motor_ID_MIN; id <= DM_Motor_ID_MAX && r < UI_ROWS; id++) {
        const DM_Motor_t *d = DM_Motor_GetMotor(id);
        if (d == NULL) continue;
        uint8_t on = dm_is_online(d, now);
        row(r++, !on ? C_BAD : d->power_state == DM_Motor_PWR_RUN ? C_OK : C_WARN,
            "DM%-2u %-4s %-5s %7.1fd %5.2fr/s", d->id, d->type == DM_J4310 ? "4310" : "4340",
            d->power_state <= DM_Motor_PWR_RUN ? k_pwr[d->power_state] : "?",
            d->position * 57.2957795f, d->speed);
    }

    /* 宇树 8010：角度 + 温度 + 错误码 */
    for (uint8_t i = 0; i <= UNITREE_ID_MAX && r < UI_ROWS; i++) {
        const unitree_motor_t *u = unitree_get(i);
        if (u == NULL) continue;
        uint8_t on = unitree_is_online(i);
        row(r++, !on ? C_BAD : u->merror ? C_WARN : C_OK, "%-6.6s %s %8.1fd T%-3d e%u",
            unitree_cfg(i)->name, on ? "ON" : "--", u->out_deg, u->temp, u->merror);
    }

    /* 灵足 Z 轴（FDCAN3）：在线 + 模式(0复位1标定2运行) + 故障位 + 温度 + 转速 */
    if (rs_rc_active()) {
        /* 遥控手动模式：每台一行，在线 + 状态 + 故障位 + 角度 + 转速 */
        for (int k = 0; k < RS_RC_NUM && r < UI_ROWS; k++) {
            const rs_rc_motor_t *m = rs_rc_motor(k);
            row(r++, !m->online ? C_BAD : (m->state == RS_RC_FAULT || m->fb_err) ? C_WARN : C_OK,
                "RS%-2u %s %-5.5s e%02X %7.1fd %6.2fr/s", m->id, m->online ? "ON" : "--",
                rs_rc_state_name(m->state), m->fb_err, m->pos_rad * 57.2957795f, m->spd_rad_s);
        }
    } else if (rs_test_active()) {
        /* 测试中：每台一行，在线 + 故障位 + 角度 + 转速 */
        for (int k = 0; k < RS_TEST_NUM && r < UI_ROWS; k++) {
            const rs_test_motor_t *m = rs_test_motor(k);
            row(r++, !m->online ? C_BAD : (m->fault || m->fb_err) ? C_WARN : C_OK,
                "RS%-2u %s e%02X %8.1fd %6.2fr/s", m->id, m->online ? "ON" : "--",
                m->fb_err, m->pos_rad * 57.2957795f, m->spd_rad_s);
        }
    } else if (r < UI_ROWS) {
        const rs_info_t *ri = rs_info();
        row(r++, !ri->online ? C_BAD : ri->fb_err ? C_WARN : C_OK, "RS%-2u %s m%u e%02X T%-3.0f %6.2fr/s",
            (unsigned)RS_MOTOR_ID, ri->online ? "ON" : "--", ri->fb_mode, ri->fb_err,
            ri->temp_c, ri->spd_rad_s);
    }

    while (r < UI_ROWS) row(r++, C_TXT, "");
}

/* ---------------------------------------------------------------- 左键：传感器 */
static UI_UNUSED void page_sensor(uint32_t now)
{
    (void)now;
    const imu_stat_t *is = imu_get_stat();
    uint8_t ok = (uint8_t)imu_is_online();

    row(0, ok ? C_OK : C_BAD, "IMU    %s", ok ? "ONLINE" : "LOST");
    row(1, ok ? C_TXT : C_DIM, "  Roll  %+8.2f deg", imu_roll_deg());
    row(2, ok ? C_TXT : C_DIM, "  Pitch %+8.2f deg", imu_pitch_deg());
    row(3, ok ? C_TXT : C_DIM, "  Yaw   %+8.2f deg", imu_yaw_deg());
    row(4, (is->crc_err || is->uart_err) ? C_WARN : C_DIM, "  fr %-8lu crc %-5lu err %lu",
        (unsigned long)is->frames, (unsigned long)is->crc_err, (unsigned long)is->uart_err);
    row(5, C_DIM, "  bytes %-9lu drop %lu", (unsigned long)is->bytes, (unsigned long)is->dropped);

    /* 光电 4 路：挡住时黄色。hit 比 edge 少很多 = 有抖动 */
    static const char *const k_photo_name[PHOTO_CH_NUM] = { "PE13", "PE9 ", "PA0 ", "PA2 " };
    for (int i = 0; i < PHOTO_CH_NUM; i++) {
        const photo_t *p = photo_get((photo_ch_t)i);
        uint8_t blk = photo_raw((photo_ch_t)i);
        row(6 + i, blk ? C_WARN : C_TXT, "%s %-7s h%-4lu e%lu", k_photo_name[i],
            blk ? "BLOCKED" : "clear", (unsigned long)p->hits, (unsigned long)p->edges);
    }

    row(10, C_TXT, "");
    row(11, lcd_key_now() ? C_WARN : C_DIM, "LCD key %-5s  adc %4u", lcd_key_name(lcd_key_now()), lcd_key_raw());
}

/* ---------------------------------------------------------------- 右键：机构 */
static UI_UNUSED void page_mech(uint32_t now)
{
    (void)now;
    /* 舵向回正：4 路各一行（ID1~4 = 3508 ID1~4，各自配 VESC 31~34 + 光电 PE13/PE9/PA0/PA2） */
    for (uint8_t w = 0; w < STEER_WHEEL_NUM; w++) {
        steer_home_state_t hs = steer_home_state(w);
        if (hs == HOME_FAIL) {
            static const char *const k_fail[] = { "?", "offline", "no photo", "ret timeout" };
            uint8_t c = steer_home_fail_code(w);
            row(w, C_BAD, "ID%u   FAIL %u %s", (unsigned)(w + 1), c, c <= 3 ? k_fail[c] : "?");
        } else if (hs == HOME_DONE) {
            row(w, C_OK, "ID%u   DONE %+8.2f deg", (unsigned)(w + 1), steer_get_angle(w));
        } else {
            row(w, steer_color(w), "ID%u   %s", (unsigned)(w + 1), steer_home_state_name(w));
        }
    }

    /* 底盘：一句话诊断 + 显示轮舵角 + VESC 驱动 set/fb
     *   WAIT HOME / SW1=x need 2 / RC LOST / RUN ROBOT / FAULT fXX */
    {
        char d[24];
        int lv = app_swerve_diag(d, sizeof(d));
        row(4, lv == 0 ? C_OK : lv == 1 ? C_WARN : C_BAD, "CHASS  %s", d);
        float tg, ms;
        app_swerve_wheel_deg(&tg, &ms);
        row(5, steer_home_all_done() ? CYAN : C_DIM, "  wheel tgt %+6.1f  meas %+6.1f", tg, ms);
        float fb;
        uint8_t vi = (uint8_t)VESC_U10_1;   /* 轮位 1（右前）= 组 0 = ID1 + VESC 31 */
        uint8_t vid = vesc_ctrl_id(vi);
        if (vesc_get_erpm(vi, &fb))
            row(6, C_OK, "  V%u set %+7.0f fb %+7.0f", (unsigned)vid, vesc_get_out_erpm(vi), fb);
        else
            row(6, C_WARN, "  V%u set %+7.0f fb --", (unsigned)vid, vesc_get_out_erpm(vi));
    }

    /* 机械臂 */
    float q1, q2, x, y, e;
    if (arm_state() == ARM_UNCAL) {
        /* 没标定：直接显示标定表要抄的数，不用看串口
         *   ROT = 8010 转子原始角 -> ARM_J1_REF_ROTOR
         *   M1  = 8010 输出轴角(相对上电位置)，抬大臂看它变大还是变小 -> ARM_J1_DIR
         *   M2  = 4340 读数 -> ARM_J2_REF_MOTOR；抬小臂看它变大变小 -> ARM_J2_DIR */
        const unitree_motor_t *u = unitree_get(0);
        uint8_t on1 = unitree_is_online(0), on2 = DM_Motor_IsOnline(1);
        row(7, C_WARN, "ARM    CALIBRATE (not calibrated)");
        if (on1 && u) row(8, CYAN, "  ROT %+9.4f   M1 %+8.2f", u->rotor_pos, unitree_angle_deg(0));
        else          row(8, C_BAD, "  ROT --  8010 offline");
        if (on2)      row(9, CYAN, "  M2  %+8.2f   (4340)", DM_Motor_GetAngle(1));
        else          row(9, C_BAD, "  M2  --  4340 offline");
        if (DM_Motor_IsOnline(2)) row(10, C_TXT, "  TOOL %+8.2f  (4310)", DM_Motor_GetAngle(2));
        else                      row(10, C_DIM, "  TOOL --  4310 offline");
        z_row(11, "Z     ");   /* 标定时没地方放提示行，换成 Z 轴 */
        return;
    }
    if (arm_state() == ARM_FAULT)
        row(7, C_BAD, "ARM    FAULT %s", arm_fault_name(arm_fault()));
    else
        row(7, arm_color(), "ARM    %s  path %s", arm_state_name(), arm_is_done() ? "done" : "moving");
    if (arm_get_joint(&q1, &q2) == 0)
        row(8, C_TXT, "  J1 %+7.1f  J2 %+7.1f deg", q1, q2);
    else
        row(8, C_DIM, "  J1 --      J2 --  (offline)");
    if (arm_get_pos(&x, &y) == 0 && arm_get_ext(&e) == 0)
        row(9, CYAN, "  X %+6.1f Y %+6.1f E %5.1f", x, y, e);
    else
        row(9, C_DIM, "  X  --      Y  --");
    z_row(10, "Z     ");
    {
        const rs_info_t *ri = rs_info();
        row(11, ri->online ? C_TXT : C_DIM, "  pos %+9.2f rad  e%02X", ri->pos_rad, ri->fb_err);
    }
}

/* ---------------------------------------------------------------- 测试模式：舵向角度（STEER_TEST_ENABLE） */
#if STEER_TEST_ENABLE
static void page_steer_test(uint32_t now)
{
    (void)now;
    uint8_t sel = steer_test_sel();
    uint8_t step = steer_test_step();

    row(0, CYAN, "step %2u deg  U/D whl L/R +/-", (unsigned)step);
    for (uint8_t w = 0; w < STEER_WHEEL_NUM; w++) {
        steer_home_state_t hs = steer_home_state(w);
        const char *tag = (w == sel) ? ">" : " ";
        if (hs == HOME_FAIL) {
            static const char *const k_fail[] = { "?", "offline", "no photo", "ret timeout" };
            uint8_t c = steer_home_fail_code(w);
            row(1 + w, C_BAD, "%sW%u FAIL %u %s", tag, (unsigned)(w + 1), c, c <= 3 ? k_fail[c] : "?");
        } else if (hs == HOME_DONE) {
            row(1 + w, (w == sel) ? GREEN : C_TXT, "%sW%u cur %+7.2f tgt %+7.1f", tag,
                (unsigned)(w + 1), steer_get_angle(w), steer_test_target(w));
        } else {
            row(1 + w, C_WARN, "%sW%u %s", tag, (unsigned)(w + 1), steer_home_state_name(w));
        }
    }
    if (steer_home_waiting_trigger())
        row(5, C_WARN, "FOUND %u/%u: press BTN1 to home", steer_home_found_count(), (unsigned)STEER_WHEEL_NUM);
    else
        row(5, C_TXT, "%s", steer_test_msg());

    /* 遥控器（ELRS / CRSF）状态：LOST 看 rx 字节数，一直 0 = 接收机没接上/波特率不对 */
    const crsf_link_t *lk = crsf_get_link();
    const crsf_stat_t *st = crsf_get_stat();
    if (crsf_is_connected())
        row(6, C_OK, "RC OK  LQ%3u%% -%udBm SW%d/%d", lk->up_lq, lk->up_rssi1,
            crsf_get_sw1(), crsf_get_sw2());
    else
        row(6, C_BAD, "RC LOST  SW%d/%d  UART7", crsf_get_sw1(), crsf_get_sw2());
    row(7, (st->crc_err || st->uart_err) ? C_WARN : C_TXT, "RC rx%-6lu ok%-6lu c%-4lu e%lu",
        (unsigned long)st->rx_bytes, (unsigned long)st->frames_ok,
        (unsigned long)st->crc_err, (unsigned long)st->uart_err);

    uint8_t p0 = photo_raw(PHOTO_CH_STEER), p1 = photo_raw(PHOTO_CH_2);
    uint8_t p2 = photo_raw(PHOTO_CH_3),     p3 = photo_raw(PHOTO_CH_4);
    row(8, (p0 || p1 || p2 || p3) ? C_WARN : C_TXT, "PHOTO 13:%d 9:%d 0:%d 2:%d", p0, p1, p2, p3);

    if (sel < STEER_WHEEL_NUM) {
        int m = steer_home_motor(sel);
        float raw = (m >= 0) ? dji_motor_get(m)->out_angle_deg : 0.0f;
        row(9,  CYAN, "zero W%u %+9.2f", (unsigned)(sel + 1), steer_home_zero_deg(sel));
        row(10, CYAN, "raw  W%u %+9.2f", (unsigned)(sel + 1), raw);
    } else {
        row(9,  C_DIM, "");
        row(10, C_DIM, "");
    }
    rc_sticks_t sk = crsf_get_sticks();
    row(11, C_DIM, "L%+.2f %+.2f R%+.2f %+.2f", sk.lx, sk.ly, sk.rx, sk.ry);
}
#endif

/* ---------------------------------------------------------------- 入口 */

static void draw_page(uint32_t now)
{
#if STEER_TEST_ENABLE
    draw_header_title("STEER TEST", now);
    page_steer_test(now);
    return;
#else
    draw_header(now);
    switch (s_page) {
    case PAGE_SUM:    page_summary(now); break;
    case PAGE_RC:     page_rc(now);      break;
    case PAGE_MOTOR:  page_motor(now);   break;
    case PAGE_SENSOR: page_sensor(now);  break;
    case PAGE_MECH:   page_mech(now);    break;
    default: break;
    }
#endif
}

static UI_UNUSED void set_page(ui_page_t p, uint32_t now)
{
    if (p == s_page) return;
    s_page = p;
    draw_frame();
    draw_page(now);
    s_last_draw = now;
}

void ui_init(void)
{
    s_page = PAGE_SUM;
    draw_frame();
}

void ui_poll(uint32_t now)
{
    if (now - s_last_key >= LCD_KEY_POLL_MS) {
        s_last_key = now;
        lcd_key_poll();
        lcd_key_evt_t e;
        while (lcd_key_get_event(&e)) {
#if STEER_TEST_ENABLE
            steer_test_on_key(e);   /* 测试模式：五向键全部给舵向调角用，不切页 */
#else
            /* 只认短按（松手时）切页；长按、连发留给以后调参用 */
            if (e.type == LCD_KEY_CLICK && e.key > LCD_KEY_NONE && e.key < LCD_KEY_NUM)
                set_page((ui_page_t)(e.key - LCD_KEY_MID), now);
#endif
        }
    }
    if (now - s_last_draw >= UI_REFRESH_MS) {
        s_last_draw = now;
        draw_page(now);
    }
}
