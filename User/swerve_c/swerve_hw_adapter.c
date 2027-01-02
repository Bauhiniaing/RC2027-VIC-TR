/**
 * @file    swerve_hw_adapter.c
 * @brief   舵轮硬件适配实现：3508 舵向 + U10 (VESC) 驱动 + ELRS 遥控 + HiPNUC 陀螺仪
 *
 *  轮位 i 的约定见 swerve_chassis.h：0 左前、1 右前、2 右后、3 左后。
 *  下面几张表决定每个轮子用哪个电机，以及方向和零点。
 *  SWERVE_REAL_MASK 没置位的轮子走虚拟轮，不碰任何电机。
 */
#include "swerve_hw_adapter.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "main.h"
#include "motor_cfg.h"
#include "motor_ctrl.h"
#include "dji_motor.h"
#include "vesc.h"
#include "steer_home.h"
#include "bsp_crsf.h"
#include "bsp_imu.h"

#define DEG2RAD     0.0174532925f
#define RAD2DEG     57.2957795f
#define TWO_PI_F    6.28318530717959f

/* ---- 配对（组 g = 0~3，一一对应）----
 *   组 g：3508 ID(g+1)（舵向，steer_home.c 的 k_motor/k_photo）+ VESC Controller ID(31+g) + 光电 g
 *   光电 g：0 = PE13（PHOTO_CH_STEER）、1 = PE9（PHOTO_CH_2）、2 = PA0（PHOTO_CH_3）、3 = PA2（PHOTO_CH_4）
 * 舵向电机 / 光电 / 回正零点由 steer_home.c 的表统一给出（steer_home_motor / steer_home_zero_deg），
 * 这里只放两样：组 → VESC 的表，以及运动学轮位 → 组的表。 */
static const vesc_idx_t k_vesc_by_group[SWERVE_WHEEL_NUM] = { VESC_U10_1, VESC_U10_2, VESC_U10_3, VESC_U10_4 };

/* 轮位（运动学角位：0 左前、1 右前、2 右后、3 左后）→ 组。
 * 按装车接线：左前 = 组 1（ID2 + VESC 32 + PE9）、右前 = 组 0（ID1 + VESC 31 + PE13）、
 *             右后 = 组 2（ID3 + VESC 33 + PA0）、左后 = 组 3（ID4 + VESC 34 + PA2）。
 * 实际角位不一样只改这一张表（元素是 组号 = 3508 ID - 1）。 */
static const uint8_t k_wheel_group[SWERVE_WHEEL_NUM] = { 1, 0, 2, 3 };
_Static_assert(STEER_WHEEL_NUM == SWERVE_WHEEL_NUM, "steer_home 和底盘的轮数要一致");

/* ---- TODO：方向（装车后逐轮核对） ----
 * 舵向：逻辑角 +90° 时轮子应朝车体左侧；反了改 -1
 * 驱动：舵角 0°、给正速度时轮子应往车头方向滚；反了改 -1 */
static const float k_steer_sign[SWERVE_WHEEL_NUM] = { 1.0f, 1.0f, 1.0f, 1.0f };
/* 轮位顺序：0 左前(组1/VESC32)、1 右前(组0/VESC31)、2 右后(组2/VESC33)、3 左后(组3/VESC34)
 * VESC 33（右后）实测反转，改 -1 */
static const float k_drive_sign[SWERVE_WHEEL_NUM] = { 1.0f, 1.0f, -1.0f, 1.0f };

/* 轮位索引，作为各接口的 ctx 传回来（ctx 指向这里的元素） */
static uint8_t k_wheel_id[SWERVE_WHEEL_NUM] = { 0, 1, 2, 3 };

/* 虚拟轮：记住最后一次设定值，读的时候原样返回 */
static float s_virt_angle[SWERVE_WHEEL_NUM];
static float s_virt_speed[SWERVE_WHEEL_NUM];

static inline bool is_real(uint8_t w) { return (SWERVE_REAL_MASK >> w) & 1u; }

static inline uint8_t grp(uint8_t w) { return k_wheel_group[w]; }                 /* 轮位 -> 组 */
static inline int steer_motor(uint8_t w) { return steer_home_motor(grp(w)); }      /* 3508 下标 */
static inline vesc_idx_t drive_vesc(uint8_t w) { return k_vesc_by_group[grp(w)]; } /* VESC 下标 */

/* 这个轮子能不能出力：真实轮必须回正成功（HOME_DONE）且 3508 在线。
 * 舵机掉线 / 回正失败只让这一个轮子不出力，其他轮子照常（整机掉线保护已关闭） */
static inline bool wheel_active(uint8_t w)
{
    if (!is_real(w)) return true;
    if (!steer_home_ok(grp(w))) return false;
    return dji_motor_is_online(steer_motor(w)) != 0;
}

static inline float steer_zero(uint8_t w) { return steer_home_zero_deg(grp(w)); }

/* ---------------- 时基：DWT 周期计数器，微秒 ----------------
 * CYCCNT 在 480MHz 下约 8.9s 回绕一次，直接 CYCCNT/480 会在回绕时从 894 万 us 跳回 0，
 * 返回值就不是「32 位自然回绕」，底盘算出的 dt 会错一次。
 * 这里按增量累加，返回值在 2^32 us（约 71 分钟）处正常回绕。
 * 只被 Swerve_Update 调用（同一个中断），不用加锁。 */
static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint32_t get_us(void)
{
    static uint32_t last_cyc, us, frac;
    uint32_t cyc_per_us = SystemCoreClock / 1000000U;
    uint32_t now = DWT->CYCCNT;

    frac += now - last_cyc;
    last_cyc = now;
    us   += frac / cyc_per_us;
    frac %= cyc_per_us;
    return us;
}

/* ---------------- 舵向（3508，位置环在 motor_ctrl 里） ----------------
 * 逻辑角 a（rad）与电机输出轴角 p（deg）：p = sign·a_deg + zero，a = sign·(p - zero) */
static void sw_steer_set_angle(void *ctx, float rad)
{
    uint8_t w = *(const uint8_t *)ctx;
    if (!is_real(w)) {
        s_virt_angle[w] = rad;
        return;
    }
    if (!steer_home_ok(grp(w))) {
        return;     /* 回正失败 / 舵机不在线的轮子：保持电机关断（motor_ctrl_off），不让它乱转 */
    }
    float phys = k_steer_sign[w] * (rad * RAD2DEG) + steer_zero(w);
    motor_ctrl_set_pos(steer_motor(w), phys, SWERVE_STEER_MAX_RPM);
}

static float sw_steer_get_angle(void *ctx)
{
    uint8_t w = *(const uint8_t *)ctx;
    if (!is_real(w)) {
        return s_virt_angle[w];
    }
    if (!steer_home_ok(grp(w))) {
        return 0.0f;    /* 回正失败的轮子不参与解算（这一路的驱动目标会被清零） */
    }
    const dji_motor_t *m = dji_motor_get(steer_motor(w));
    return k_steer_sign[w] * (m->out_angle_deg - steer_zero(w)) * DEG2RAD;
}

static void sw_steer_set_free(void *ctx)
{
    uint8_t w = *(const uint8_t *)ctx;
    if (is_real(w)) {
        motor_ctrl_off(steer_motor(w));
    }
}

/* ---------------- 驱动（U10 / VESC，速度用 ERPM） ----------------
 *   轮子线速 v → 轮转速 n_w = v/(2πr)·60 → 电机机械转速 = n_w·减速比 → ERPM = ·极对数 */
#define MPS_PER_ERPM  (TWO_PI_F * SWERVE_WHEEL_RADIUS_M / 60.0f / SWERVE_DRIVE_GEAR / VESC_POLE_PAIRS)

static void sw_drive_set_speed(void *ctx, float mps)
{
    uint8_t w = *(const uint8_t *)ctx;
    s_virt_speed[w] = mps;      /* 虚拟轮的读数；SWERVE_DRIVE_USE_FB=0 时真实轮也用它当反馈 */
    if (!is_real(w)) {
        return;
    }
    if (!wheel_active(w)) {
        /* 舵向回正失败 / 舵机掉线：这一个轮子的驱动给 0，其他轮子照常 */
        vesc_set_erpm((uint8_t)drive_vesc(w), 0.0f);
        return;
    }
    vesc_set_erpm((uint8_t)drive_vesc(w), k_drive_sign[w] * mps / MPS_PER_ERPM);
}

static float sw_drive_get_speed(void *ctx)
{
    uint8_t w = *(const uint8_t *)ctx;
    float erpm = 0.0f;
    if (!is_real(w) || !SWERVE_DRIVE_USE_FB) {
        return s_virt_speed[w];
    }
    if (!vesc_get_erpm((uint8_t)drive_vesc(w), &erpm)) {
        return 0.0f;    /* 没打开 CAN Status 1 / 没收到反馈：轮速读 0，不掉线保护 */
    }
    return k_drive_sign[w] * erpm * MPS_PER_ERPM;
}

/* ---------------- 陀螺仪 ---------------- */
#if SWERVE_IMU_ENABLE
static float sw_imu_get_yaw(void *ctx)
{
    (void)ctx;
    return SWERVE_IMU_YAW_SIGN * imu_yaw_deg() * DEG2RAD;
}

static bool sw_imu_is_ready(void *ctx)
{
    (void)ctx;
    return imu_is_online() != 0;
}
#endif

/* ---------------- 航向保持（cmd_hook，1ms 中断里执行） ----------------
 * 底盘在「限幅 + 加速度限制之后、解算之前」调用，这里只改 cmd->wz。 */
#if SWERVE_IMU_ENABLE
#define HDG_ROT_TH   0.02f   /* |wz| 小于它 = 操作手没在转，rad/s（和底盘停车阈值一致） */
#define HDG_LIN_TH   0.02f   /* 平移速度大于它 = 车在走，m/s */
static float   s_hdg_target;             /* 原始陀螺仪 yaw，rad */

static float wrap_pi(float a)
{
    while (a >  3.14159265f) a -= TWO_PI_F;
    while (a < -3.14159265f) a += TWO_PI_F;
    return a;
}
#endif

static volatile uint8_t s_hdg_enable = SWERVE_HDG_HOLD_ENABLE;
static volatile uint8_t s_hdg_active;
static volatile float   s_hdg_err;       /* rad */
static uint8_t s_hdg_valid;

static void sw_cmd_hook(SwerveChassis *c, SwerveTwist *cmd, void *ctx)
{
    (void)c; (void)ctx;
#if !SWERVE_IMU_ENABLE
    /* 陀螺仪关闭：航向保持永远不介入，指令原样交给解算 */
    (void)cmd;
    s_hdg_valid = 0;
    s_hdg_active = 0;
    s_hdg_err = 0.0f;
#else
    bool moving   = fabsf(cmd->vx) > HDG_LIN_TH || fabsf(cmd->vy) > HDG_LIN_TH;
    bool rotating = fabsf(cmd->wz) > HDG_ROT_TH;

    if (!s_hdg_enable || !imu_is_online()) {
        s_hdg_valid = 0;
        s_hdg_active = 0;
        s_hdg_err = 0.0f;
        return;
    }
    /* 用原始 yaw（不减 ZeroYaw 的零点），按键重设场地零点时目标不会跳 */
    float yaw = sw_imu_get_yaw(NULL);

    if (rotating || !moving || !s_hdg_valid) {
        /* 操作手在转 / 车停着 / 刚启用：跟随当前朝向，不纠正 */
        s_hdg_target = yaw;
        s_hdg_valid = 1;
        s_hdg_active = 0;
        s_hdg_err = 0.0f;
        return;
    }

    float err = wrap_pi(s_hdg_target - yaw);
    s_hdg_err = err;
    s_hdg_active = 1;
    if (fabsf(err) < SWERVE_HDG_DEADBAND_DEG * DEG2RAD) {
        err = 0.0f;
    }
    float wz = SWERVE_HDG_KP * err;
    const hipnuc_data_t *d = imu_get();
    if (SWERVE_HDG_KD > 0.0f && (d->valid & HIPNUC_VALID_GYR)) {
        wz -= SWERVE_HDG_KD * SWERVE_IMU_YAW_SIGN * d->gyr[2];   /* 角速度阻尼 */
    }
    cmd->wz = SwerveKin_Clamp(wz, SWERVE_HDG_MAX_WZ);
#endif
}

void SwerveAdapter_SetHeadingHold(bool on)
{
    s_hdg_enable = on ? 1u : 0u;
}

bool SwerveAdapter_HeadingHoldActive(void)
{
    return s_hdg_active != 0;
}

float SwerveAdapter_HeadingErrDeg(void)
{
    return s_hdg_err * RAD2DEG;
}

/* ---------------- 激光防撞（safety_hook，1ms 中断里执行，车体系） ----------------
 * 激光驱动通过 SwerveAdapter_SetRange 把读数存进缓存；底盘通过 hw.range[].read 读缓存，
 * 中断里不碰任何传感器硬件，不会阻塞。 */
_Static_assert(SWERVE_RANGE_DIR_NUM == SWERVE_RANGE_NUM, "SWERVE_RANGE_NUM 要和方向数一致");

#define RANGE_NO_LIMIT  1.0e6f

static const float k_range_offset[SWERVE_RANGE_DIR_NUM] = {
    SWERVE_RANGE_OFFSET_FRONT, SWERVE_RANGE_OFFSET_BACK,
    SWERVE_RANGE_OFFSET_LEFT,  SWERVE_RANGE_OFFSET_RIGHT,
};
static uint8_t k_range_dir[SWERVE_RANGE_DIR_NUM] = { 0, 1, 2, 3 };   /* 作为 hw.range[i].ctx */

static volatile float    s_range_m[SWERVE_RANGE_DIR_NUM];      /* 激光原始读数 m */
static volatile uint32_t s_range_tick[SWERVE_RANGE_DIR_NUM];   /* 0 = 从没收到 / 已标记无效 */
static volatile float    s_range_min[SWERVE_RANGE_DIR_NUM] = { 
    SWERVE_RANGE_MIN_M, SWERVE_RANGE_MIN_M, SWERVE_RANGE_MIN_M, SWERVE_RANGE_MIN_M,
};
static volatile uint8_t  s_range_enable = SWERVE_RANGE_ENABLE;
static volatile uint8_t  s_range_limiting;
static float s_range_cap[SWERVE_RANGE_DIR_NUM] = {             /* 各方向当前允许的最大速度 m/s */
    RANGE_NO_LIMIT, RANGE_NO_LIMIT, RANGE_NO_LIMIT, RANGE_NO_LIMIT,
};

void SwerveAdapter_SetRange(SwerveRangeDir dir, float dist_m)
{
    if ((unsigned)dir >= SWERVE_RANGE_DIR_NUM || isnan(dist_m)) return;
    uint32_t t = HAL_GetTick();
    s_range_m[dir] = dist_m;                /* 先写数据再写时间戳 */
    s_range_tick[dir] = (t == 0U) ? 1U : t; /* 0 留给「无效」 */
}

void SwerveAdapter_SetRangeInvalid(SwerveRangeDir dir)
{
    if ((unsigned)dir < SWERVE_RANGE_DIR_NUM) s_range_tick[dir] = 0U;
}

void SwerveAdapter_SetRangeGuard(bool on)
{
    s_range_enable = on ? 1u : 0u;
}

void SwerveAdapter_SetRangeMin(SwerveRangeDir dir, float min_m)
{
    if ((unsigned)dir < SWERVE_RANGE_DIR_NUM) s_range_min[dir] = min_m;
}

/* hw.range[i].read：返回激光原始读数（不减偏置），超时 / 无效返回 false */
static bool sw_range_read(void *ctx, float *dist_m)
{
    uint8_t d = *(const uint8_t *)ctx;
    uint32_t t = s_range_tick[d];
    if (t == 0U || (HAL_GetTick() - t) > SWERVE_RANGE_TIMEOUT_MS) return false;
    *dist_m = s_range_m[d];
    return true;
}

bool SwerveAdapter_GetClearance(SwerveRangeDir dir, float *dist_m)
{
    float raw;
    if ((unsigned)dir >= SWERVE_RANGE_DIR_NUM || dist_m == NULL) return false;
    if (!sw_range_read(&k_range_dir[dir], &raw)) return false;
    *dist_m = raw - k_range_offset[dir];
    return true;
}

bool SwerveAdapter_RangeLimiting(void)
{
    return s_range_limiting != 0;
}

static void sw_safety_hook(SwerveChassis *c, SwerveTwist *cmd, void *ctx)
{
    (void)ctx;
    bool limiting = false;

    for (int d = 0; d < SWERVE_RANGE_DIR_NUM; d++) {
        /* 1) 按剩余距离算这个方向允许的最大速度：保证以 DECEL 刹车能停在最小距离外 */
        float lim = RANGE_NO_LIMIT;
        float min_m = s_range_min[d];
        if (s_range_enable && min_m >= 0.0f) {
            float clr;
            if (SwerveAdapter_GetClearance((SwerveRangeDir)d, &clr)) {
                float room = clr - min_m;
                lim = (room > 0.0f) ? sqrtf(2.0f * SWERVE_RANGE_DECEL * room) : 0.0f;
            } else if (SWERVE_RANGE_INVALID_STOP) {
                lim = 0.0f;
            }
        }
        /* 2) 收紧立即生效；放开按 DECEL 慢慢放，障碍物突然消失（读数跳变）时不会一下冲出去 */
        if (lim < s_range_cap[d]) {
            s_range_cap[d] = lim;
        } else {
            s_range_cap[d] = fminf(lim, s_range_cap[d] + SWERVE_RANGE_DECEL * c->dt);
        }
    }

    /* 3) 只限制朝障碍物的分量，远离 / 横移 / 旋转不受影响 */
    if (cmd->vx >  s_range_cap[SWERVE_RANGE_FRONT]) { cmd->vx =  s_range_cap[SWERVE_RANGE_FRONT]; limiting = true; }
    if (cmd->vx < -s_range_cap[SWERVE_RANGE_BACK])  { cmd->vx = -s_range_cap[SWERVE_RANGE_BACK];  limiting = true; }
    if (cmd->vy >  s_range_cap[SWERVE_RANGE_LEFT])  { cmd->vy =  s_range_cap[SWERVE_RANGE_LEFT];  limiting = true; }
    if (cmd->vy < -s_range_cap[SWERVE_RANGE_RIGHT]) { cmd->vy = -s_range_cap[SWERVE_RANGE_RIGHT]; limiting = true; }
    s_range_limiting = limiting ? 1u : 0u;
}

/* ---------------- 遥控器 ----------------
 * 在 Swerve_Update 里（1ms 中断）调用。返回 false = 不接管 → 没有上位机指令时就是零速刹停。 */
/* 遥控用的坐标系：SWERVE_MODE_ROBOT 或 SWERVE_MODE_FIELD。
 * 主循环里 SwerveAdapter_SetRcFrame 写、1ms 中断里读，单个变量写入是原子的，不用加锁 */
static volatile SwerveMode s_rc_frame = SWERVE_RC_FIELD ? SWERVE_MODE_FIELD : SWERVE_MODE_ROBOT;

/* 1 = 已解锁（拨上 SW1 时摇杆都在中位）。拨下 SW1 / 失控清零 */
static volatile uint8_t s_rc_armed;

/* 摇杆死区：死区内 = 0，死区外重新拉伸到 0~1，推满仍是 1。
 * 摇杆回中不准（中位偏几个 %）时，不会产生一个很小的速度让车自己动 */
static float rc_deadband(float v)
{
    const float d = SWERVE_RC_DEADBAND;
    if (v >  d) return (v - d) / (1.0f - d);
    if (v < -d) return (v + d) / (1.0f - d);
    return 0.0f;
}

static bool sw_rc_read(void *ctx, SwerveTwist *cmd, SwerveMode *mode)
{
    SwerveChassis *c = (SwerveChassis *)ctx;

    /* 只有一个开关：SW1 拨到接管档才动，其他档 / 失控 → 返回 false → 刹停 */
    if (!crsf_is_connected() || crsf_get_sw1() != SWERVE_RC_SW1_ON) {
        s_rc_armed = 0;
        return false;
    }

    rc_sticks_t s = crsf_get_sticks();   /* 前推 / 右推为正 */
    float lx = rc_deadband(s.lx);
    float ly = rc_deadband(s.ly);
    float rx = rc_deadband(s.rx);

    /* 解锁保护：拨上 SW1 的那一刻摇杆必须都在中位，否则不动，等摇杆回中。
     * 防止开关一拨，车就按没回中的摇杆冲出去 */
    if (!s_rc_armed) {
        if (lx != 0.0f || ly != 0.0f || rx != 0.0f) {
            return false;
        }
        s_rc_armed = 1;
    }

#if SWERVE_RC_ZERO_YAW_BTN > 0
    if (crsf_get_button(SWERVE_RC_ZERO_YAW_BTN)) {
        Swerve_ZeroYaw(c);
    }
#else
    (void)c;
#endif

    cmd->vx =  ly * SWERVE_MAX_V_MPS;    /* 前 = +x */
    cmd->vy = -lx * SWERVE_MAX_V_MPS;    /* 左 = +y，摇杆右推为正，取反 */
    cmd->wz = -rx * SWERVE_MAX_W_RADPS;  /* 逆时针 = +，右摇杆左推 = 逆时针 */

    /* 坐标系不再由拨杆决定。FIELD 时陀螺仪离线，底盘会自动按 ROBOT 处理 */
    *mode = s_rc_frame;
    return true;
}

/* ---------------- 陀螺仪 / 坐标系接口 ---------------- */
void SwerveAdapter_SetRcFrame(SwerveMode frame)
{
    if (frame == SWERVE_MODE_ROBOT || frame == SWERVE_MODE_FIELD) {
        s_rc_frame = frame;
    }
}

SwerveMode SwerveAdapter_GetRcFrame(void)
{
    return s_rc_frame;
}

bool SwerveAdapter_ImuReady(void)
{
#if SWERVE_IMU_ENABLE
    return imu_is_online() != 0;
#else
    return false;   /* 陀螺仪已关闭 */
#endif
}

bool SwerveAdapter_ZeroYaw(SwerveChassis *chassis)
{
    if (chassis == NULL || !SwerveAdapter_ImuReady()) {
        return false;
    }
    Swerve_ZeroYaw(chassis);
    return true;
}

bool SwerveAdapter_GetYawDeg(const SwerveChassis *chassis, float *deg)
{
    float rad;
    if (deg == NULL || !Swerve_GetYaw(chassis, &rad)) {
        return false;
    }
    *deg = rad * RAD2DEG;
    return true;
}

/* ---------------- 对外 ---------------- */
int SwerveAdapter_Diag(const SwerveChassis *c, bool started, char *buf, int n)
{
    if (c == NULL || buf == NULL || n <= 0) {
        return 2;
    }
    if (!started) {
        snprintf(buf, n, "WAIT HOME");          /* 舵向光电回正还没完成 */
        return 1;
    }

    switch (Swerve_GetState(c)) {
    case SWERVE_STATE_INIT:
        /* 掉线保护已关闭（is_online 留 NULL），正常不会停在这里；保留诊断以防万一 */
        for (uint8_t w = 0; w < SWERVE_WHEEL_NUM; w++) {
            float erpm;
            if (!is_real(w)) continue;
            if (!dji_motor_is_online(steer_motor(w))) {
                snprintf(buf, n, "NO 3508 w%u", w);
                return 1;
            }
            if (SWERVE_DRIVE_USE_FB && !vesc_get_erpm((uint8_t)drive_vesc(w), &erpm)) {
                snprintf(buf, n, "NO VESC FB w%u", w);
                return 1;
            }
        }
        snprintf(buf, n, "INIT");
        return 1;

    case SWERVE_STATE_READY:
        if (!crsf_is_connected()) {
            snprintf(buf, n, "RC LOST");
            return 1;
        }
        if (crsf_get_sw1() != SWERVE_RC_SW1_ON) {
            snprintf(buf, n, "SW1=%d need %d", crsf_get_sw1(), SWERVE_RC_SW1_ON);
            return 1;
        }
        if (!s_rc_armed) {
            snprintf(buf, n, "CENTER STICKS");   /* 拨上 SW1 时摇杆没回中，松手回中后才解锁 */
            return 1;
        }
        {
            /* 后缀：+H = 航向保持打开且陀螺仪在线；noIMU = 要用陀螺仪但它离线（场地系 / 航向保持都失效） */
            bool need_imu = (s_rc_frame == SWERVE_MODE_FIELD) || s_hdg_enable;
            const char *sfx = !need_imu ? "" : !SwerveAdapter_ImuReady() ? " noIMU"
                            : s_hdg_enable ? " +H" : "";
            /* 末尾 W = 激光防撞正在限速（靠近障碍物了） */
            snprintf(buf, n, "RUN %s%s%s", s_rc_frame == SWERVE_MODE_FIELD ? "FIELD" : "ROBOT", sfx,
                     s_range_limiting ? " W" : "");
        }
        return 0;

    default:
        snprintf(buf, n, "FAULT f%02lX", (unsigned long)Swerve_GetFault(c));   /* 01 舵向掉线 02 驱动掉线 */
        return 2;
    }
}

void SwerveAdapter_Start(void)
{
    for (uint8_t w = 0; w < SWERVE_WHEEL_NUM; w++) {
        if (is_real(w) && steer_home_ok(grp(w))) {
            motor_ctrl_set_accel(steer_motor(w), SWERVE_STEER_ACCEL);   /* 回正失败的轮子保持关断 */
        }
    }
}

bool SwerveAdapter_Init(SwerveChassis *chassis)
{
    SwerveConfig cfg;
    SwerveHw hw;
    int i;

    if (chassis == NULL) {
        return false;
    }
    memset(&hw, 0, sizeof(hw));

    Swerve_DefaultConfig(&cfg, SWERVE_WHEELBASE_M, SWERVE_TRACK_M);
    cfg.max_vx = SWERVE_MAX_V_MPS;
    cfg.max_vy = SWERVE_MAX_V_MPS;
    cfg.max_wz = SWERVE_MAX_W_RADPS;
    /* 单轮最高轮速 = VESC 软件限幅对应的线速度 */
    cfg.max_wheel_speed = VESC_ERPM_MAX * MPS_PER_ERPM;
    /* VESC 自己还有一道斜坡（VESC_ERPM_RAMP）。底盘的加速度如果比它大，实际轮速跟不上指令，
     * 余弦补偿和停稳判断都会失真。这里取两者较小的，并留 10% 余量 */
    cfg.max_accel = fminf(SWERVE_MAX_ACCEL, 0.9f * VESC_ERPM_RAMP * MPS_PER_ERPM);
    /* 停车时舵向保持原角度，不摆 X 形（摆 X 形会让轮子在没推摇杆时自己转到 ±45°） */
    cfg.park_enable = SWERVE_PARK_ENABLE;

    vesc_init();    /* 挂接 VESC 状态帧接收（VESC Tool 里要打开 CAN Status 1） */
    dwt_init();

    for (i = 0; i < SWERVE_WHEEL_NUM; i++) {
        hw.steer[i].set_angle  = sw_steer_set_angle;
        hw.steer[i].get_angle  = sw_steer_get_angle;
        hw.steer[i].set_free   = sw_steer_set_free;
        /* is_online 留 NULL = 不做掉线保护（视为始终在线）：
         * 某个舵机掉线不会让整台底盘进 FAULT，只影响它自己那一轮（见 wheel_active） */
        hw.steer[i].is_online  = NULL;
        hw.steer[i].ctx        = &k_wheel_id[i];

        hw.drive[i].set_speed  = sw_drive_set_speed;
        hw.drive[i].get_speed  = sw_drive_get_speed;
        hw.drive[i].is_online  = NULL;      /* 同上：VESC 没反馈也不让底盘 FAULT */
        /* set_brake / set_free / get_current 留 NULL：
         * 刹车和卸力都退化为 set_speed(0)，靠 VESC 斜坡停车 */
        hw.drive[i].ctx        = &k_wheel_id[i];
    }
    hw.get_us = get_us;

#if SWERVE_IMU_ENABLE
    hw.imu.get_yaw  = sw_imu_get_yaw;
    hw.imu.is_ready = sw_imu_is_ready;
#else
    hw.imu.get_yaw  = NULL;     /* 陀螺仪关闭：hw.imu 留空，场地系/航向保持都不生效 */
    hw.imu.is_ready = NULL;
#endif

    hw.remote.read = sw_rc_read;
    hw.remote.ctx  = chassis;

    hw.cmd_hook = sw_cmd_hook;      /* 航向保持（陀螺仪闭环） */

    /* 激光防撞：4 路读缓存（激光驱动调 SwerveAdapter_SetRange 填），车体系下限速 */
    for (i = 0; i < SWERVE_RANGE_DIR_NUM; i++) {
        hw.range[i].read = sw_range_read;
        hw.range[i].ctx  = &k_range_dir[i];
    }
    hw.safety_hook = sw_safety_hook;

    return Swerve_Init(chassis, &cfg, &hw);
}
