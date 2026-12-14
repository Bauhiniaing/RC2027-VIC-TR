/**
 * @file    swerve_chassis.c
 * @brief   舵轮底盘逻辑层实现
 *
 * 接口和参数的含义见 swerve_chassis.h。
 * 本文件的结构（从上到下）：
 *
 *   1. 硬件访问的小包装   统一处理「可选接口填了 NULL」的情况
 *   2. 内部步骤           Swerve_Update 拆出来的各个小步骤，按执行顺序排列
 *   3. 对外函数           头文件里声明的函数
 *
 * 阅读建议：先看最下面的 Swerve_Update 和 run_ready，
 * 这两个函数把所有步骤串了起来，再回头看每个步骤的细节。
 */
#include "swerve_chassis.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/* 单周期 dt 的上限 s。
 * 如果任务被别的事情卡住了几百毫秒，下一次算出的 dt 会很大，
 * 加速度限制一步就会放行很大的速度变化、计时器也会一步跳过去。
 * 把 dt 封顶可以避免这种「卡一下之后猛地一窜」。 */
#define DT_MAX_S        0.05f

/* 轮速目标的绝对值小于它时，认为这个轮子「不需要动」m/s。
 * 此时逆解给出的舵角没有意义，保持上一次的舵角。 */
#define WHEEL_SPEED_EPS 1e-3f

/* ============================================================================
 *  1. 硬件访问的小包装
 *
 *  可选的函数指针可能是 NULL，直接调用会跳到地址 0 导致 HardFault。
 *  所以凡是可选接口都通过下面这些函数访问，由它们负责判空和选择替代行为，
 *  后面的逻辑代码就不用到处写 if (xxx != NULL) 了。
 * ========================================================================== */

/* 舵向是否在线。没提供 is_online 就当它一直在线 */
static bool steer_online(const SwerveSteerIf *m)
{
    return (m->is_online == NULL) ? true : m->is_online(m->ctx);
}

/* 驱动是否在线。没提供 is_online 就当它一直在线 */
static bool drive_online(const SwerveDriveIf *m)
{
    return (m->is_online == NULL) ? true : m->is_online(m->ctx);
}

/* 驱动刹车。没提供 set_brake 就退而求其次：让速度环把轮速控到 0 */
static void drive_brake(const SwerveDriveIf *m)
{
    if (m->set_brake != NULL) {
        m->set_brake(m->ctx);
    } else {
        m->set_speed(m->ctx, 0.0f);
    }
}

/* 驱动卸力。没提供 set_free 就退而求其次：速度目标给 0 */
static void drive_free(const SwerveDriveIf *m)
{
    if (m->set_free != NULL) {
        m->set_free(m->ctx);
    } else {
        m->set_speed(m->ctx, 0.0f);
    }
}

/* 读陀螺仪原始偏航角（未减零点）。
 * 返回 false 的两种情况：没接陀螺仪；接了但 is_ready 报告未就绪。 */
static bool imu_read(const SwerveChassis *c, float *yaw)
{
    const SwerveImuIf *imu = &c->hw.imu;

    if (imu->get_yaw == NULL) {
        return false;
    }
    if (imu->is_ready != NULL && !imu->is_ready(imu->ctx)) {
        return false;
    }
    *yaw = imu->get_yaw(imu->ctx);
    return true;
}

/* ============================================================================
 *  2. 内部步骤
 * ========================================================================== */

/* ----------------------------------------------------------------------------
 *  计算本周期的时间间隔 dt（秒），存到 c->dt
 *
 *  返回 false：这是上电后的第一次调用，还没有「上一次的时间」，算不出 dt。
 *              此时只记录时间戳，本周期不做任何控制。
 *
 *  关于回绕：get_us 返回 32 位无符号数，约 71 分钟溢出回到 0。
 *  无符号减法 (now - last) 在溢出时结果仍然正确，例如
 *  last = 0xFFFFFFF0、now = 0x00000010 时，差值 = 0x20 = 32 us。
 *  所以这里不需要专门判断 now < last。
 * -------------------------------------------------------------------------- */
static bool update_dt(SwerveChassis *c)
{
    uint32_t now = c->hw.get_us();

    if (!c->time_valid) {
        c->last_us = now;
        c->time_valid = true;
        c->dt = 0.0f;
        return false;
    }
    c->dt = (float)(uint32_t)(now - c->last_us) * 1e-6f;    /* us -> s */
    c->last_us = now;
    if (c->dt > DT_MAX_S) {
        c->dt = DT_MAX_S;
    }
    return true;
}

/* ----------------------------------------------------------------------------
 *  读反馈并做正解
 *
 *  每个周期开头统一读一次四个舵角和四个轮速，存进 meas[]，
 *  本周期后面所有步骤都用这份数据，保证前后一致
 *  （不会出现劣弧优化用的舵角和余弦补偿用的舵角不是同一时刻的情况）。
 *
 *  正解结果存进 odom，不论处于什么状态都更新，
 *  所以即使在故障状态下车被推着走，上位机仍然能拿到速度。
 * -------------------------------------------------------------------------- */
static void read_feedback(SwerveChassis *c)
{
    int i;

    for (i = 0; i < SWERVE_WHEEL_NUM; i++) {
        c->meas[i].angle = c->hw.steer[i].get_angle(c->hw.steer[i].ctx);
        c->meas[i].speed = c->hw.drive[i].get_speed(c->hw.drive[i].ctx);
    }
    SwerveKin_Forward(&c->kin, c->meas, &c->odom);
}

/* 检查八个电机是否都在线。返回掉线的故障位，全部在线时返回 SWERVE_FAULT_NONE(0) */
static uint32_t check_offline(const SwerveChassis *c)
{
    int i;
    uint32_t fault = SWERVE_FAULT_NONE;

    for (i = 0; i < SWERVE_WHEEL_NUM; i++) {
        if (!steer_online(&c->hw.steer[i])) {
            fault |= SWERVE_FAULT_STEER_OFFLINE;
        }
        if (!drive_online(&c->hw.drive[i])) {
            fault |= SWERVE_FAULT_DRIVE_OFFLINE;
        }
    }
    return fault;
}

/* ----------------------------------------------------------------------------
 *  过流检查
 *
 *  返回 true 表示「已经连续过流超过设定时间」，应当进入故障。
 *
 *  做法是一个累加计时器 overcurrent_s：
 *    - 本周期有任意一个驱动电流超限  -> 计时器加 dt
 *    - 本周期四个驱动电流都正常      -> 计时器清零
 *  只有计时器累加到 overcurrent_time_s 才返回 true。
 *
 *  这样起步、撞一下产生的短暂电流尖峰不会误触发，
 *  而堵转、卡死这类持续大电流会被抓到。
 * -------------------------------------------------------------------------- */
static bool check_overcurrent(SwerveChassis *c)
{
    int i;
    bool over = false;

    if (c->cfg.overcurrent_limit <= 0.0f) {
        return false;   /* 上限填 0 = 关闭过流保护 */
    }
    for (i = 0; i < SWERVE_WHEEL_NUM; i++) {
        const SwerveDriveIf *m = &c->hw.drive[i];
        /* 没提供 get_current 的轮子跳过；电流取绝对值，正反转都能检测 */
        if (m->get_current != NULL && fabsf(m->get_current(m->ctx)) > c->cfg.overcurrent_limit) {
            over = true;
        }
    }
    if (!over) {
        c->overcurrent_s = 0.0f;
        return false;
    }
    c->overcurrent_s += c->dt;
    return c->overcurrent_s >= c->cfg.overcurrent_time_s;
}

/* ----------------------------------------------------------------------------
 *  把运动相关的状态复位到「静止」
 *
 *  在 INIT -> READY 和清除故障时调用。目的是让车从干净的状态开始：
 *    - ramped 清零：加速度限制从 0 速度重新爬升，不会沿用故障前的速度
 *    - 各计时器清零
 *    - 舵角目标 = 当前实际舵角：进入 READY 的瞬间舵向不会突然转动
 * -------------------------------------------------------------------------- */
static void reset_motion(SwerveChassis *c)
{
    int i;

    memset(&c->ramped, 0, sizeof(c->ramped));
    c->stop_time_s = 0.0f;
    c->overcurrent_s = 0.0f;
    c->parked = false;
    for (i = 0; i < SWERVE_WHEEL_NUM; i++) {
        c->target[i].speed = 0.0f;
        c->target[i].angle = c->meas[i].angle;
    }
}

/* INIT 状态的输出：驱动卸力，舵向不发任何指令。
 * 电机还没全部上线，这时让舵向动起来没有意义，也可能不安全。 */
static void output_idle(SwerveChassis *c)
{
    int i;

    for (i = 0; i < SWERVE_WHEEL_NUM; i++) {
        drive_free(&c->hw.drive[i]);
    }
}

/* FAULT 状态的输出：驱动和舵向都卸力。
 * 舵向的 set_free 是可选的，没提供就不管舵向。 */
static void output_fault(SwerveChassis *c)
{
    int i;

    for (i = 0; i < SWERVE_WHEEL_NUM; i++) {
        drive_free(&c->hw.drive[i]);
        if (c->hw.steer[i].set_free != NULL) {
            c->hw.steer[i].set_free(c->hw.steer[i].ctx);
        }
    }
}

/* ----------------------------------------------------------------------------
 *  选择本周期用谁的指令
 *
 *  优先级从高到低：
 *    1) 遥控器：接了遥控器且 read 返回 true（操作手接管）
 *    2) Swerve_SetCommand 给的指令，前提是没有超时
 *    3) 零速度（超时了，或者从来没人发过指令）
 *
 *  超时计时 cmd_age_s：SetCommand 时清零，这里每周期加 dt。
 *  加到 cmd_timeout_s 之后就不再加了（停在上限），避免长时间无指令时
 *  这个 float 无限增大后精度变差。
 *
 *  注意：遥控器接管期间不会走到下面的计时代码，cmd_age_s 不增加。
 *  所以遥控器一松手，如果上位机最近一次的指令还没「过期」，会接着执行它。
 * -------------------------------------------------------------------------- */
static void select_command(SwerveChassis *c, SwerveTwist *cmd, SwerveMode *mode)
{
    SwerveTwist rc_cmd;
    SwerveMode rc_mode = SWERVE_MODE_ROBOT;

    /* 先清零再交给 read，防止 read 只填了部分成员时用到随机值 */
    memset(&rc_cmd, 0, sizeof(rc_cmd));
    if (c->hw.remote.read != NULL && c->hw.remote.read(c->hw.remote.ctx, &rc_cmd, &rc_mode)) {
        *cmd = rc_cmd;
        *mode = rc_mode;
        return;
    }

    *mode = c->cmd_mode;
    if (c->cfg.cmd_timeout_s > 0.0f) {
        if (c->cmd_age_s < c->cfg.cmd_timeout_s) {
            c->cmd_age_s += c->dt;
        }
        if (c->cmd_age_s >= c->cfg.cmd_timeout_s) {
            memset(cmd, 0, sizeof(*cmd));   /* 超时：指令清零，车会按加速度限制减速停下 */
            return;
        }
    }
    *cmd = c->cmd;
}

/* ----------------------------------------------------------------------------
 *  加速度限制（斜坡）
 *
 *  ramped 是「当前允许的速度」，cmd 是「想要的速度」。
 *  每个周期 ramped 朝 cmd 靠近一步，一步最多走 加速度上限 × dt。
 *  于是不管指令怎么跳变，实际下发的速度都是平滑变化的。加速和减速都受限。
 *
 *  平移部分把 (vx, vy) 当成一个矢量整体限制，而不是 vx、vy 各限各的：
 *  先算出差值矢量 (dvx, dvy) 的长度 d，如果 d 超过本周期允许的步长 step，
 *  就把差值矢量按比例缩短到 step。这样加速方向始终指向目标速度，
 *  车的轨迹不会因为 x、y 两个方向先后到达而拐弯。
 *
 *  旋转部分是一维的，直接对差值做对称限幅。
 * -------------------------------------------------------------------------- */
static void ramp_command(SwerveChassis *c, const SwerveTwist *cmd)
{
    float dvx = cmd->vx - c->ramped.vx;
    float dvy = cmd->vy - c->ramped.vy;
    float dwz = cmd->wz - c->ramped.wz;

    if (c->cfg.max_accel > 0.0f) {
        float step = c->cfg.max_accel * c->dt;      /* 本周期平移速度最多变化多少 */
        float d = sqrtf(dvx * dvx + dvy * dvy);     /* 实际想变化多少 */
        if (d > step) {
            float k = step / d;
            dvx *= k;
            dvy *= k;
        }
    }
    if (c->cfg.max_ang_accel > 0.0f) {
        dwz = SwerveKin_Clamp(dwz, c->cfg.max_ang_accel * c->dt);
    }
    c->ramped.vx += dvx;
    c->ramped.vy += dvy;
    c->ramped.wz += dwz;
}

/* 判断一个速度指令是否算「停车」：三个分量都小于各自的阈值。
 * 用阈值而不是 == 0，是因为摇杆回中、浮点运算后很少正好是 0。 */
static bool is_stop_command(const SwerveChassis *c, const SwerveTwist *t)
{
    return fabsf(t->vx) < c->cfg.stop_lin_th &&
           fabsf(t->vy) < c->cfg.stop_lin_th &&
           fabsf(t->wz) < c->cfg.stop_ang_th;
}

/* ----------------------------------------------------------------------------
 *  停车时的输出
 *
 *  分两个阶段：
 *
 *  阶段一（刚停下）：驱动刹车，舵向保持在最后的方向不动。
 *      不马上转舵向的原因：车可能只是短暂停一下马上又要走，
 *      保持方向可以立刻起步；而且车还在滑行时转舵向会横向搓地。
 *
 *  阶段二（停稳一段时间后）：把四个舵向摆成 X 形锁死。
 *      「停稳」= 四个轮子的实际速度都低于 park_speed_th。
 *      停稳状态持续累计到 park_delay_s 才触发；中途车被推动了就重新计时。
 *
 *  X 形角度只在触发的那一刻计算一次，然后用 parked 标志记住。
 *  如果每个周期都重新做劣弧优化，当舵向恰好在 ±90° 分界附近时，
 *  测量噪声会让结果在两个方向之间来回跳，舵向就会抖。
 * -------------------------------------------------------------------------- */
static void output_stop(SwerveChassis *c)
{
    int i;
    bool still = true;

    /* 四个轮子是否都停稳了 */
    for (i = 0; i < SWERVE_WHEEL_NUM; i++) {
        if (fabsf(c->meas[i].speed) > c->cfg.park_speed_th) {
            still = false;
        }
    }
    if (still) {
        /* 累计到上限就不再加，理由同 cmd_age_s */
        if (c->stop_time_s < c->cfg.park_delay_s) {
            c->stop_time_s += c->dt;
        }
    } else {
        c->stop_time_s = 0.0f;
    }

    /* 触发 X 形锁死（只执行一次） */
    if (c->cfg.park_enable && !c->parked && c->stop_time_s >= c->cfg.park_delay_s) {
        for (i = 0; i < SWERVE_WHEEL_NUM; i++) {
            SwerveWheelState lock;
            lock.speed = 0.0f;
            lock.angle = c->lock_angle[i];
            /* 借用劣弧优化找到离当前舵角最近的等效角度：
             * X 形朝里还是朝外效果一样，所以舵向最多转 90° 就能到位 */
            SwerveKin_Optimize(&lock, c->meas[i].angle);
            c->target[i].angle = lock.angle;
        }
        c->parked = true;
    }

    /* 下发：舵向保持 target 里的角度（阶段一是原方向，阶段二是 X 形），驱动刹车 */
    for (i = 0; i < SWERVE_WHEEL_NUM; i++) {
        c->target[i].speed = 0.0f;
        c->hw.steer[i].set_angle(c->hw.steer[i].ctx, c->target[i].angle);
        drive_brake(&c->hw.drive[i]);
    }
}

/* ----------------------------------------------------------------------------
 *  运动时的输出：逆解 -> 去饱和 -> 劣弧优化 -> 余弦补偿 -> 下发
 *
 *  robot_cmd 必须已经是车体坐标系下的速度。
 * -------------------------------------------------------------------------- */
static void output_move(SwerveChassis *c, const SwerveTwist *robot_cmd, SwerveMode mode)
{
    int i;
    SwerveWheelState want[SWERVE_WHEEL_NUM];    /* 本周期各轮的目标，逐步加工 */

    /* 车在动，停车相关的状态全部复位，下次停车重新计时 */
    c->stop_time_s = 0.0f;
    c->parked = false;

    /* 第 1 步：得到四个轮子的原始目标 */
    if (mode == SWERVE_MODE_LOCK_X || mode == SWERVE_MODE_LOCK_Y) {
        /* 锁向模式不走逆解：四个舵向固定在 0°（X）或 90°（Y），
         * 轮速直接等于对应方向的速度分量。四个轮子始终平行，走得最直 */
        for (i = 0; i < SWERVE_WHEEL_NUM; i++) {
            want[i].angle = (mode == SWERVE_MODE_LOCK_X) ? 0.0f : SWERVE_HALF_PI;
            want[i].speed = (mode == SWERVE_MODE_LOCK_X) ? robot_cmd->vx : robot_cmd->vy;
        }
    } else {
        SwerveKin_Inverse(&c->kin, robot_cmd, want);
    }

    /* 第 2 步：有轮子超过单轮上限时，四轮等比例降速 */
    SwerveKin_Desaturate(want, c->cfg.max_wheel_speed);

    /* 第 3 步：逐个轮子处理并下发 */
    for (i = 0; i < SWERVE_WHEEL_NUM; i++) {
        if (fabsf(want[i].speed) < WHEEL_SPEED_EPS) {
            /* 这个轮子不需要动（比如旋转中心正好在它脚下）。
             * 此时逆解的舵角是无意义的 0，沿用上一次的目标舵角，舵向保持不动 */
            want[i].speed = 0.0f;
            want[i].angle = c->target[i].angle;
        } else {
            /* 劣弧优化：舵向最多转 90°，必要时轮速取反。
             * 之后 want[i].angle 和实际舵角在同一圈，可以直接下发 */
            SwerveKin_Optimize(&want[i], c->meas[i].angle);

            /* 余弦补偿：舵向还没转到位时降低轮速。
             * 舵角误差为 e 时，轮子实际滚动方向和期望方向夹角为 e，
             * 只有 cos(e) 的分量是有用的，其余是侧向搓地。
             * 乘以 cos(e) 后：e=0 全速，e=60° 半速，e=90° 停转等舵向到位 */
            if (c->cfg.cos_scale_enable) {
                want[i].speed *= cosf(want[i].angle - c->meas[i].angle);
            }
        }
        c->target[i] = want[i];     /* 记下来：调试观察，以及下个周期「保持舵角」时用 */
        c->hw.steer[i].set_angle(c->hw.steer[i].ctx, want[i].angle);
        c->hw.drive[i].set_speed(c->hw.drive[i].ctx, want[i].speed);
    }
}

/* ----------------------------------------------------------------------------
 *  READY 状态下一个周期的完整流程
 * -------------------------------------------------------------------------- */
static void run_ready(SwerveChassis *c)
{
    SwerveTwist cmd;        /* 选出来的原始指令 */
    SwerveTwist robot_cmd;  /* 最终用于解算的车体系指令 */
    SwerveMode mode;
    float yaw;

    /* 1) 决定用谁的指令（遥控器 / 上位机 / 零） */
    select_command(c, &cmd, &mode);

    /* 2) 速度限幅 */
    cmd.vx = SwerveKin_Clamp(cmd.vx, c->cfg.max_vx);
    cmd.vy = SwerveKin_Clamp(cmd.vy, c->cfg.max_vy);
    cmd.wz = SwerveKin_Clamp(cmd.wz, c->cfg.max_wz);

    /* 锁向模式只保留一个方向的速度。
     * 在加速度限制之前清零，这样从普通模式切过来时，
     * 被丢掉的分量也是平滑减到 0，而不是瞬间消失 */
    if (mode == SWERVE_MODE_LOCK_X) {
        cmd.vy = 0.0f;
        cmd.wz = 0.0f;
    } else if (mode == SWERVE_MODE_LOCK_Y) {
        cmd.vx = 0.0f;
        cmd.wz = 0.0f;
    }

    /* 3) 加速度限制，结果在 c->ramped 里。
     * 取一份拷贝再往下加工，不要改 ramped 本身：
     * ramped 是斜坡的「记忆」，下个周期要从它继续 */
    ramp_command(c, &cmd);
    robot_cmd = c->ramped;

    /* 4) 用户钩子：可以按激光 / 定位数据修改指令 */
    if (c->hw.cmd_hook != NULL) {
        c->hw.cmd_hook(c, &robot_cmd, c->hw.cmd_hook_ctx);
    }

    /* 5) 场地系模式：把指令从场地系旋转到车体系。
     * 陀螺仪没接或无效时 imu_read 返回 false，跳过转换，等同于车体系模式 */
    if (mode == SWERVE_MODE_FIELD && imu_read(c, &yaw)) {
        robot_cmd = SwerveKin_FieldToRobot(&robot_cmd, yaw - c->yaw_zero);
    }

    /* 5.5) 安全钩子（防撞限速）：此时一定是车体系 */
    if (c->hw.safety_hook != NULL) {
        c->hw.safety_hook(c, &robot_cmd, c->hw.safety_hook_ctx);
    }

    /* 6) 根据最终指令是否为零，走停车或运动两条输出路径 */
    if (is_stop_command(c, &robot_cmd)) {
        output_stop(c);
    } else {
        output_move(c, &robot_cmd, mode);
    }
}

/* ============================================================================
 *  3. 对外函数
 * ========================================================================== */

void Swerve_DefaultConfig(SwerveConfig *cfg, float wheelbase, float track)
{
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    SwerveKin_RectLayout(cfg->wheel_pos, wheelbase, track);

    cfg->max_vx = 3.0f;             /* m/s */
    cfg->max_vy = 3.0f;             /* m/s */
    cfg->max_wz = 4.0f;             /* rad/s，约 230°/s */
    cfg->max_wheel_speed = 4.0f;    /* m/s，请改成你的电机实际能达到的最高轮速 */
    cfg->max_accel = 3.0f;          /* m/s²：0 加速到 3 m/s 需要 1 s */
    cfg->max_ang_accel = 10.0f;     /* rad/s² */
    cfg->stop_lin_th = 0.02f;       /* m/s */
    cfg->stop_ang_th = 0.02f;       /* rad/s */
    cfg->park_enable = true;
    cfg->park_delay_s = 2.0f;       /* s */
    cfg->park_speed_th = 0.05f;     /* m/s */
    cfg->cos_scale_enable = true;
    cfg->cmd_timeout_s = 0.1f;      /* s：上位机至少每 100 ms 发一次指令 */
    cfg->overcurrent_limit = 0.0f;  /* 0 = 过流保护关闭，需要时填阈值 */
    cfg->overcurrent_time_s = 2.0f; /* s */
}

bool Swerve_Init(SwerveChassis *chassis, const SwerveConfig *cfg, const SwerveHw *hw)
{
    int i;

    /* 必填项检查：缺任何一个都直接失败，
     * 比运行到一半跳进空指针（HardFault）容易排查得多 */
    if (chassis == NULL || cfg == NULL || hw == NULL || hw->get_us == NULL) {
        return false;
    }
    for (i = 0; i < SWERVE_WHEEL_NUM; i++) {
        if (hw->steer[i].set_angle == NULL || hw->steer[i].get_angle == NULL ||
            hw->drive[i].set_speed == NULL || hw->drive[i].get_speed == NULL) {
            return false;
        }
    }

    /* 整个对象清零，再把配置和接口拷贝进来。
     * 拷贝之后 chassis 不再依赖调用者的 cfg、hw 变量 */
    memset(chassis, 0, sizeof(*chassis));
    chassis->cfg = *cfg;
    chassis->hw = *hw;

    if (!SwerveKin_Init(&chassis->kin, cfg->wheel_pos)) {
        return false;   /* 轮位非法（四个轮子重合） */
    }
    /* X 形锁死角度只和几何有关，这里算好存起来 */
    SwerveKin_LockAngles(&chassis->kin, chassis->lock_angle);

    chassis->state = SWERVE_STATE_INIT;
    chassis->fault = SWERVE_FAULT_NONE;
    chassis->cmd_mode = SWERVE_MODE_ROBOT;
    /* 把指令「年龄」直接设成超时值：上电后在第一次 SetCommand 之前，
     * 指令视为无效（零速度）。超时功能关闭时 cmd 本身是 0，同样是零速度 */
    chassis->cmd_age_s = cfg->cmd_timeout_s;
    return true;
}

void Swerve_SetCommand(SwerveChassis *chassis, const SwerveTwist *cmd, SwerveMode mode)
{
    if (chassis == NULL || cmd == NULL) {
        return;
    }
    chassis->cmd = *cmd;
    chassis->cmd_mode = mode;
    chassis->cmd_age_s = 0.0f;  /* 「喂狗」：收到新指令，超时重新计 */
}

void Swerve_Update(SwerveChassis *chassis)
{
    uint32_t offline;

    if (chassis == NULL) {
        return;
    }

    /* 无论什么状态，先读反馈、更新里程计 */
    read_feedback(chassis);

    /* 第一次调用还没有 dt，只输出卸力，下个周期再开始 */
    if (!update_dt(chassis)) {
        output_idle(chassis);
        return;
    }

    offline = check_offline(chassis);

    switch (chassis->state) {
    case SWERVE_STATE_INIT:
        /* 等所有电机上线。全部在线后复位运动状态并进入 READY。
         * 本周期仍然输出卸力，从下个周期开始正常控制 */
        if (offline == SWERVE_FAULT_NONE) {
            reset_motion(chassis);
            chassis->state = SWERVE_STATE_READY;
        }
        output_idle(chassis);
        break;

    case SWERVE_STATE_READY:
        /* 先做安全检查，把发现的问题记到 fault 里 */
        if (offline != SWERVE_FAULT_NONE) {
            chassis->fault |= offline;
        }
        if (check_overcurrent(chassis)) {
            chassis->fault |= SWERVE_FAULT_OVERCURRENT;
        }

        if (chassis->fault != SWERVE_FAULT_NONE) {
            /* 有故障：本周期立即卸力并切到 FAULT */
            chassis->state = SWERVE_STATE_FAULT;
            output_fault(chassis);
        } else {
            /* 一切正常：执行完整的控制流程 */
            run_ready(chassis);
        }
        break;

    case SWERVE_STATE_FAULT:
    default:
        /* 故障状态不会自己恢复，一直卸力，直到 Swerve_ClearFault。
         * default 分支：state 被意外改成非法值时也按故障处理，偏向安全 */
        output_fault(chassis);
        break;
    }
}

void Swerve_ClearFault(SwerveChassis *chassis)
{
    if (chassis == NULL) {
        return;
    }
    chassis->fault = SWERVE_FAULT_NONE;
    /* 回到 INIT 而不是直接 READY：重新走一遍「等待全部电机在线」的检查 */
    chassis->state = SWERVE_STATE_INIT;
    reset_motion(chassis);
}

void Swerve_ZeroYaw(SwerveChassis *chassis)
{
    float yaw;

    /* 记下此刻的陀螺仪读数作为零点。之后「读数 - 零点」就是相对此刻朝向的角度 */
    if (chassis != NULL && imu_read(chassis, &yaw)) {
        chassis->yaw_zero = yaw;
    }
}

SwerveState Swerve_GetState(const SwerveChassis *chassis)
{
    return chassis->state;
}

uint32_t Swerve_GetFault(const SwerveChassis *chassis)
{
    return chassis->fault;
}

SwerveTwist Swerve_GetOdomTwist(const SwerveChassis *chassis)
{
    return chassis->odom;
}

bool Swerve_GetYaw(const SwerveChassis *chassis, float *yaw)
{
    float raw;

    if (chassis == NULL || yaw == NULL || !imu_read(chassis, &raw)) {
        return false;
    }
    *yaw = raw - chassis->yaw_zero;
    return true;
}

bool Swerve_GetRange(const SwerveChassis *chassis, int index, float *dist_m)
{
    const SwerveRangeIf *r;

    /* index 越界检查放在取数组元素之前，防止访问到数组外面 */
    if (chassis == NULL || dist_m == NULL || index < 0 || index >= SWERVE_RANGE_NUM) {
        return false;
    }
    r = &chassis->hw.range[index];
    if (r->read == NULL) {
        return false;   /* 这一路没接传感器 */
    }
    return r->read(r->ctx, dist_m);
}

bool Swerve_GetPose(const SwerveChassis *chassis, SwervePose *pose)
{
    const SwerveLocalizerIf *l;

    if (chassis == NULL || pose == NULL) {
        return false;
    }
    l = &chassis->hw.localizer;
    if (l->get_pose == NULL) {
        return false;   /* 没接定位 */
    }
    return l->get_pose(l->ctx, pose);
}
