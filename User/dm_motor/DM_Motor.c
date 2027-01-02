#include "DM_Motor.h"
#include "bsp_fdcan.h"
#include <math.h>
#include <string.h>

/* =====================================================================
 *                 型号参数表 (每个型号一套, 按 DM_Motor_Type_t 选)
 * =====================================================================
 * MIT 量程(p/v/t_max)必须与电机里的 PMAX/VMAX/TMAX 一致; 这里是出厂默认值,
 * 上电时会读电机寄存器, 读到合理值就覆盖(存在每台电机的上下文里)。
 * 速度环调参顺序: 先调 spd_kd(转得软/跟不上 -> 加大; 抖/叫 -> 减小),
 * 带载转速偏低再加 spd_ki。 */
static const DM_MotorParam_t dm_param_j4310 = {
    .p_max = 12.5f, .v_max = 30.0f, .t_max = 10.0f,    /* 出厂默认量程 */
    .kp_max = 500.0f, .kd_max = 5.0f, /* MIT 帧 kp/kd 编码范围, 达妙固件固定 0~500 / 0~5, 不能改 */
    .pos_kp = 20.0f, .pos_kd = 1.0f,                   /* 惯量小, kd 不宜大 */
    .pos_spd = 3.0f,                                   /* 约 170 度/s */
    .spd_kd = 0.8f, .spd_ki = 2.0f, .spd_i_max = 2.0f, /* 积分不超过额定 3 N.m */
    .spd_acc = 20.0f, .spd_limit = 10.0f,
    .reach_tol_deg = 2.0f, .reach_speed = 0.5f, .reach_spd_tol = 0.5f,
};  
                         
static const DM_MotorParam_t dm_param_j4340 = {
    .p_max = 12.5f, .v_max = 10.0f, .t_max = 28.0f,
    .kp_max = 500.0f, .kd_max = 5.0f, /* MIT 帧 kp/kd 编码范围, 达妙固件固定 0~500 / 0~5, 不能改 */         
    .pos_kp = 200.0f, .pos_kd = 5.0f,                 /* 力不够: kp 30→60→100→200 (kp=100 时差 1.9° 停住, 说明重力矩约 3.4 N·m), kd 4→5(上限 5) */
    .pos_spd = 2.0f,                                   /* 约 115 度/s */
    .spd_kd = 2.0f, .spd_ki = 4.0f, .spd_i_max = 5.0f,
    .spd_acc = 20.0f, .spd_limit = 8.0f,
    .reach_tol_deg = 2.0f, .reach_speed = 0.5f, .reach_spd_tol = 0.5f,
};

/* ------------------ 与型号无关的常量 ------------------ */
#define DM_DEG_TO_RAD 0.0174532925f
#define DM_CONTROL_PERIOD 10U /* 控制周期 10ms */
#define DM_REACH_HOLD_MS 50U  /* 误差连续在范围内这么久才算到位, 防止冲过目标那一瞬间误判 */
#define DM_POSITION_TORQUE 0.0f

/* ------------------ 寄存器读写 (帧 ID 0x7FF) ------------------ */
#define DM_REG_CMD_ID 0x7FFU   /* 读写寄存器命令统一发到 0x7FF */
#define DM_REG_READ 0x33U      /* 命令字: 0x33 读 */
#define DM_REG_WRITE 0x55U     /* 命令字: 0x55 写 */
#define DM_REG_SAVE 0xAAU      /* 命令字: 0xAA 保存到 flash (本程序不用) */
#define DM_REG_CTRL_MODE 0x0AU /* RID 10: CTRL_MODE 1=MIT 2=位置速度 3=速度 4=力位混合 */
#define DM_REG_PMAX 0x15U      /* RID 21: PMAX, MIT 帧位置量程 (float) */
#define DM_REG_VMAX 0x16U      /* RID 22: VMAX, MIT 帧速度量程 (float) */
#define DM_REG_TMAX 0x17U      /* RID 23: TMAX, MIT 帧力矩量程 (float) */
#define DM_CTRL_MODE_MIT 1U
#define DM_SPEEDMODE_ID_OFF 0x200U /* 原生速度模式的帧 ID 偏移; 只在探测/清错时用 */

/* ------------------ 上电状态机参数 ------------------ */
#define DM_PROBE_PERIOD_MS 100U /* 探测帧周期(ms) */
#define DM_STEP_DELAY_MS 50U    /* 清错/设零/使能 每一步之间的间隔(ms) */
#define DM_OFFLINE_MS 300U      /* 掉线判定(ms) */
#define DM_ENABLE_RETRY_MAX 5U  /* 使能后没确认成功时的重试次数 */
#define DM_STATE_ENABLED 1U     /* 反馈状态码: 1 = 已使能 */
/* 1 = 上电时把当前位置设为零点(旧行为); 0 = 不设零, 用电机自己存的绝对位置。
 * ⚠ 机械臂靠 4310/4340 的输出轴绝对编码器定角度, 必须保持 0, 否则每次上电零点都被覆盖 */
#define DM_SET_ZERO_ON_BOOT 0

/* 单个电机的内部上下文: 每台电机一份, 互不影响 */
typedef struct
{
    DM_Motor_t m;     /* 对外可读的状态(反馈 + 状态机 + 模式) */
    float target_angle;   /* 角度模式目标 (度) */
    float angle_cmd;      /* 斜坡后实际下发的角度 (度), 以 angle_spd 追 target_angle */
    float angle_spd;      /* 本次转向目标角的速度 (rad/s), SetAngle 传入; 0 = 用参数表 pos_spd */
    float target_speed;   /* 速度模式目标 (rad/s) */
    const DM_MotorParam_t *par; /* 该型号的参数表 */
    float p_max;          /* MIT 位置量程 ±p_max (rad), 默认取参数表, 读到寄存器后覆盖 */
    float v_max;          /* MIT 速度量程 ±v_max (rad/s), 同上 */
    float t_max;          /* MIT 力矩量程 ±t_max (N.m), 同上 */
    float speed_ramp;     /* 斜坡后的实际下发速度 (rad/s) */
    float speed_integral; /* 速度环积分力矩 (N.m), 作为 MIT 前馈力矩下发 */
    uint8_t speed_reset;  /* 1 = 下个周期重新初始化斜坡和积分 */
    uint32_t pwr_tick;    /* 进入当前状态(或上次发帧)的时刻 */
    uint32_t probe_since; /* 本轮探测开始时刻: 只认之后的反馈 */
    uint8_t zero_done;    /* 零点是否已设过: 只在第一次上电设 */
    uint8_t enable_retry; /* ENABLE 状态下已重试次数 */
    uint16_t reach_ms;    /* 误差已连续在范围内多少 ms; >= DM_REACH_HOLD_MS 即到位, 改目标时清零 */
} DM_Motor_Ctx_t;

static DM_Motor_Ctx_t dm_ctx[DM_Motor_MAX_MOTORS];
static uint8_t dm_count = 0U;      /* 已注册的电机数 */
static uint32_t dm_ctrl_tick = 0U; /* 上次发控制帧的时刻(所有电机共用一个 10ms 节拍) */

volatile uint32_t DM_Motor_TxDropCnt = 0;  /* FDCAN3 发送失败次数 */
volatile uint32_t DM_Motor_UnknownIdCnt = 0; /* 控制接口传了没登记的 ID 的次数 */

static float DM_Motor_Clamp(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

/* 数据类型映射转换 */
static uint16_t DM_Motor_FloatToUint(float value, float min, float max, uint8_t bits)
{
    float span = max - min;
    uint32_t range = (1UL << bits) - 1UL;

    if (value < min)
    {
        value = min;
    }
    else if (value > max)
    {
        value = max;
    }

    return (uint16_t)((value - min) * range / span);
}

static float DM_Motor_UintToFloat(uint16_t value, float min, float max, uint8_t bits)
{
    float span = max - min;
    uint32_t range = (1UL << bits) - 1UL;

    return (float)value * span / range + min;
}

static uint8_t DM_Motor_CheckID(uint8_t id)
{
    return (id >= DM_Motor_ID_MIN && id <= DM_Motor_ID_MAX) ? 1U : 0U;
}

/* 按 ID 查找已注册的电机上下文; 没注册返回 NULL */
static DM_Motor_Ctx_t *DM_Motor_Find(uint8_t id)
{
    uint8_t i;

    for (i = 0U; i < dm_count; i++)
    {
        if (dm_ctx[i].m.id == id)
        {
            return &dm_ctx[i];
        }
    }
    return NULL;
}

/* 型号 -> 参数表; 未知型号返回 NULL */
static const DM_MotorParam_t *DM_Motor_GetParam(DM_Motor_Type_t type)
{
    switch (type)
    {
    case DM_J4310: return &dm_param_j4310;
    case DM_J4340: return &dm_param_j4340;
    default:       return NULL;
    }
}

/* 控制接口用: 按 ID 查找; 没登记返回 NULL 并计数(ID 写错时 DM_Motor_UnknownIdCnt 会涨) */
static DM_Motor_Ctx_t *DM_Motor_FindCtrl(uint8_t id)
{
    DM_Motor_Ctx_t *c = DM_Motor_Find(id);

    if (c == NULL)
    {
        DM_Motor_UnknownIdCnt++;
    }
    return c;
}

/* 通用发送: 任意标准帧 ID (MIT 帧发到电机 ID, 寄存器帧发到 0x7FF) */
static void DM_Motor_SendRaw(uint16_t std_id, uint8_t *data, uint8_t len)
{
    /* F4 bxCAN -> H7 FDCAN:
     *   F4: CAN_TxHeaderTypeDef{StdId,IDE,RTR,DLC} + HAL_CAN_AddTxMessage(&hcan1)
     *   H7: FDCAN_TxHeaderTypeDef{Identifier,IdType,TxFrameType,DataLength(宏)...}
     *       + HAL_FDCAN_AddMessageToTxFifoQ, 已封装在 bsp_fdcan_send_std() 里
     *       (经典 CAN、不开 BRS、DLC 转宏都在里面处理)。
     * FDCAN3 发送 FIFO 有 8 级, 满时最多等 2ms (对应 F4 上等 3 个邮箱空出来) */
    uint32_t t0 = HAL_GetTick();
    while (HAL_FDCAN_GetTxFifoFreeLevel(&DM_MOTOR_FDCAN) == 0U && (HAL_GetTick() - t0) < 2U)
    {
    }

    if (bsp_fdcan_send_std(&DM_MOTOR_FDCAN, std_id, data, len) != 0)
    {
        DM_Motor_TxDropCnt++;
    }
}

/* 发 8 字节帧到 CAN ID = id */
void DM_Motor_Send(uint8_t id, uint8_t *data)
{
    DM_Motor_SendRaw(id, data, 8U);
}

/* 初始化: 注册 cfg 表里的电机(去重, 跳过非法 ID / 未知型号) */
void DM_Motor_Init(const DM_Motor_Cfg_t *cfg, uint8_t count)
{
    uint8_t i;
    uint32_t now = HAL_GetTick();

    memset(dm_ctx, 0, sizeof(dm_ctx));
    dm_count = 0U;

    for (i = 0U; i < count && dm_count < DM_Motor_MAX_MOTORS; i++)
    {
        uint8_t id = cfg[i].id;
        const DM_MotorParam_t *par = DM_Motor_GetParam(cfg[i].type);
        DM_Motor_Ctx_t *c;

        if (!DM_Motor_CheckID(id) || par == NULL || DM_Motor_Find(id) != NULL)
        {
            continue;
        }

        c = &dm_ctx[dm_count++];
        c->m.id = id;
        c->m.type = cfg[i].type;
        c->par = par;
        c->p_max = par->p_max;
        c->v_max = par->v_max;
        c->t_max = par->t_max;
        c->m.power_state = DM_Motor_PWR_PROBE;
        c->m.ctrl_mode = DM_Motor_MODE_MIT;
        c->m.ctrl_mode_read = 0xFFU;
        c->speed_reset = 1U;
        c->pwr_tick = now;
        c->probe_since = 0U;
    }
}
/* 本板挂的达妙电机: {CAN ID, 型号}。ID 必须唯一, 范围 1~15 */
void DM_Motor_AllInit(void)
{
    static const DM_Motor_Cfg_t dm_cfg[] = {
        {1, DM_J4340},
        {2, DM_J4310},
        {3, DM_J4310},
        {4, DM_J4340},
    };
    DM_Motor_Init(dm_cfg, (uint8_t)(sizeof(dm_cfg) / sizeof(dm_cfg[0])));
}
/* 使能/失能/清错/设零: 只发给指定 ID */
void DM_Motor_Enable(uint8_t id)
{
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};

    if (DM_Motor_CheckID(id))
    {
        DM_Motor_Send(id, data);
    }
}

void DM_Motor_Disable(uint8_t id)
{
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};

    if (DM_Motor_CheckID(id))
    {
        DM_Motor_Send(id, data);
    }
}

/* 将当前位置设置为电机零点 (0xFE) */
void DM_Motor_SetZeroPosition(uint8_t id)
{
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE};

    if (DM_Motor_CheckID(id))
    {
        DM_Motor_Send(id, data);
    }
}

void DM_Motor_ClearErr(uint8_t id)
{
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};

    if (DM_Motor_CheckID(id))
    {
        DM_Motor_Send(id, data);
    }
}

/* MIT 命令组包并发送 (发给指定 ID, 使用该电机自己的速度量程) */
void DM_Motor_SetMIT(uint8_t id, float position, float speed,
                   float kp, float kd, float torque)
{
    uint16_t p, v, kp_val, kd_val, t;
    uint8_t data[8];
    DM_Motor_Ctx_t *c = DM_Motor_Find(id);

    if (c == NULL)
    {
        return;
    }

    p = DM_Motor_FloatToUint(position, -c->p_max, c->p_max, 16);
    v = DM_Motor_FloatToUint(speed, -c->v_max, c->v_max, 12);
    kp_val = DM_Motor_FloatToUint(kp, 0.0f, c->par->kp_max, 12);
    kd_val = DM_Motor_FloatToUint(kd, 0.0f, c->par->kd_max, 12);
    t = DM_Motor_FloatToUint(torque, -c->t_max, c->t_max, 12);

    data[0] = (uint8_t)(p >> 8);
    data[1] = (uint8_t)p;
    data[2] = (uint8_t)(v >> 4);
    data[3] = (uint8_t)((v << 4) | (kp_val >> 8));
    data[4] = (uint8_t)kp_val;
    data[5] = (uint8_t)(kd_val >> 4);
    data[6] = (uint8_t)((kd_val << 4) | (t >> 8));
    data[7] = (uint8_t)t;

    DM_Motor_Send(id, data);
}

/* 反馈数据解析: 电机 ID 取自帧 D[0] 低 4 位 */
void DM_Motor_ParseFeedback(uint16_t std_id, uint8_t *data)
{
    uint8_t id;
    uint16_t position, speed, torque;
    DM_Motor_Ctx_t *c;

    (void)std_id;

    id = data[0] & 0x0FU;
    c = DM_Motor_Find(id);
    if (c == NULL)
    {
        return; /* 不是本板管理的电机 */
    }

    /* 寄存器应答帧: [CANID_L, CANID_H, 0x33/0x55/0xAA, RID, 数据...], 不是状态反馈 */
    if (data[0] == id && data[1] == 0x00U &&
        (data[2] == DM_REG_READ || data[2] == DM_REG_WRITE || data[2] == DM_REG_SAVE))
    {
        if (data[2] != DM_REG_SAVE)
        {
            if (data[3] == DM_REG_CTRL_MODE)
            {
                c->m.ctrl_mode_read = (uint32_t)data[4] | ((uint32_t)data[5] << 8) |
                                      ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 24);
            }
            else if (data[3] == DM_REG_PMAX || data[3] == DM_REG_VMAX || data[3] == DM_REG_TMAX)
            {
                float val;
                memcpy(&val, &data[4], sizeof(val));
                if (data[3] == DM_REG_PMAX)
                {
                    c->m.pmax_read = val;
                    if (val > 1.0f && val <= 1000.0f)
                    {
                        c->p_max = val;
                    }
                }
                else if (data[3] == DM_REG_VMAX)
                {
                    c->m.vmax_read = val;
                    if (val > 1.0f && val <= 200.0f)
                    {
                        c->v_max = val;
                    }
                }
                else
                {
                    c->m.tmax_read = val;
                    if (val > 0.5f && val <= 200.0f)
                    {
                        c->t_max = val;
                    }
                }
            }
        }
        return;
    }

    position = ((uint16_t)data[1] << 8) | data[2];
    speed = ((uint16_t)data[3] << 4) | (data[4] >> 4);
    torque = ((uint16_t)(data[4] & 0x0F) << 8) | data[5];

    c->m.state = data[0] >> 4;
    c->m.position = DM_Motor_UintToFloat(position, -c->p_max, c->p_max, 16);
    c->m.speed = DM_Motor_UintToFloat(speed, -c->v_max, c->v_max, 12);
    c->m.torque = DM_Motor_UintToFloat(torque, -c->t_max, c->t_max, 12);
    c->m.mos_temperature = data[6];
    c->m.coil_temperature = data[7];
    c->m.rx_tick = HAL_GetTick();
}

/* 寄存器读写: 0x7FF, 只写 RAM, 断电恢复 */
void DM_Motor_WriteReg(uint8_t id, uint8_t rid, uint32_t value)
{
    uint8_t data[8];

    if (!DM_Motor_CheckID(id))
    {
        return;
    }
    data[0] = id;
    data[1] = 0x00U;
    data[2] = DM_REG_WRITE;
    data[3] = rid;
    data[4] = (uint8_t)(value);
    data[5] = (uint8_t)(value >> 8);
    data[6] = (uint8_t)(value >> 16);
    data[7] = (uint8_t)(value >> 24);
    DM_Motor_SendRaw(DM_REG_CMD_ID, data, 8U);
}

void DM_Motor_ReadReg(uint8_t id, uint8_t rid)
{
    uint8_t data[8] = {0};

    if (!DM_Motor_CheckID(id))
    {
        return;
    }
    data[0] = id;
    data[1] = 0x00U;
    data[2] = DM_REG_READ;
    data[3] = rid;
    DM_Motor_SendRaw(DM_REG_CMD_ID, data, 8U);
}

/* 是否收到了 since 之后的反馈 */
static uint8_t DM_Motor_FeedbackAfter(const DM_Motor_Ctx_t *c, uint32_t since)
{
    uint32_t rx = c->m.rx_tick;
    return ((rx != 0U) && ((int32_t)(rx - since) >= 0)) ? 1U : 0U;
}

/* 切换上电状态, 并把计时起点设为现在 */
static void DM_Motor_PwrGoto(DM_Motor_Ctx_t *c, DM_Motor_PowerState_t s)
{
    c->m.power_state = s;
    c->pwr_tick = HAL_GetTick();
}

/* =====================================================================
 *                 上电检测 + 自动使能 (非阻塞状态机, 每台电机一份)
 * =====================================================================
 *   PROBE  每 100ms 发探测帧(失能帧, 安全), 等反馈
 *     |    收到反馈
 *     v
 *   CLEAR  发清错 0xFB, 等 50ms; 写 CTRL_MODE = 1 (MIT)
 *     v
 *   ZERO   (仅该电机第一次上电)设零 0xFE, 等 50ms 让电机保存
 *     v
 *   ENABLE 读回 CTRL_MODE/PMAX/VMAX/TMAX, 发使能 0xFC, 50ms 后检查 state == 1
 *     |    不是 -> 再清错+使能, 最多重试 5 次; 还不行 -> 回 PROBE
 *     v
 *   RUN    正常运行; 300ms 没反馈判掉线 -> 回 PROBE
 * ===================================================================== */
static void DM_Motor_PowerManager(DM_Motor_Ctx_t *c)
{
    uint8_t id = c->m.id;
    uint32_t now = HAL_GetTick();
    uint32_t dt = now - c->pwr_tick;

    switch (c->m.power_state)
    {
    /* ---- 0. 等电机上电 ---- */
    case DM_Motor_PWR_PROBE:
        if (DM_Motor_FeedbackAfter(c, c->probe_since))
        {
            /* 收到反馈 = 已上电; 清错 (ID 和 0x200+ID 都发, 兼容上一版原生速度模式) */
            uint8_t clr[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};
            DM_Motor_SendRaw(id, clr, 8U);
            DM_Motor_SendRaw((uint16_t)(id + DM_SPEEDMODE_ID_OFF), clr, 8U);
            DM_Motor_PwrGoto(c, DM_Motor_PWR_CLEAR);
        }
        else if (dt >= DM_PROBE_PERIOD_MS)
        {
            uint8_t probe[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
            DM_Motor_SendRaw(id, probe, 8U);
            DM_Motor_SendRaw((uint16_t)(id + DM_SPEEDMODE_ID_OFF), probe, 8U);
            c->pwr_tick = now; /* 只重置计时, 不换状态 */
        }
        break;

    /* ---- 1. 已清错, 等 50ms 后设零点(只有第一次上电才设) ---- */
    case DM_Motor_PWR_CLEAR:
        if (dt >= DM_STEP_DELAY_MS)
        {
            DM_Motor_WriteReg(id, DM_REG_CTRL_MODE, DM_CTRL_MODE_MIT);
            if (DM_SET_ZERO_ON_BOOT && c->zero_done == 0U)
            {
                DM_Motor_SetZeroPosition(id);
                c->zero_done = 1U;
            }
            DM_Motor_PwrGoto(c, DM_Motor_PWR_ZERO);
        }
        break;

    /* ---- 2. 等 50ms 让电机保存零点, 然后发使能 ---- */
    case DM_Motor_PWR_ZERO:
        if (dt >= DM_STEP_DELAY_MS)
        {
            DM_Motor_ReadReg(id, DM_REG_CTRL_MODE);
            DM_Motor_ReadReg(id, DM_REG_PMAX);
            DM_Motor_ReadReg(id, DM_REG_VMAX);
            DM_Motor_ReadReg(id, DM_REG_TMAX);
            DM_Motor_Enable(id);
            c->enable_retry = 0U;
            DM_Motor_PwrGoto(c, DM_Motor_PWR_ENABLE);
        }
        break;

    /* ---- 3. 已发使能, 50ms 后确认是否真的使能了 ---- */
    case DM_Motor_PWR_ENABLE:
        if (dt >= DM_STEP_DELAY_MS)
        {
            if (DM_Motor_FeedbackAfter(c, c->pwr_tick) && c->m.state == DM_STATE_ENABLED)
            {
                /* 使能成功: 角度模式下先锁在当前位置, 不跳回旧目标角 */
                if (c->m.ctrl_mode == DM_Motor_MODE_MIT)
                {
                    c->target_angle = c->m.position / DM_DEG_TO_RAD;
                    c->angle_cmd = c->target_angle;
                }
                c->speed_reset = 1U;
                DM_Motor_PwrGoto(c, DM_Motor_PWR_RUN);
            }
            else if (++c->enable_retry <= DM_ENABLE_RETRY_MAX)
            {
                DM_Motor_ClearErr(id);
                DM_Motor_Enable(id);
                c->pwr_tick = now;
            }
            else
            {
                c->probe_since = now;
                DM_Motor_PwrGoto(c, DM_Motor_PWR_PROBE);
            }
        }
        break;

    /* ---- 4. 正常运行: 只负责监视掉线, 控制帧由 DM_Motor_ControlStep() 发 ---- */
    case DM_Motor_PWR_RUN:
    default:
        if ((int32_t)(now - c->m.rx_tick) >= (int32_t)DM_OFFLINE_MS)
        {
            c->speed_reset = 1U;
            c->probe_since = now;
            DM_Motor_PwrGoto(c, DM_Motor_PWR_PROBE);
        }
        break;
    }
}

/* 速度模式一个控制周期: 斜坡 + PI, 用 MIT 帧发出去。
   kp=0 去掉位置环, kd 就是速度环的 P; 主控积分成力矩通过 t_ff 下发, 就是速度环的 I。 */
/* 速度模式实际追的目标: 用户目标按 spd_limit 和 v_max 限幅后的值 */
static float DM_Motor_SpeedTarget(const DM_Motor_Ctx_t *c)
{
    float limit = (c->par->spd_limit < c->v_max) ? c->par->spd_limit : c->v_max;
    return DM_Motor_Clamp(c->target_speed, -limit, limit);
}

static void DM_Motor_SpeedStep(DM_Motor_Ctx_t *c)
{
    const float dt = DM_CONTROL_PERIOD * 0.001f;
    const DM_MotorParam_t *par = c->par;
    const float max_step = par->spd_acc * dt;
    float limit = (par->spd_limit < c->v_max) ? par->spd_limit : c->v_max;
    float target = DM_Motor_SpeedTarget(c);

    /* 刚进速度模式 / 刚重新上线: 斜坡从当前实际速度起步, 积分清零 */
    if (c->speed_reset != 0U)
    {
        c->speed_ramp = DM_Motor_Clamp(c->m.speed, -limit, limit);
        c->speed_integral = 0.0f;
        c->speed_reset = 0U;
    }

    /* 1. 斜坡 */
    c->speed_ramp += DM_Motor_Clamp(target - c->speed_ramp, -max_step, max_step);

    /* 2. 积分: 目标为 0 且已减速完时清掉积分 */
    if (target == 0.0f && fabsf(c->speed_ramp) < 1e-3f)
    {
        c->speed_integral = 0.0f;
    }
    else
    {
        c->speed_integral += par->spd_ki * (c->speed_ramp - c->m.speed) * dt;
        c->speed_integral = DM_Motor_Clamp(c->speed_integral, -par->spd_i_max, par->spd_i_max);
    }

    /* 3. 发 MIT 帧: p_des = 0 (kp=0 时不起作用), v_des = 斜坡速度, t_ff = 积分力矩 */
    DM_Motor_SetMIT(c->m.id, 0.0f, c->speed_ramp, 0.0f, par->spd_kd, c->speed_integral);
}

/* 角度模式一个控制周期: 下发角度以 angle_spd(没给就用 pos_spd) 斜坡追目标角。
   直接发目标角的话, 90 度误差 * kp 一下子就是满力矩, 会猛地甩过去;
   走斜坡后误差一直很小, 力矩只用来跟随, 动作柔和, 到位后锁住的刚度不变。 */
static void DM_Motor_PosStep(DM_Motor_Ctx_t *c)
{
    const float dt = DM_CONTROL_PERIOD * 0.001f;
    float spd = (c->angle_spd > 0.0f) ? c->angle_spd : c->par->pos_spd;
    spd = DM_Motor_Clamp(spd, 0.0f, c->v_max); /* 不超过 MIT 速度量程 */
    const float max_step_deg = spd * dt / DM_DEG_TO_RAD;
    float step = DM_Motor_Clamp(c->target_angle - c->angle_cmd, -max_step_deg, max_step_deg);

    c->angle_cmd += step;
    /* v_des 给斜坡速度, kd 就不会在运动中"拖后腿" */
    DM_Motor_SetMIT(c->m.id,
                    c->angle_cmd * DM_DEG_TO_RAD,
                    step * DM_DEG_TO_RAD / dt,
                    c->par->pos_kp,
                    c->par->pos_kd,
                    DM_POSITION_TORQUE);
}

/* 到位判定, 每个控制周期调一次。两种模式通用:
 *   角度模式: 斜坡已走到目标角 + |实际角 - 目标角| < reach_tol_deg + |转速| < reach_speed
 *   速度模式: 斜坡已到目标速度 + |实际速度 - 目标速度| < reach_spd_tol
 * 条件要连续满足 DM_REACH_HOLD_MS 才算到位; 不在 RUN 状态一律不到位。 */
static void DM_Motor_ReachUpdate(DM_Motor_Ctx_t *c)
{
    uint8_t ok;

    if (c->m.power_state != DM_Motor_PWR_RUN)
    {
        ok = 0U;
    }
    else if (c->m.ctrl_mode == DM_Motor_MODE_SPEED)
    {
        float target = DM_Motor_SpeedTarget(c);
        ok = (fabsf(c->speed_ramp - target) < 1e-3f) &&
             (fabsf(c->m.speed - target) < c->par->reach_spd_tol);
    }
    else
    {
        ok = (fabsf(c->angle_cmd - c->target_angle) < 1e-3f) &&
             (fabsf(c->m.position / DM_DEG_TO_RAD - c->target_angle) < c->par->reach_tol_deg) &&
             (fabsf(c->m.speed) < c->par->reach_speed);
    }

    if (!ok)
    {
        c->reach_ms = 0U;
    }
    else if (c->reach_ms < DM_REACH_HOLD_MS)
    {
        c->reach_ms += DM_CONTROL_PERIOD;
    }
}

/* 每 10ms 给所有在线电机发一帧控制命令 */
static void DM_Motor_ControlStep(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t i;

    if (now - dm_ctrl_tick < DM_CONTROL_PERIOD)
    {
        return;
    }

    /* 隔了很久才被调用(主循环卡住过), 速度环全部重新初始化 */
    if (now - dm_ctrl_tick > 5U * DM_CONTROL_PERIOD)
    {
        for (i = 0U; i < dm_count; i++)
        {
            dm_ctx[i].speed_reset = 1U;
        }
    }
    dm_ctrl_tick = now;

    for (i = 0U; i < dm_count; i++)
    {
        DM_Motor_Ctx_t *c = &dm_ctx[i];

        DM_Motor_ReachUpdate(c); /* 用上一周期命令 + 最新反馈判定, 不在 RUN 时清零 */
        if (c->m.power_state != DM_Motor_PWR_RUN)
        {
            continue;
        }

        if (c->m.ctrl_mode == DM_Motor_MODE_SPEED)
        {
            DM_Motor_SpeedStep(c);
        }
        else
        {
            DM_Motor_PosStep(c);
        }
    }
}

/* =====================================================================
 *                     对外接口 (按 ID)
 * ===================================================================== */

/* 主循环每圈调用: 所有电机的上电检测/自动使能 + 控制帧 */
void DM_Motor_Task(void)
{
    uint8_t i;

    for (i = 0U; i < dm_count; i++)
    {
        DM_Motor_PowerManager(&dm_ctx[i]);
    }
    DM_Motor_ControlStep();
}

/* 切换控制模式。两种模式都是 MIT 帧, 不用重新使能 */
void DM_Motor_SetCtrlMode(uint8_t id, DM_Motor_CtrlMode_t mode)
{
    DM_Motor_Ctx_t *c = DM_Motor_Find(id);

    if (c == NULL || c->m.ctrl_mode == mode)
    {
        return;
    }
    if (mode == DM_Motor_MODE_SPEED)
    {
        c->target_speed = 0.0f; /* 切过来先不动 */
        c->speed_reset = 1U;    /* 斜坡从当前实际速度起步 */
    }
    else
    {
        /* 切回角度模式: 目标角设成当前位置, 原地锁住 */
        c->target_angle = c->m.position / DM_DEG_TO_RAD;
        c->angle_cmd = c->target_angle;
    }
    c->m.ctrl_mode = mode;
    c->reach_ms = 0U;
}

DM_Motor_CtrlMode_t DM_Motor_GetCtrlMode(uint8_t id)
{
    DM_Motor_Ctx_t *c = DM_Motor_Find(id);

    return (c != NULL) ? c->m.ctrl_mode : DM_Motor_MODE_MIT;
}

/* 角度模式: 转到 deg 度(相对该电机上电零点)并锁住; 参数按登记表里的型号 */
void DM_Motor_SetAngle(uint8_t id, float deg, float rad_s)
{
    DM_Motor_Ctx_t *c = DM_Motor_FindCtrl(id);

    if (c == NULL)
    {
        return;
    }
    DM_Motor_SetCtrlMode(id, DM_Motor_MODE_MIT);
    /* 速度随时可改, 转动途中改也会立刻按新速度走; 负数取绝对值, 0 = 用参数表 pos_spd */
    c->angle_spd = fabsf(rad_s);
    if (c->target_angle != deg)
    {
        c->target_angle = deg;
        c->reach_ms = 0U; /* 新目标: 重新判定到位; 目标没变(每圈重复调用)不清 */
    }
}

/* 速度模式: 以 rad_s 转(输出轴, 负数反转, 0 = 减速停); 参数按登记表里的型号 */
void DM_Motor_SetSpeed(uint8_t id, float rad_s)
{
    DM_Motor_Ctx_t *c = DM_Motor_FindCtrl(id);

    if (c == NULL)
    {
        return;
    }
    DM_Motor_SetCtrlMode(id, DM_Motor_MODE_SPEED);
    if (c->target_speed != rad_s)
    {
        c->target_speed = rad_s;
        c->reach_ms = 0U;
    }
}

/* 停住并锁在当前位置 */
void DM_Motor_Hold(uint8_t id)
{
    DM_Motor_Ctx_t *c = DM_Motor_FindCtrl(id);

    if (c == NULL)
    {
        return;
    }
    DM_Motor_SetCtrlMode(id, DM_Motor_MODE_MIT);
    c->target_angle = c->m.position / DM_DEG_TO_RAD;
    c->angle_cmd = c->target_angle;
}

/* 当前角度 (度) */
float DM_Motor_GetAngle(uint8_t id)
{
    DM_Motor_Ctx_t *c = DM_Motor_Find(id);

    return (c != NULL) ? (c->m.position / DM_DEG_TO_RAD) : 0.0f;
}

/* 当前转速 (rad/s) */
float DM_Motor_GetSpeed(uint8_t id)
{
    DM_Motor_Ctx_t *c = DM_Motor_Find(id);

    return (c != NULL) ? c->m.speed : 0.0f;
}

/* 1 = 该电机已上电且已使能, 可以下发控制帧 */
uint8_t DM_Motor_IsOnline(uint8_t id)
{
    DM_Motor_Ctx_t *c = DM_Motor_Find(id);

    return (c != NULL && c->m.power_state == DM_Motor_PWR_RUN) ? 1U : 0U;
}

/* 是否到位(角度/速度模式通用, 判定见 DM_Motor_ReachUpdate)。
   SetAngle/SetSpeed 换了新目标或切了模式会立刻变回 0, 不会误用上一个目标的结果。 */
uint8_t DM_Motor_IsReached(uint8_t id)
{
    const DM_Motor_Ctx_t *c = DM_Motor_Find(id);

    return (c != NULL && c->reach_ms >= DM_REACH_HOLD_MS) ? 1U : 0U;
}

/* 登记的型号; ID 不存在返回 0 */
DM_Motor_Type_t DM_Motor_GetType(uint8_t id)
{
    DM_Motor_Ctx_t *c = DM_Motor_Find(id);

    return (c != NULL) ? c->m.type : (DM_Motor_Type_t)0;

}

DM_Motor_PowerState_t DM_Motor_GetPowerState(uint8_t id)
{
    DM_Motor_Ctx_t *c = DM_Motor_Find(id);

    return (c != NULL) ? c->m.power_state : DM_Motor_PWR_PROBE;
}

const DM_Motor_t *DM_Motor_GetMotor(uint8_t id)
{
    DM_Motor_Ctx_t *c = DM_Motor_Find(id);

    return (c != NULL) ? &c->m : NULL;
}
