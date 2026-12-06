#ifndef __DM_Motor_H
#define __DM_Motor_H

#include "main.h"
#include "bsp_fdcan.h"

/* =====================================================================
 *        达妙电机驱动 DM-J4310 / DM-J4340 (FDCAN3, MIT 帧, 多电机)
 * =====================================================================
 *
 * 【型号】
 *   每台电机在 DM_Motor_AllInit() 的表里登记 {ID, 型号}, 驱动按型号选参数
 *   (MIT 量程、位置环/速度环增益、到位判定)。
 *     DM_J4310 = 1      DM_J4340 = 2
 *   上电时还会从电机读回 PMAX/VMAX/TMAX 寄存器覆盖量程, 保证与电机一致。
 *
 * 【控制接口】 只传 ID, 型号和参数由登记表决定(型号只在表里写一次)。
 *     DM_Motor_SetSpeed(1, 1.0f);    1 号以 1 rad/s 转
 *     DM_Motor_SetAngle(2, 90.0f, 2.0f); 2 号以 2 rad/s 转到 90 度并锁住 (速度给 0 = 用参数表 pos_spd)
 *     DM_Motor_Hold(1);              1 号锁在当前位置
 *   传了没登记的 ID: 这次调用无效, DM_Motor_UnknownIdCnt++ (用来查 ID 写错)。
 *
 *   主循环每圈调用一次(必须): DM_Motor_Task();
 *
 *   读状态(不需要型号):
 *     DM_Motor_GetAngle(id)  当前角度(度)    DM_Motor_GetSpeed(id) 当前转速(rad/s)
 *     DM_Motor_IsOnline(id)  1 = 已上电且已使能
 *     DM_Motor_IsReached(id) 是否到位: 角度模式=到目标角且停稳, 速度模式=到目标转速
 *     DM_Motor_GetType(id)   登记的型号
 *     DM_Motor_GetMotor(id)  整个状态结构体, 只读(调试用)
 *
 *   SetAngle / SetSpeed 会自动切换模式, 不用重新使能, 10ms 内生效。
 *
 * 【单位】 角度: 度     速度: rad/s (输出轴)    rpm = rad/s * 9.55
 *
 * 【注意】
 *   - 同一条 CAN 总线上 ID 必须唯一(1~15), 4310 和 4340 不能用同一个 ID。
 *   - 反馈靠帧 D[0] 低 4 位识别电机, 反馈 ID 要和电机 ID 一致(达妙默认如此)。
 *   - 没登记的 ID, 所有接口对它无效(读到 0, 不发帧)。
 * ===================================================================== */

#define DM_MOTOR_FDCAN        hfdcan3 /* 达妙电机所在的总线 (F4 上是 CAN1, H7 上是 FDCAN3) */
#define DM_Motor_MAX_MOTORS   8U    /* 最多同时管理的电机数 */
#define DM_Motor_ID_MIN       1U    /* 电机 ID 下限 */
#define DM_Motor_ID_MAX       15U   /* 电机 ID 上限 (反馈帧 D[0] 低 4 位) */

/* ======================== 型号 ======================== */
typedef enum
{
    DM_J4310 = 1,
    DM_J4340 = 2
} DM_Motor_Type_t;

/* 每个型号的一套参数(驱动内部有 J4310 / J4340 两份常量表) */
typedef struct
{
    /* MIT 帧量程(默认值; 上电读到电机寄存器后以读到的为准) */
    float p_max;          /* 位置量程 ±p_max (rad) */
    float v_max;          /* 速度量程 ±v_max (rad/s) */
    float t_max;          /* 力矩量程 ±t_max (N.m) */
    float kp_max;         /* Kp 量程 0~kp_max */
    float kd_max;         /* Kd 量程 0~kd_max */
    /* 角度模式 */
    float pos_kp;         /* 刚度: 力矩 = pos_kp * 角度误差(rad), 越大越"硬" */
    float pos_kd;         /* 阻尼 */
    float pos_spd;        /* 转向目标角时的最大速度 (rad/s): 目标角按这个速度一点点走过去, 不是一步跳到 */
    /* 速度模式(MIT 帧 kp=0, kd 当速度环 P, 主控积分当 I) */
    float spd_kd;         /* 速度环 P */
    float spd_ki;         /* 速度环 I (N.m/rad), 0 = 纯 P */
    float spd_i_max;      /* 积分力矩限幅 (N.m) */
    float spd_acc;        /* 加速度限制 (rad/s^2) */
    float spd_limit;      /* 目标速度限幅 (rad/s), 还会再按 v_max 限 */
    /* 到位判定(两种模式都要误差连续 DM_REACH_HOLD_MS 在范围内才算到位) */
    float reach_tol_deg;  /* 角度模式: 角度误差 (度) */
    float reach_speed;    /* 角度模式: 转速小于它才算停稳 (rad/s) */
    float reach_spd_tol;  /* 速度模式: |实际速度 - 目标速度| 小于它算到速 (rad/s) */
} DM_MotorParam_t;

/* 初始化表的一项: {ID, 型号} */
typedef struct
{
    uint8_t id;
    DM_Motor_Type_t type;
} DM_Motor_Cfg_t;

/* ======================== 模式 ======================== */
typedef enum
{
    DM_Motor_MODE_MIT   = 0,  /* 角度模式(默认) */
    DM_Motor_MODE_SPEED = 1   /* 速度模式 */
} DM_Motor_CtrlMode_t;

/* ---------------- 上电检测 + 自动使能 ----------------
   电机上电后自动 清错 -> 设零点(仅第一次) -> 使能;
   运行中掉电/断线, 重新上电后自动再使能。流程详见 DM_Motor.c 里的说明。 */
typedef enum
{
    DM_Motor_PWR_PROBE = 0,  /* 0: 等电机上电, 每 100ms 发一次失能帧当探测, 收到反馈进入下一步 */
    DM_Motor_PWR_CLEAR,      /* 1: 已发清错, 等 50ms */
    DM_Motor_PWR_ZERO,       /* 2: 已设零点(仅第一次上电), 等 50ms 让电机保存 */
    DM_Motor_PWR_ENABLE,     /* 3: 已发使能, 等反馈确认 state==1; 重试 5 次失败回到 0 */
    DM_Motor_PWR_RUN         /* 4: 已使能, 正常控制; 300ms 没反馈判掉线, 回到 0 */
} DM_Motor_PowerState_t;

/* 单个电机的状态(对外只读; 由驱动内部更新) */
typedef struct
{
    uint8_t id;                     /* 电机 CAN ID */
    DM_Motor_Type_t type;           /* 登记的型号 */
    uint8_t state;                  /* 反馈状态码: 1=使能 0=失能 8~F=故障 */
    float position;                 /* 位置 (rad) */
    float speed;                    /* 速度 (rad/s) */
    float torque;                   /* 力矩 (N.m) */
    uint8_t mos_temperature;
    uint8_t coil_temperature;
    uint32_t rx_tick;               /* 最近一次收到该电机反馈的时刻(ms), 0 表示从没收到过 */
    DM_Motor_PowerState_t power_state;
    DM_Motor_CtrlMode_t ctrl_mode;
    uint32_t ctrl_mode_read;        /* 读回的 CTRL_MODE 寄存器(应为 1), 0xFF = 没读到 */
    float pmax_read;                /* 读回的 PMAX (rad),   0 = 没读到 */
    float vmax_read;                /* 读回的 VMAX (rad/s), 0 = 没读到 */
    float tmax_read;                /* 读回的 TMAX (N.m),   0 = 没读到 */
} DM_Motor_t;

/* ======================== 初始化 / 主循环 ======================== */
void    DM_Motor_Init(const DM_Motor_Cfg_t *cfg, uint8_t count); /* 开机调一次, cfg 为本板所有电机 {ID, 型号} */
void    DM_Motor_AllInit(void);                                 /* 用 DM_Motor.c 里的表初始化所有电机 */
void    DM_Motor_Task(void);                                    /* 主循环每圈调用: 上电管理 + 发控制帧 */
void    DM_Motor_ParseFeedback(uint16_t std_id, uint8_t *data); /* FDCAN3 RX FIFO0 回调里调用(见 bsp_can_dm.c); std_id 未使用 */

/* ======================== 按 ID 控制 (type 必须和登记的一致) ======================== */
void    DM_Motor_SetAngle(uint8_t id, float deg, float rad_s); /* 角度模式: 以 rad_s(输出轴, 0=默认 pos_spd) 转到 deg 度并锁住 */
void    DM_Motor_SetSpeed(uint8_t id, float rad_s);  /* 速度模式: 以 rad_s 转, 0 = 减速停 */
void    DM_Motor_Hold(uint8_t id);                   /* 切角度模式, 锁在当前位置 */

/* ======================== 读状态 ======================== */
float   DM_Motor_GetAngle(uint8_t id);                    /* 当前角度 (度) */
float   DM_Motor_GetSpeed(uint8_t id);                    /* 当前转速 (rad/s) */
uint8_t DM_Motor_IsOnline(uint8_t id);                    /* 1 = 已上电且已使能 */
uint8_t DM_Motor_IsReached(uint8_t id);                   /* 1 = 到位(角度/速度模式通用), 改目标后自动清零 */
DM_Motor_Type_t DM_Motor_GetType(uint8_t id);             /* 登记的型号; ID 不存在返回 0 */

void    DM_Motor_SetCtrlMode(uint8_t id, DM_Motor_CtrlMode_t mode); /* 切换模式, 下个控制周期生效 */
DM_Motor_CtrlMode_t DM_Motor_GetCtrlMode(uint8_t id);
DM_Motor_PowerState_t DM_Motor_GetPowerState(uint8_t id);
const DM_Motor_t *DM_Motor_GetMotor(uint8_t id);      /* 只读; ID 不存在返回 NULL */

/* ======================== 底层接口 (一般不用直接调) ======================== */
extern volatile uint32_t DM_Motor_TxDropCnt;              /* FDCAN3 发送失败次数(正常一直为 0) */
extern volatile uint32_t DM_Motor_UnknownIdCnt;           /* 控制接口传了没登记的 ID 的次数(正常一直为 0) */

void DM_Motor_Send(uint8_t id, uint8_t *data);
void DM_Motor_SetMIT(uint8_t id, float position, float speed,
                   float kp, float kd, float torque);
void DM_Motor_Enable(uint8_t id);
void DM_Motor_Disable(uint8_t id);
void DM_Motor_ClearErr(uint8_t id);
void DM_Motor_SetZeroPosition(uint8_t id);
void DM_Motor_WriteReg(uint8_t id, uint8_t rid, uint32_t value); /* 写电机寄存器(RAM, 断电恢复) */
void DM_Motor_ReadReg(uint8_t id, uint8_t rid);                  /* 读电机寄存器, 应答在 ParseFeedback 里处理 */

#endif /* __DM_Motor_H */
