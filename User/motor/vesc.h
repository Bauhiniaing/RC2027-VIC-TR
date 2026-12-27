#ifndef VESC_H
#define VESC_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "bsp_fdcan.h"

/* VESC 所在总线，统一经 bsp_fdcan_send_ext() 发送（计入 tx_cnt / tx_fail_cnt）。
 * 注意：只在 1ms 中断（app_1ms_tick）里调用发送接口，不要和主循环同时发，避免抢 TX FIFO。 */
#ifndef VESC_FDCAN
#define VESC_FDCAN (&hfdcan2)
#endif

/* ---------------- 本板挂的 VESC 控制器 ----------------
 * 下标 0~3 对应 vesc.c 里的 ID 表 {31, 32, 33, 34}，顺序可以按电机位置调整。
 * 每个 VESC Tool 里的 Controller ID 必须和表中一致，且互不相同。 */
typedef enum {
	VESC_U10_1 = 0,  /**< Controller ID 31 */
	VESC_U10_2,      /**< Controller ID 32 */
	VESC_U10_3,      /**< Controller ID 33 */
	VESC_U10_4,      /**< Controller ID 34 */
	VESC_NUM
} vesc_idx_t;
/* 发送周期（1ms 中断里的计数，5 = 200Hz） */
#ifndef VESC_SEND_DIV_MS
#define VESC_SEND_DIV_MS    5
#endif
/* 极对数：只用于 ERPM <-> 机械 rpm 换算，协议本身发的是 ERPM。
 * 机械 rpm = ERPM / 极对数；VESC Tool 里的 Motor Poles 是极数 = 极对数的 2 倍。 */
#ifndef VESC_POLE_PAIRS
#define VESC_POLE_PAIRS     42.0f
#endif
/* 上电延时：vesc_update 开始跑后前这么多 ms 只发 0，等 VESC 自己启动完 */
#ifndef VESC_START_DELAY_MS
#define VESC_START_DELAY_MS 2000U
#endif
/* 速度斜坡：实际发出的 ERPM 每秒最多变化这么多（加速、减速都限） */
#ifndef VESC_ERPM_RAMP
#define VESC_ERPM_RAMP      10000.0f
#endif

/* ---------------- 限幅（软件二次保护，VESC Tool 里的限流仍然是第一道） ----------------
 * 可以在包含本头文件之前 #define 覆盖。数值按电机/电调实际规格调整。 */
#ifndef VESC_DUTY_MAX
#define VESC_DUTY_MAX           0.95f    /**< 占空比 |duty| 上限 */
#endif
#ifndef VESC_CURRENT_MAX
#define VESC_CURRENT_MAX        30.0f    /**< 相电流 |I| 上限，A */
#endif
#ifndef VESC_BRAKE_CURRENT_MAX
#define VESC_BRAKE_CURRENT_MAX  30.0f    /**< 刹车/手刹电流上限，A（只取正值） */
#endif
#ifndef VESC_ERPM_MAX
#define VESC_ERPM_MAX           50000.0f /**< 电转速 |ERPM| 上限（42 对极约 1190 机械 rpm） */
#endif
#ifndef VESC_OFF_DELAY_MAX
#define VESC_OFF_DELAY_MAX      30.0f    /**< off_delay 上限，s（协议 int16/1000，最大约 32.7s） */
#endif

typedef enum {
	CAN_PACKET_SET_DUTY = 0,
	CAN_PACKET_SET_CURRENT = 1,
	CAN_PACKET_SET_CURRENT_BRAKE = 2,
	CAN_PACKET_SET_RPM = 3,
	CAN_PACKET_SET_POS = 4,
	CAN_PACKET_SET_CURRENT_REL = 10,
	CAN_PACKET_SET_CURRENT_BRAKE_REL = 11,
	CAN_PACKET_SET_CURRENT_HANDBRAKE = 12,
	CAN_PACKET_SET_CURRENT_HANDBRAKE_REL = 13,
} CAN_PACKET_ID;

/* 目标转速（ERPM）：主循环里调用，中断里按周期发送。idx = VESC_U10_1 ~ VESC_U10_4 */
void vesc_set_erpm(uint8_t idx, float erpm);
/* 目标转速（电机轴机械 rpm）：内部乘 VESC_POLE_PAIRS 换成 ERPM */
void vesc_set_shaft_rpm(uint8_t idx, float rpm);
/* 四台一起设同一个目标（四轮直行/统一测试用） */
void vesc_set_erpm_all(float erpm);
/* 1ms 中断里调用：每 VESC_SEND_DIV_MS 次给每台各发一帧速度指令 */
void vesc_update(void);
/* 上电调用一次：挂接 VESC 状态帧接收回调（反馈 ERPM） */
void vesc_init(void);
/* 读某台 VESC 最近一次的 ERPM 反馈；从没收到或超时（100 ms）返回 false */
bool vesc_get_erpm(uint8_t idx, float *erpm);
/* 斜坡后实际发给某台 VESC 的 ERPM（调试显示用） */
float vesc_get_out_erpm(uint8_t idx);
/* 某台 VESC 在 CAN 上的 Controller ID（31~34）；idx 越界返回 0 */
uint8_t vesc_ctrl_id(uint8_t idx);

/* VESC CAN 控制发送接口（输入超出范围会被限幅，NaN 按 0 处理） */
void comm_can_set_duty(uint8_t controller_id, float duty);
void comm_can_set_current(uint8_t controller_id, float current);
void comm_can_set_current_off_delay(uint8_t controller_id, float current, float off_delay);
void comm_can_set_current_brake(uint8_t controller_id, float current);
void comm_can_set_rpm(uint8_t controller_id, float erpm);
/** 位置模式（需要 VESC 接编码器），单位 °，自动折算到 [0, 360) */
void comm_can_set_pos(uint8_t controller_id, float pos_deg);
void comm_can_set_current_rel(uint8_t controller_id, float current_rel);
void comm_can_set_current_rel_off_delay(uint8_t controller_id, float current_rel, float off_delay);
void comm_can_set_current_brake_rel(uint8_t controller_id, float current_rel);
void comm_can_set_handbrake(uint8_t controller_id, float current);
void comm_can_set_handbrake_rel(uint8_t controller_id, float current_rel);

#ifdef __cplusplus
}
#endif

#endif /* VESC_H */
