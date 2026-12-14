/**
 * @file  robstride.h
 * @brief 灵足 RobStride（EL05）丝杠 Z 轴，FDCAN3 私有协议（扩展帧），非阻塞。
 *        从 Oct_race（F4，阻塞版）移植。
 *
 * 【机构】导程 4mm，输出轴:丝杠 = 1:1，行程 60mm。
 *        高位 = 上电参考；低位 = 高位往下 60mm；中位 = 低位往上 35mm（= 高位往下 25mm）。
 *        CSP 位置模式，限速 50 rad/s（约 32 mm/s）。
 *
 * 【上电】⚠ 机构必须停在高位。rs_init() 之后 rs_poll() 自动：
 *        PROBE（每 200ms 读一次 mechPos，等电机应答）→ INIT（停止 → CSP → 限速 → 目标=当前 → 使能）→ READY
 *
 * 【调用】只在主循环里调用（发送和 printf 都不能进中断）：
 *        p1_init(): rs_init();          （bsp_fdcan_init() 之后）
 *        p1_loop(): rs_poll(now);
 *        rs_z_move(RS_Z_LOW)            发目标后立刻返回；运动中可以改目标
 *        rs_z_state() == RS_Z_READY && rs_z_at() == RS_Z_LOW   → 到位
 *
 * 【到位】误差 ≤5° 且 |速度| ≤0.1 rad/s，连续 3 次采样（每 20ms 读位置+速度）。
 * 【故障】7s 没有前进 0.5° / 500ms 收不到应答 / 电机反馈故障位 → FAULT，限速写 0（保持使能）。
 *        排除后把机构放回高位，调 rs_z_reset() 重新初始化。
 */
#ifndef ROBSTRIDE_H
#define ROBSTRIDE_H

#include <stdint.h>

#define RS_FDCAN        (&hfdcan3)
#define RS_MOTOR_ID     0x02U   /* 电机 CAN ID（上位机里看） */
#define RS_HOST_ID      0xFDU   /* 主机 ID */

typedef enum {
    RS_Z_LOW  = 0,
    RS_Z_HIGH = 1,
    RS_Z_MID  = 2,
    RS_Z_NONE = -1,   /* 不在任何一个点 / 未知 */
} rs_z_pos_t;

typedef enum {
    RS_Z_PROBE = 0,   /* 等电机应答 */
    RS_Z_INIT,        /* 正在发初始化帧 */
    RS_Z_READY,       /* 停在某个点 */
    RS_Z_MOVING,
    RS_Z_FAULT,
} rs_z_state_t;

typedef enum {
    RS_FAULT_NONE = 0,
    RS_FAULT_OFFLINE,   /* 500ms 收不到参数应答 */
    RS_FAULT_TX,        /* FDCAN3 发送失败 */
    RS_FAULT_STALL,     /* 7s 没有前进 */
    RS_FAULT_MOTOR,     /* 电机反馈帧里带故障位，见 rs_info()->fb_err */
} rs_fault_t;

typedef struct {
    uint8_t  online;     /* 500ms 内收到过应答 */
    float    pos_rad;    /* 0x7019 mechPos，多圈 */
    float    spd_rad_s;  /* 0x701B mechVel */
    float    temp_c;     /* 类型 2 反馈帧里的温度（没收到为 0） */
    uint8_t  fb_err;     /* 类型 2 反馈帧 bit16~21 故障位 */
    uint8_t  fb_mode;    /* 类型 2 反馈帧 bit22~23：0 复位 1 标定 2 运行 */
    uint32_t rx_cnt;     /* 收到的本电机帧数 */
    uint32_t tx_fail;    /* 发送失败次数 */
} rs_info_t;

void rs_init(void);
void rs_poll(uint32_t now);

int  rs_z_move(rs_z_pos_t p);   /* 0 = 接受；-1 = 参数错；-2 = 没就绪（PROBE/INIT/FAULT） */
void rs_z_reset(void);          /* FAULT 后重新初始化（机构要先放回高位） */

rs_z_state_t rs_z_state(void);
const char  *rs_z_state_name(void);
rs_fault_t   rs_z_fault(void);
const char  *rs_z_fault_name(void);
rs_z_pos_t   rs_z_at(void);       /* READY 时停在哪个点，否则 RS_Z_NONE */
rs_z_pos_t   rs_z_target(void);   /* 最近一次目标，没有为 RS_Z_NONE */
const char  *rs_z_pos_name(rs_z_pos_t p);
int          rs_z_depth_mm(float *mm);   /* 当前位置在高位以下多少 mm；没初始化返回 -1 */
const rs_info_t *rs_info(void);

#endif
