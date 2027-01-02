#ifndef __ARM_H
#define __ARM_H

/* =====================================================================
 *   机械臂: 8010(ID0, 肩) + 4340(ID1, 肘) 平面二连杆解算, 大臂长度由 2006 齿条伸缩可变, 4310(ID2, 末端) 固定动作
 * =====================================================================
 *
 * 【第一次使用: 标定】(arm.c 顶部 ARM_CALIBRATED = 0 时只打印、不动作)
 *   1. 齿条完全缩回, 量 L1(缩回时)/L2, 填 ARM_L1_MIN_MM / ARM_L2_MM; 填 ARM_EXT_MM_PER_DEG / ARM_EXT_MAX_MM。
 *      ⚠ 每次上电齿条都必须完全缩回 (2006 零点 = 上电位置)。
 *   2. 臂放到参考姿态(靠位), 上电, 串口里看 [ARM-CAL] 行:
 *        rotor = 8010 转子原始角 -> 填 ARM_J1_REF_ROTOR
 *        m2    = 4340 读数       -> 填 ARM_J2_REF_MOTOR
 *   3. 量参考姿态下大臂与水平线夹角 -> ARM_J1_REF_DEG; 小臂相对大臂夹角 -> ARM_J2_REF_DEG。
 *   4. 手推大臂往上抬, 看 m1 是变大还是变小 -> ARM_J1_DIR; 4340 同理 -> ARM_J2_DIR;
 *      伸出齿条看 ext 是否变大, 变小就把 ARM_EXT_DIR 改 -1。
 *   5. ARM_CALIBRATED 改 1。上电后先核对屏幕/串口里的 x y 与尺子量的是否一致, 再让它动。
 *   ⚠ 拆装过电机与臂的连接就要重新标定。
 *
 * 【调用】
 *   app_init(): arm_init();          (在 unitree_init() 之后)
 *   主循环:     arm_poll();          (内部 10ms 一次)
 *   arm_move_to(x, y)                末端直线走到 (x, y) mm
 *   arm_move_joint(q1, q2)           走到关节角(度), 示教复现用; 路径同样是直线
 *   arm_jog(vx, vy)                  摇杆点动, mm/s, 要持续调用, (0,0) = 停 (内部有加速度平滑)
 *   arm_jog_joint(vq1, vq2)          关节点动 度/秒 (正 = 关节角增大), 直接驱动 q1/q2, 不走逆解,
 *                                    要持续调用, (0,0) = 停 (内部有加速度平滑); 和 arm_jog 谁先给非零谁接管
 *   arm_set_ext(mm)                  大臂伸出到 mm (0 = 缩回), 末端点保持不动, 关节角自动跟随
 *   arm_jog_ext(v)                   伸缩点动 mm/s, 要持续调用, 0 = 停 (纯伸缩: 关节角不动, 末端跟着伸/缩)
 *   arm_move_pose(q1, q2, ext)       关节角 + 伸缩量一起走 (示教点位格式)
 *   arm_tool(deg)                    4310 转到 deg(电机读数, 度)
 *   arm_jog_tool(v)                  4310 点动 度/秒 (正 = 向上), 要持续调用, 0 = 停
 *
 * 【上电保护】8010 离参考姿态超过 ARM_BOOT_TOL_DEG -> FAULT, 不动作(多半算错了圈)。
 *            任一电机掉线超过 ARM_OFFLINE_MS -> FAULT, 要重新上电(8010 单独断电会丢圈数)。
 * ===================================================================== */

#include <stdint.h>

typedef enum {
    ARM_UNCAL = 0,   /* 没标定: 只打印标定数据 */
    ARM_WAIT,        /* 等电机上线 */
    ARM_READY,       /* 正常 */
    ARM_FAULT,
} arm_state_t;

typedef enum {
    ARM_FAULT_NONE = 0,
    ARM_FAULT_BOOT_POSE,   /* 上电时 8010 不在参考姿态附近, 或 2006 读数不在 0 附近 */
    ARM_FAULT_OFFLINE,     /* 运行中电机掉线 */
    ARM_FAULT_POSE_LIMIT,  /* 上电时关节已超软限位 */
} arm_fault_t;

void arm_init(void);
void arm_poll(void);

int  arm_move_to(float x_mm, float y_mm);         /* 0 = 接受; -1 = 够不着或超限位; -2 = 没就绪 */
int  arm_move_joint(float q1_deg, float q2_deg);  /* 同上 */
void arm_jog(float vx_mm_s, float vy_mm_s);
void arm_jog_joint(float vq1_deg_s, float vq2_deg_s);
void arm_tool(float deg);
void arm_jog_tool(float v_deg_s);

arm_state_t arm_state(void);
arm_fault_t arm_fault(void);
const char *arm_state_name(void);
uint8_t arm_is_done(void);                        /* 1 = 路径走完且两个电机都到位 */

/* 实测值(编码器换算): 关节角 度, 末端 mm; 没上线时返回 -1 */
int arm_get_joint(float *q1_deg, float *q2_deg);
int arm_get_pos(float *x_mm, float *y_mm);
int arm_get_ext(float *mm);                       /* 实测伸缩量 mm; 2006 离线返回 -1 */

int  arm_set_ext(float mm);                       /* 0 = 接受; -1 = 超范围或伸缩后够不着; -2 = 没就绪 */
int  arm_move_pose(float q1_deg, float q2_deg, float ext_mm);
void arm_jog_ext(float v_mm_s);

void arm_print(void);   /* 打印一行状态; 没标定时打印标定数据 */
void arm_teach(void);   /* 打印一行可以直接复制进点位表的 { q1, q2 } */

#endif
