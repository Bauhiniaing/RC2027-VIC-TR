/**
 * @file    swerve_hw_adapter.h
 * @brief   舵轮硬件适配：把 3508（舵向）和 U10/VESC（驱动）接到 swerve_chassis 上。
 *
 *  swerve_chassis / swerve_kinematics 本身不依赖硬件；这一层是唯一知道
 *  电机、CAN、HAL、遥控器、陀螺仪的地方。换电机只改 swerve_hw_adapter.c 里的映射和换算。
 *
 *  ---- 单轮模式（只有一个舵轮时） ----
 *  SWERVE_REAL_MASK 里没置位的轮子是「虚拟轮」：设多少角度/速度就读回多少，永远在线。
 *  底盘照常进入 READY，真实那个轮子收到的指令和装上整车后完全一样。
 *  整车装好后把 SWERVE_REAL_MASK 改成 0x0F，补全 .c 里的电机映射即可。
 *
 *  ---- 遥控器（ELRS） ----
 *    SW1 拨到 SWERVE_RC_SW1_ON 档 = 遥控接管；其他档 / 失控 = 刹停
 *    SW2：0 = 车体系 ROBOT   1 = 场地系 FIELD（需陀螺仪）   2 = 锁 0° 走直线 LOCK_X
 *    左摇杆 前/后 = vx，左/右 = vy；右摇杆 左/右 = 旋转（左推 = 逆时针）
 *    按键 1 = 把当前车头方向设为场地系 0°（FIELD 模式用）
 *
 *  使用：
 *    1. 填下面标 TODO 的参数
 *    2. app_init 里（bsp_fdcan_init、dji_motor_init、motor_ctrl_init 之后）
 *         SwerveAdapter_Init(&chassis);
 *    3. 1 kHz（app_1ms_tick）里，舵向回正完成后调用 Swerve_Update(&chassis)
 */
#ifndef SWERVE_HW_ADAPTER_H
#define SWERVE_HW_ADAPTER_H

#include <stdbool.h>
#include "swerve_chassis.h"

/* ---- 哪些轮位是真实的（bit i = 轮位 i）。轮位：0 左前、1 右前、2 右后、3 左后 ----
 * 现在只有一个舵轮，装在右前 → 只置 bit1。整车装好改成 0x0F */
#define SWERVE_REAL_MASK        (1u << 1)
/* LCD 上显示哪个轮子的目标/实际舵角 */
#define SWERVE_LCD_WHEEL        1

/* ---- TODO：实测后填写 ---- */
#define SWERVE_WHEEL_RADIUS_M   0.05f    /* 轮子半径 m（轮缘到轴心） */
#define SWERVE_DRIVE_GEAR       1.0f     /* 驱动减速比：电机转 / 轮转。直驱填 1 */
#define SWERVE_WHEELBASE_M      0.50f    /* 前后轮距 m（整车出来后改） */
#define SWERVE_TRACK_M          0.50f    /* 左右轮距 m（整车出来后改） */
#define SWERVE_STEER_MAX_RPM    60.0f    /* 舵向转动限速，输出轴 rpm（60 = 360°/s） */
#define SWERVE_STEER_ACCEL      200.0f   /* 舵向加速度上限，输出轴 rpm/s。
                                            转 90° 用时：600→0.33s  200→0.55s  100→0.77s  50→1.1s
                                            嫌转向快/硬就调小，嫌跟不上摇杆就调大 */

/* ---- 速度上限（先小后大，确认方向都对再加） ---- */
#define SWERVE_MAX_V_MPS        0.3f     /* 摇杆推满时的平移速度 m/s */
#define SWERVE_MAX_W_RADPS      1.0f     /* 摇杆推满时的旋转速度 rad/s（≈57°/s） */
#define SWERVE_MAX_ACCEL        3.0f     /* 平移加速度上限 m/s²，实际会再被 VESC 斜坡限制，见 .c */

/* ---- 驱动是否依赖 VESC 状态帧反馈 ----
 * 1：要求 VESC Tool 里打开 CAN Status 1（≥50Hz）。收不到反馈 = 驱动掉线，底盘停在 INIT 不动。
 * 0：不看反馈。驱动永远视为在线，实际轮速按「发出去的指令」算。
 *    适合还没打开状态帧时先开起来；代价是 U10 断线检测不到、里程计不准。 */
#define SWERVE_DRIVE_USE_FB     1

/* ---- 遥控器 ---- */
#define SWERVE_RC_SW1_ON        2        /* SW1 在这一档才接管（2 = 拨到 PC0 一侧） */
#define SWERVE_RC_ZERO_YAW_BTN  1        /* 按这个键把当前朝向设为场地系 0° */

/* ---- 陀螺仪偏航方向：逆时针转车时 imu_yaw_deg() 变大填 +1，变小填 -1 ---- */
#define SWERVE_IMU_YAW_SIGN     (+1.0f)

/**
 * @brief  初始化舵轮底盘（内部完成：VESC 反馈接收、DWT 时基、硬件接口、Swerve_Init）
 * @return Swerve_Init 的结果：false 表示参数或接口有问题
 */
bool SwerveAdapter_Init(SwerveChassis *chassis);

/**
 * @brief  底盘开始接管舵向前调用一次（舵向回正完成后，第一次 Swerve_Update 之前）。
 *         把真实舵向电机的轨迹规划换成转向用的 SWERVE_STEER_ACCEL（回正时用的是 STEER_HOME_ACCEL）。
 *         可以在 1ms 中断里调用。
 */
void SwerveAdapter_Start(void);

/**
 * @brief  一句话说明底盘现在为什么不动（LCD 显示用，主循环里调用）
 * @param  started 底盘是否已经开始运行（舵向回正完成）
 * @param  buf     输出文字，建议 ≥ 20 字节
 * @return 0 = 正在遥控运行   1 = 等待中（还没就绪 / 没接管）   2 = 出错
 */
int SwerveAdapter_Diag(const SwerveChassis *chassis, bool started, char *buf, int n);

#endif /* SWERVE_HW_ADAPTER_H */
