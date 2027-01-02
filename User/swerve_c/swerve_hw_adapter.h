/**
 * @file    swerve_hw_adapter.h
 * @brief   舵轮硬件适配：把 3508（舵向）和 U10/VESC（驱动）接到 swerve_chassis 上。
 *
 *  swerve_chassis / swerve_kinematics 本身不依赖硬件；这一层是唯一知道
 *  电机、CAN、HAL、遥控器、陀螺仪的地方。换电机只改 swerve_hw_adapter.c 里的映射和换算。
 *
 *  ---- 四轮全部上线 ----
 *  组 g = 0~3 一一对应：3508 ID(g+1) 舵向 + VESC Controller ID(31+g) 驱动 + 光电 g
 *  （PE13 / PE9 / PA0 / PA2，见 steer_home.c）。SWERVE_REAL_MASK = 0x0F。
 *  装车角位（见 .c 的 k_wheel_group）：左前=组1(ID2)、右前=组0(ID1)、右后=组2(ID3)、左后=组3(ID4)。
 *
 *  ---- 掉线保护已关闭 ----
 *  hw.steer[].is_online / hw.drive[].is_online 留 NULL（视为始终在线），底盘不会因为某个
 *  电机掉线整体进 FAULT。某一个舵机掉线（回正时 3s 没反馈 → 该路 FAIL）只影响它自己：
 *  这一路的舵向不给指令、驱动给 0，其余 3 个舵轮照常转向、驱动。
 *
 *  SWERVE_REAL_MASK 里没置位的轮子是「虚拟轮」：设多少角度/速度就读回多少，不碰任何电机。
 *
 *  ---- 遥控器（ELRS），只用一个拨杆 ----
 *    SW1 拨到 SWERVE_RC_SW1_ON 档 = 遥控接管；其他档 / 失控 = 刹停
 *    左摇杆 前/后 = 前进后退，左/右 = 左右平移；右摇杆 左/右 = 原地旋转（左推 = 逆时针）
 *    SW2、右摇杆前后：不用
 *
 *  ---- 陀螺仪（坐标系）----
 *    默认车体系：前推 = 朝车头走。SWERVE_RC_FIELD 改 1（或运行中调 SwerveAdapter_SetRcFrame）
 *    切到场地系：前推永远朝 ZeroYaw 时车头的方向，和车现在朝哪无关。
 *    陀螺仪离线时场地系自动退回车体系。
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
 * 四个舵轮全部上线（轮位 → 3508/VESC/光电的对应见 .c 的 k_wheel_group） */
#define SWERVE_REAL_MASK        0x0Fu
/* LCD 上显示哪个轮子的目标/实际舵角 */
#define SWERVE_LCD_WHEEL        1

/* ---- TODO：实测后填写 ---- */
#define SWERVE_WHEEL_RADIUS_M   0.054f   /* 轮子半径 m（轮缘到轴心）；直径 108 mm */
#define SWERVE_DRIVE_GEAR       1.0f     /* 驱动减速比：电机转 / 轮转。直驱填 1 */
#define SWERVE_WHEELBASE_M      0.50f    /* 前后轮距 m（整车出来后改） */
#define SWERVE_TRACK_M          0.50f    /* 左右轮距 m（整车出来后改） */
#define SWERVE_STEER_MAX_RPM    30.0f    /* 舵向转动限速，输出轴 rpm（30 = 180°/s） */
#define SWERVE_STEER_ACCEL      100.0f   /* 舵向加速度上限，输出轴 rpm/s。
                                            转 90° 用时：600→0.33s  200→0.55s  100→0.77s  50→1.1s
                                            嫌转向快/硬就调小，嫌跟不上摇杆就调大 */

/* ---- 速度上限（先小后大，确认方向都对再加） ---- */
#define SWERVE_MAX_V_MPS        0.10f    /* 摇杆推满时的平移速度 m/s */
#define SWERVE_MAX_W_RADPS      0.3f     /* 摇杆推满时的旋转速度 rad/s（≈17°/s） */
#define SWERVE_MAX_ACCEL        1.0f     /* 平移加速度上限 m/s²，实际会再被 VESC 斜坡限制，见 .c */

/* ---- 驱动是否依赖 VESC 状态帧反馈 ----
 * 1：用 VESC Tool 打开 CAN Status 1（≥50Hz）后读真实轮速（里程计 / 显示用）。
 *    掉线保护已关闭：收不到反馈不会挡住底盘，只是这一路轮速读成 0。
 * 0：不看反馈。实际轮速按「发出去的指令」算。 */
#define SWERVE_DRIVE_USE_FB     1

/* ---- 陀螺仪：0 = 关闭（场地系 / 航向保持 / ZeroYaw 都不用，hw.imu 留空） ---- */
#define SWERVE_IMU_ENABLE       0

/* ---- 遥控器 ---- */
#define SWERVE_RC_SW1_ON        2        /* SW1 在这一档才接管（2 = 拨到 PC0 一侧） */
#define SWERVE_RC_FIELD         0        /* 开机坐标系：0 = 车体系，1 = 场地系（需陀螺仪） */
#define SWERVE_RC_ZERO_YAW_BTN  1        /* 按这个键把当前车头方向设为场地系 0°；0 = 不用按键 */
#define SWERVE_RC_DEADBAND      0.08f    /* 摇杆死区（0~1）。摇杆回中后车还会慢慢动 / 舵向自己偏，就调大 */

/* ---- 停车 ---- */
#define SWERVE_PARK_ENABLE      0        /* 1 = 停稳 2s 后四个舵向摆 X 形锁死；0 = 舵向保持原角度不动 */

/* ---- 陀螺仪偏航方向：逆时针转车时 imu_yaw_deg() 变大填 +1，变小填 -1 ---- */
#define SWERVE_IMU_YAW_SIGN     (+1.0f)

/* ---- 航向保持（陀螺仪闭环）----
 * 车在平移、右摇杆没推时，锁住当前车头朝向：车被撞偏 / 走直线跑偏时自动转回来。
 * 推右摇杆旋转期间不管；松开右摇杆的那一刻记下新朝向；车停下时不纠正（原地不会自己转）。
 * 陀螺仪离线时自动关闭。⚠ 打开前先确认 SWERVE_IMU_YAW_SIGN 对了，反了车会越纠越偏（被 MAX_WZ 限住） */
#define SWERVE_HDG_HOLD_ENABLE  0        /* 陀螺仪先关掉，航向保持也关（陀螺仪打开后改回 1） */
#define SWERVE_HDG_KP           2.0f     /* 偏 1 rad 给多少 rad/s 修正（2.0：偏 10° 修正 0.35 rad/s） */
#define SWERVE_HDG_KD           0.05f    /* 用陀螺仪角速度做阻尼，修正来回摆就加大，0 = 不用 */
#define SWERVE_HDG_MAX_WZ       0.5f     /* 修正角速度上限 rad/s */
#define SWERVE_HDG_DEADBAND_DEG 0.5f     /* 误差小于这个不修正 °，防止小幅来回抖 */

/* ---- 激光防撞（四个方向单点测距，水平距离）----
 * 效果：朝障碍物方向的速度按剩余距离限制，越近越慢，到最小距离时这个方向速度为 0，
 *       遥控推满也撞不上；远离障碍、横移、原地转不受影响。
 * 限速公式：v_max = sqrt(2 · SWERVE_RANGE_DECEL · (距离 - 偏置 - 最小距离))
 * 激光驱动只需要周期性调用 SwerveAdapter_SetRange(dir, 距离)（主循环或中断都行）。
 * 某个方向没接 / 超时 / 报无效 → 这个方向不限速（SWERVE_RANGE_INVALID_STOP 改 1 则禁止朝它走）。
 * ⚠ 单点激光只看正前 / 正后 / 正左 / 正右一条线，车角、旋转扫过的区域测不到。 */
#define SWERVE_RANGE_ENABLE       1
#define SWERVE_RANGE_MIN_M        0.20f   /* 车身边缘到障碍物必须保持的最小距离 m */
#define SWERVE_RANGE_DECEL        1.0f    /* 假设的刹车减速度 m/s²。不能大于车实际能刹的（VESC 斜坡也会限制），
                                             刹不住、停得比最小距离近就调小 */
#define SWERVE_RANGE_TIMEOUT_MS   100U    /* 超过这么久没收到新数据算无效 */
#define SWERVE_RANGE_INVALID_STOP 0       /* 0 = 无效方向不限速；1 = 无效方向禁止朝它走（全部装好后建议改 1） */
/* 激光安装位置到车身边缘的距离 m（激光装在车身内侧时为正）：测到的距离减去它才是车身边缘到障碍物 */
#define SWERVE_RANGE_OFFSET_FRONT 0.0f
#define SWERVE_RANGE_OFFSET_BACK  0.0f
#define SWERVE_RANGE_OFFSET_LEFT  0.0f
#define SWERVE_RANGE_OFFSET_RIGHT 0.0f

/* 激光方向，同时是 hw.range[] / Swerve_GetRange 的下标 */
typedef enum {
    SWERVE_RANGE_FRONT = 0,   /* 车头方向 +x */
    SWERVE_RANGE_BACK,        /* 车尾方向 -x */
    SWERVE_RANGE_LEFT,        /* 车左方向 +y */
    SWERVE_RANGE_RIGHT,       /* 车右方向 -y */
    SWERVE_RANGE_DIR_NUM
} SwerveRangeDir;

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

/* ---------------- 陀螺仪 / 坐标系接口（主循环里调用） ---------------- */

/** 遥控用的坐标系：SWERVE_MODE_ROBOT（车体系）或 SWERVE_MODE_FIELD（场地系），其他值忽略 */
void       SwerveAdapter_SetRcFrame(SwerveMode frame);
SwerveMode SwerveAdapter_GetRcFrame(void);

/** 陀螺仪是否在线（200ms 内收到过帧） */
bool SwerveAdapter_ImuReady(void);

/** 把当前车头方向设为场地系 0°。陀螺仪离线时不生效，返回 false。
 *  通常比赛开始、车摆正后调一次（也可以用 SWERVE_RC_ZERO_YAW_BTN 按键） */
bool SwerveAdapter_ZeroYaw(SwerveChassis *chassis);

/** 车头相对场地系 0° 的朝向（°，逆时针为正）。陀螺仪离线返回 false */
bool SwerveAdapter_GetYawDeg(const SwerveChassis *chassis, float *deg);

/** 航向保持开关（运行中可调，默认 SWERVE_HDG_HOLD_ENABLE） */
void SwerveAdapter_SetHeadingHold(bool on);
/** 航向保持此刻是否在起作用（打开 + 陀螺仪在线 + 车在平移且没推右摇杆） */
bool SwerveAdapter_HeadingHoldActive(void);
/** 航向保持目标与当前朝向的误差 °（调试显示用） */
float SwerveAdapter_HeadingErrDeg(void);

/* ---------------- 激光防撞接口 ---------------- */

/** 激光驱动调用：更新某个方向的测距（m，激光原始读数，不用减偏置）。
 *  传感器报无效 / 超量程时调用 SwerveAdapter_SetRangeInvalid。主循环或中断里都可以调 */
void SwerveAdapter_SetRange(SwerveRangeDir dir, float dist_m);
void SwerveAdapter_SetRangeInvalid(SwerveRangeDir dir);

/** 防撞总开关（运行中可调
，比如要贴近取放物品时临时 关掉），默认 SWERVE_RANGE_ENABLE */
void SwerveAdapter_SetRangeGuard(bool on);
/** 单独改某个方向的最小距离 m（<0 = 这个方向不防撞），默认都是 SWERVE_RANGE_MIN_M */
void SwerveAdapter_SetRangeMin(SwerveRangeDir dir, float min_m);

/** 某个方向车身边缘到障碍物的距离 m（已减偏置）。无效返回 false */
bool SwerveAdapter_GetClearance(SwerveRangeDir dir, float *dist_m);
/** 本周期是否有方向正在被防撞限速（调试显示用） */
bool SwerveAdapter_RangeLimiting(void);

#endif /* SWERVE_HW_ADAPTER_H */
