/**
 * @file    swerve_kinematics.h
 * @brief   舵轮底盘运动学解算（纯数学，不依赖任何硬件 / RTOS / HAL）
 *
 * ============================================================================
 *  这个文件是干什么的
 * ============================================================================
 *  舵轮底盘的每个轮子有两个自由度：舵向（轮子朝哪个方向）和驱动（轮子转多快）。
 *  本文件只做数学换算，回答两个问题：
 *
 *    逆解：我想让整车以 (vx, vy, wz) 运动，四个轮子各自该朝哪、转多快？
 *    正解：四个轮子现在各自朝哪、转多快，整车实际在以什么速度运动？
 *
 *  它不读电机、不发 CAN、不管时间，所以可以直接在电脑上编译测试。
 *  和硬件打交道的部分全部在 swerve_chassis.c 里。
 *
 * ============================================================================
 *  坐标与单位约定（整套代码统一，移植前务必看清）
 * ============================================================================
 *
 *                 +x（车头，前）
 *                  ^
 *                  |
 *        轮0 左前  |   轮1 右前
 *            o-----+-----o
 *            |     |     |
 *   +y <-----+-----O     |        O = 旋转中心（坐标原点）
 *  （左）     |           |        wz > 0 = 从上往下看逆时针旋转
 *            o-----------o
 *        轮3 左后      轮2 右后
 *
 *   - 车体坐标系：x 向前为正，y 向左为正，逆时针旋转为正（右手系，和 ROS 一致）
 *   - 线速度 m/s，角速度 rad/s，角度 rad，长度 m
 *   - 舵角 0 表示轮子朝车体 +x 方向（正前），逆时针为正：
 *       +π/2 (90°) = 轮子朝左，-π/2 (-90°) = 轮子朝右
 *   - 轮速为正表示沿舵角所指的方向滚动
 *
 *  轮子编号 0 左前、1 右前、2 右后、3 左后只是 SwerveKin_RectLayout 的默认约定。
 *  解算本身只看 SwerveWheelPos 里填的坐标，你可以按任意顺序、任意位置安装，
 *  只要「第 i 个坐标」和「第 i 个电机」对应同一个轮子即可。
 *
 * ============================================================================
 *  典型调用顺序（swerve_chassis.c 里就是这么用的）
 * ============================================================================
 *    SwerveKin_Init()        上电一次，填入轮位
 *    每个控制周期：
 *      SwerveKin_Inverse()     底盘速度 -> 四轮目标
 *      SwerveKin_Desaturate()  轮速超限时整体缩小
 *      SwerveKin_Optimize()    每个轮子做劣弧优化
 *      SwerveKin_Forward()     用实际反馈反算底盘速度（里程计用）
 */
#ifndef SWERVE_KINEMATICS_H
#define SWERVE_KINEMATICS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 舵轮模块数量。本套代码按 4 轮编写，正解和布局函数都假设是 4。 */
#define SWERVE_WHEEL_NUM   4

#define SWERVE_PI          3.14159265358979f    /* 180° */
#define SWERVE_HALF_PI     1.57079632679490f    /*  90° */
#define SWERVE_TWO_PI      6.28318530717959f    /* 360° */

/**
 * 底盘速度（"twist"）。
 * 既用来表示「期望速度」（指令），也用来表示「实际速度」（正解结果）。
 * 在哪个坐标系下由使用场合决定，默认是车体坐标系。
 */
typedef struct {
    float vx;   /* m/s，向前为正 */
    float vy;   /* m/s，向左为正 */
    float wz;   /* rad/s，逆时针为正 */
} SwerveTwist;

/**
 * 单个舵轮模块的状态。
 * 既用来表示「目标」（逆解输出），也用来表示「实际」（电机反馈）。
 */
typedef struct {
    float speed;    /* 轮子线速度 m/s（轮缘的速度，不是电机转速），可正可负 */
    float angle;    /* 舵角 rad，0 = 朝正前，逆时针为正 */
} SwerveWheelState;

/**
 * 轮子的安装位置：轮子着地点相对「旋转中心」的坐标。
 * 旋转中心就是你希望 wz 指令绕着转的那个点，通常取底盘几何中心。
 * 例：前后轮距 0.5 m、左右轮距 0.4 m 的矩形底盘，左前轮是 (0.25, 0.20)。
 */
typedef struct {
    float x;    /* m，在旋转中心前方为正 */
    float y;    /* m，在旋转中心左方为正 */
} SwerveWheelPos;

/**
 * 运动学对象：保存几何参数和正解用到的预计算量。
 * 用 SwerveKin_Init 填充，之后只读，不需要手动改里面的成员。
 */
typedef struct {
    SwerveWheelPos pos[SWERVE_WHEEL_NUM];   /* 四个轮子的安装位置 */
    float cx, cy;       /* 四个轮位的平均值（几何中心）。对称布局时为 0 */
    float inv_sum_r2;   /* 1 / Σ(各轮到几何中心距离的平方)，正解求 wz 时用 */
} SwerveKinematics;

/**
 * @brief  初始化几何参数（上电调用一次）
 * @param  kin 运动学对象
 * @param  pos 四个轮子的安装位置，顺序要和电机顺序一致
 * @return true  成功
 *         false 参数非法：指针为空，或四个轮子位置重合（无法解算旋转）
 */
bool SwerveKin_Init(SwerveKinematics *kin, const SwerveWheelPos pos[SWERVE_WHEEL_NUM]);

/**
 * @brief  按矩形布局生成四个轮位（旋转中心在矩形中心）
 * @param  pos       输出：0 左前、1 右前、2 右后、3 左后
 * @param  wheelbase 前后轮距 m（前轮轴到后轮轴）
 * @param  track     左右轮距 m（左轮到右轮）
 * @note   底盘不是矩形、或旋转中心不在正中时，不用这个函数，直接手填 pos。
 */
void SwerveKin_RectLayout(SwerveWheelPos pos[SWERVE_WHEEL_NUM], float wheelbase, float track);

/**
 * @brief  逆解：底盘速度 -> 各轮速度和舵角
 * @param  kin   运动学对象
 * @param  twist 期望的底盘速度（车体坐标系）
 * @param  out   输出：四个轮子的目标状态
 * @note   输出 speed >= 0，angle 在 [-π, π]。这是「原始」结果，
 *         还没有考虑舵向当前在哪，下发前应再过一遍 SwerveKin_Optimize。
 * @note   某个轮子的 speed 为 0 时，它的 angle 没有意义（输出 0），
 *         调用方应保持该轮上一次的舵角，不要让舵向转回 0°。
 */
void SwerveKin_Inverse(const SwerveKinematics *kin, const SwerveTwist *twist,
                       SwerveWheelState out[SWERVE_WHEEL_NUM]);

/**
 * @brief  正解：各轮实际速度和舵角 -> 底盘实际速度
 * @param  kin   运动学对象
 * @param  in    四个轮子的实际状态（来自电机反馈）。speed 可以为负。
 * @param  twist 输出：底盘速度（车体坐标系）
 * @note   四个轮子给出 8 个方程，只有 3 个未知数，所以用最小二乘求解：
 *         轮子有轻微打滑或舵角有误差时，结果是最接近所有轮子的那个速度。
 */
void SwerveKin_Forward(const SwerveKinematics *kin,
                       const SwerveWheelState in[SWERVE_WHEEL_NUM], SwerveTwist *twist);

/**
 * @brief  轮速去饱和：任一轮超过上限时，四轮等比例缩小
 * @param  states    输入输出：四个轮子的目标状态，只改 speed
 * @param  max_speed 单轮速度上限 m/s，<= 0 表示不限制
 * @note   为什么要等比例缩小而不是各自限幅：
 *         边走边转时外侧轮比内侧轮快。如果只把外侧轮削到上限，
 *         四个轮子的速度比例就变了，车会走偏、轮子互相较劲。
 *         等比例缩小相当于整车慢一点，但运动方向和转弯半径不变。
 */
void SwerveKin_Desaturate(SwerveWheelState states[SWERVE_WHEEL_NUM], float max_speed);

/**
 * @brief  劣弧优化：让舵向转动不超过 90°，必要时把轮速取反
 * @param  target        输入：逆解得到的目标；输出：优化后的目标
 * @param  current_angle 舵向当前实际角度 rad（可以是多圈连续角）
 *
 * 原理：轮子朝 θ 方向正转，和朝 θ+180° 方向反转，对地面的效果完全一样。
 * 所以舵向永远不需要转超过 90°。例：
 *   当前舵角 0°，目标 170°、速度 +1
 *   -> 不优化要转 170°；优化后只转 -10°，速度改为 -1。
 *
 * @note   输出的 target->angle = current_angle + Δ，其中 |Δ| <= π/2。
 *         也就是说输出角度和 current_angle 在同一圈里（是连续角，不会跳变），
 *         可以直接交给位置环，不需要再做 ±360° 的处理。
 *         相应地，输出角度可能超出 [-π, π]。
 */
void SwerveKin_Optimize(SwerveWheelState *target, float current_angle);

/**
 * @brief  停车锁死（X 形）时各轮的舵角
 * @param  kin    运动学对象
 * @param  angles 输出：四个轮子的锁死角度 rad
 * @note   每个轮子都指向（或背向）旋转中心，四个轮子摆成 X 形。
 *         这时任何方向的推力都至少有两个轮子横着顶住，车不容易被推走。
 */
void SwerveKin_LockAngles(const SwerveKinematics *kin, float angles[SWERVE_WHEEL_NUM]);

/**
 * @brief  场地坐标系速度 -> 车体坐标系速度
 * @param  field 场地坐标系下的速度（例如「朝场地正前方 1 m/s」）
 * @param  yaw   车头在场地坐标系中的朝向 rad，逆时针为正（来自陀螺仪）
 * @return 车体坐标系下的等效速度
 * @note   用途：操作手推摇杆「向前」时，不管车头朝哪，车都朝场地的前方走。
 *         wz 不受坐标系影响，原样返回。
 */
SwerveTwist SwerveKin_FieldToRobot(const SwerveTwist *field, float yaw);

/**
 * @brief  车体坐标系速度 -> 场地坐标系速度（上一个函数的逆变换）
 * @note   用途：把正解得到的车体系速度转到场地系，再积分就是里程计位置。
 */
SwerveTwist SwerveKin_RobotToField(const SwerveTwist *robot, float yaw);

/** 把任意角度归一化到 [-π, π)。例：190° -> -170°，-270° -> 90° */
float SwerveKin_WrapAngle(float angle);

/** 对称限幅：把 value 限制到 [-limit, limit]。limit <= 0 表示不限制，原样返回 */
float SwerveKin_Clamp(float value, float limit);

#ifdef __cplusplus
}
#endif

#endif /* SWERVE_KINEMATICS_H */
