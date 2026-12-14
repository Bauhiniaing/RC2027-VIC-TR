/**
 * @file    swerve_kinematics.c
 * @brief   舵轮底盘运动学解算实现
 *
 * 坐标、单位约定和各函数的用途见 swerve_kinematics.h，
 * 这里的注释主要解释公式是怎么来的。
 */
#include "swerve_kinematics.h"

#include <math.h>
#include <stddef.h>

/* 判断「是否为 0」用的小量。float 比较不能直接用 == 0 */
#define KIN_EPS 1e-6f

/* ----------------------------------------------------------------------------
 *  角度归一化到 [-π, π)
 *
 *  做法：先整体加 π，把目标区间挪到 [0, 2π)，对 2π 取余，再减回 π。
 *  C 的 fmodf 对负数的结果是负的（例如 fmodf(-1, 6.28) = -1），
 *  所以取余后如果小于 0 要再加一圈。
 * -------------------------------------------------------------------------- */
float SwerveKin_WrapAngle(float angle)
{
    angle = fmodf(angle + SWERVE_PI, SWERVE_TWO_PI);
    if (angle < 0.0f) {
        angle += SWERVE_TWO_PI;
    }
    return angle - SWERVE_PI;
}

/* 对称限幅。limit <= 0 约定为「不限制」，方便配置里用 0 关闭某项限幅 */
float SwerveKin_Clamp(float value, float limit)
{
    if (limit <= 0.0f) {
        return value;
    }
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

/* ----------------------------------------------------------------------------
 *  初始化：保存轮位，并预先算好正解 要用的两个量
 *
 *    (cx, cy)    四个轮位的平均值，即轮子的几何中心
 *    inv_sum_r2  1 / Σ(各轮到几何中心的距离²)
 *
 *  这两个量只和安装位置有关，上电算一次即可，省得每个周期重复算。
 *  它们的用途见 SwerveKin_Forward 的推导。
 * -------------------------------------------------------------------------- */
bool SwerveKin_Init(SwerveKinematics *kin, const SwerveWheelPos pos[SWERVE_WHEEL_NUM])
{
    int i;
    float sum_r2 = 0.0f;

    if (kin == NULL || pos == NULL) {
        return false;
    }

    /* 第一遍：拷贝轮位，同时求平均得到几何中心 */
    kin->cx = 0.0f;
    kin->cy = 0.0f;
    for (i = 0; i < SWERVE_WHEEL_NUM; i++) {
        kin->pos[i] = pos[i];
        kin->cx += pos[i].x;
        kin->cy += pos[i].y;
    }
    kin->cx /= (float)SWERVE_WHEEL_NUM;
    kin->cy /= (float)SWERVE_WHEEL_NUM;

    /* 第二遍：累加各轮到几何中心的距离平方 */
    for (i = 0; i < SWERVE_WHEEL_NUM; i++) {
        float dx = pos[i].x - kin->cx;
        float dy = pos[i].y - kin->cy;
        sum_r2 += dx * dx + dy * dy;
    }

    /* 距离平方和为 0 说明四个轮子填在了同一个点上：
     * 这种情况下无法从轮速判断车有没有在旋转，也会导致下面除以 0，直接报错 */
    if (sum_r2 < KIN_EPS) {
        kin->inv_sum_r2 = 0.0f;
        return false;
    }
    kin->inv_sum_r2 = 1.0f / sum_r2;
    return true;
}

/* 矩形布局：四个轮子在矩形的四个角，旋转中心在矩形正中。
 * hx、hy 是半轮距，所以左前轮是 (+hx, +hy)，其余按象限取正负号。 */
void SwerveKin_RectLayout(SwerveWheelPos pos[SWERVE_WHEEL_NUM], float wheelbase, float track)
{
    float hx = wheelbase * 0.5f;
    float hy = track * 0.5f;

    pos[0].x =  hx; pos[0].y =  hy;   /* 0 左前：在前(+x)、在左(+y) */
    pos[1].x =  hx; pos[1].y = -hy;   /* 1 右前：在前(+x)、在右(-y) */
    pos[2].x = -hx; pos[2].y = -hy;   /* 2 右后：在后(-x)、在右(-y) */
    pos[3].x = -hx; pos[3].y =  hy;   /* 3 左后：在后(-x)、在左(+y) */
}

/* ----------------------------------------------------------------------------
 *  逆解
 *
 *  刚体上任意一点的速度 = 刚体的平移速度 + 旋转带来的速度：
 *
 *      v_轮 = v_车 + ω × r
 *
 *  其中 r = (x_i, y_i) 是轮子相对旋转中心的位置，ω 是绕 z 轴的角速度 wz。
 *  二维下叉乘 ω × r = (-wz·y_i, +wz·x_i)，所以：
 *
 *      轮心速度的 x 分量  wvx = vx - wz · y_i
 *      轮心速度的 y 分量  wvy = vy + wz · x_i
 *
 *  直观检查：车原地逆时针转（wz > 0）时，左前轮 (x>0, y>0) 得到
 *  wvx < 0、wvy > 0，即速度指向左后方，确实是绕中心逆时针的切线方向。
 *
 *  轮子要沿这个速度方向滚动，所以：
 *      轮速 = 速度矢量的长度 = sqrt(wvx² + wvy²)
 *      舵角 = 速度矢量的方向 = atan2(wvy, wvx)
 * -------------------------------------------------------------------------- */
void SwerveKin_Inverse(const SwerveKinematics *kin, const SwerveTwist *twist,
                       SwerveWheelState out[SWERVE_WHEEL_NUM])
{
    int i;

    for (i = 0; i < SWERVE_WHEEL_NUM; i++) {
        float wvx = twist->vx - twist->wz * kin->pos[i].y;
        float wvy = twist->vy + twist->wz * kin->pos[i].x;
        float speed = sqrtf(wvx * wvx + wvy * wvy);

        out[i].speed = speed;
        /* 速度为 0 时方向没有定义，atan2(0,0) 的结果不可靠，统一输出 0。
         * 上层看到 speed≈0 会保持原舵角，不会真的把舵向转到 0° */
        out[i].angle = (speed > KIN_EPS) ? atan2f(wvy, wvx) : 0.0f;
    }
}

/* ----------------------------------------------------------------------------
 *  正解（最小二乘）
 *
 *  已知每个轮子的实际速度矢量 (wvx_i, wvy_i)，求底盘的 (vx, vy, wz)。
 *  把逆解的两个式子反过来看，每个轮子给出两个方程：
 *
 *      wvx_i = vx - wz · y_i
 *      wvy_i = vy + wz · x_i
 *
 *  4 个轮子共 8 个方程，3 个未知数，方程比未知数多。实际中轮子会打滑、
 *  舵角有误差，8 个方程不会严格同时成立，所以求「误差平方和最小」的解。
 *
 *  推导的关键：把轮位改成相对几何中心 (cx, cy) 的坐标
 *      dx_i = x_i - cx,   dy_i = y_i - cy     （于是 Σdx_i = Σdy_i = 0）
 *  这样平移和旋转互不影响，可以分开求：
 *
 *    1) 旋转：  wz = Σ( dx_i·wvy_i - dy_i·wvx_i ) / Σ( dx_i² + dy_i² )
 *       分子是各轮速度绕几何中心的「力矩」之和，分母就是 Init 里预存的量。
 *
 *    2) 平移：四个轮速度的平均值是「几何中心」的速度，
 *       而我们要的是「旋转中心（原点）」的速度，两者差一个 ω × (cx, cy)：
 *           vx = 平均(wvx) + wz · cy
 *           vy = 平均(wvy) - wz · cx
 *       对称布局时 cx = cy = 0，这一项为 0，vx、vy 就是简单平均。
 * -------------------------------------------------------------------------- */
void SwerveKin_Forward(const SwerveKinematics *kin,
                       const SwerveWheelState in[SWERVE_WHEEL_NUM], SwerveTwist *twist)
{
    int i;
    float sum_vx = 0.0f;    /* Σ wvx_i */
    float sum_vy = 0.0f;    /* Σ wvy_i */
    float sum_w = 0.0f;     /* Σ( dx_i·wvy_i - dy_i·wvx_i ) */
    float wz;

    for (i = 0; i < SWERVE_WHEEL_NUM; i++) {
        /* 把「轮速 + 舵角」的极坐标形式转成速度矢量的 x、y 分量。
         * speed 为负（劣弧优化后反转）时，cos/sin 乘出来的矢量自动反向，不需要特殊处理 */
        float wvx = in[i].speed * cosf(in[i].angle);
        float wvy = in[i].speed * sinf(in[i].angle);

        sum_vx += wvx;
        sum_vy += wvy;
        sum_w += (kin->pos[i].x - kin->cx) * wvy - (kin->pos[i].y - kin->cy) * wvx;
    }

    wz = sum_w * kin->inv_sum_r2;
    twist->wz = wz;
    twist->vx = sum_vx / (float)SWERVE_WHEEL_NUM + wz * kin->cy;
    twist->vy = sum_vy / (float)SWERVE_WHEEL_NUM - wz * kin->cx;
}

/* ----------------------------------------------------------------------------
 *  轮速去饱和
 *
 *  找出四个轮子里速度绝对值最大的那个。如果它超过上限，
 *  算出缩放系数 k = 上限 / 最大值（k < 1），四个轮子都乘以 k。
 *  这样最快的轮子刚好等于上限，其余轮子按原比例跟着变慢。
 * -------------------------------------------------------------------------- */
void SwerveKin_Desaturate(SwerveWheelState states[SWERVE_WHEEL_NUM], float max_speed)
{
    int i;
    float peak = 0.0f;

    if (max_speed <= 0.0f) {
        return;     /* 约定：上限 <= 0 表示不限制 */
    }
    for (i = 0; i < SWERVE_WHEEL_NUM; i++) {
        float s = fabsf(states[i].speed);
        if (s > peak) {
            peak = s;
        }
    }
    if (peak > max_speed) {
        float k = max_speed / peak;
        for (i = 0; i < SWERVE_WHEEL_NUM; i++) {
            states[i].speed *= k;
        }
    }
}

/* ----------------------------------------------------------------------------
 *  劣弧优化
 *
 *  第 1 步：算出「目标舵角 - 当前舵角」，并归一化到 [-π, π)。
 *           归一化后的 delta 就是舵向需要转的最短角度（带方向）。
 *           current_angle 是多圈角也没关系，差值归一化后圈数自动消掉。
 *
 *  第 2 步：如果 |delta| > 90°，说明「掉头」更近：
 *           把目标方向改成相反方向（delta 加或减 180°），同时轮速取反。
 *           轮子朝反方向 + 反转 = 原来的效果，但舵向只需要转不到 90°。
 *
 *  第 3 步：输出角度 = 当前角度 + delta。
 *           这样输出和当前角度在同一圈内，位置环看到的误差就是 delta，
 *           不会出现「目标 -179°、当前 +179°，结果反着转一整圈」的问题。
 * -------------------------------------------------------------------------- */
void SwerveKin_Optimize(SwerveWheelState *target, float current_angle)
{
    float delta = SwerveKin_WrapAngle(target->angle - current_angle);

    if (delta > SWERVE_HALF_PI) {
        /* 需要逆时针转超过 90°：改为顺时针转 (180° - delta)，轮子反转 */
        delta -= SWERVE_PI;
        target->speed = -target->speed;
    } else if (delta < -SWERVE_HALF_PI) {
        /* 需要顺时针转超过 90°：改为逆时针转，轮子反转 */
        delta += SWERVE_PI;
        target->speed = -target->speed;
    }
    target->angle = current_angle + delta;
}

/* X 形锁死角度：每个轮子朝向「几何中心 -> 该轮」的连线方向，
 * 即轮子沿半径方向摆放。四个轮子的滚动方向互不平行，车就推不动了。 */
void SwerveKin_LockAngles(const SwerveKinematics *kin, float angles[SWERVE_WHEEL_NUM])
{
    int i;

    for (i = 0; i < SWERVE_WHEEL_NUM; i++) {
        angles[i] = atan2f(kin->pos[i].y - kin->cy, kin->pos[i].x - kin->cx);
    }
}

/* ----------------------------------------------------------------------------
 *  场地系 -> 车体系
 *
 *  车头在场地系里朝向 yaw。同一个速度矢量，在车体系里看相当于
 *  把它反向旋转 yaw 角（旋转 -yaw）：
 *
 *      [ vx_车 ]   [  cos(yaw)  sin(yaw) ] [ vx_场 ]
 *      [ vy_车 ] = [ -sin(yaw)  cos(yaw) ] [ vy_场 ]
 *
 *  检查：车头朝左（yaw = +90°），场地指令「向前 1 m/s」(1, 0)
 *        -> 车体系 (0, -1)，即车要向自己的右边走，正确。
 * -------------------------------------------------------------------------- */
SwerveTwist SwerveKin_FieldToRobot(const SwerveTwist *field, float yaw)
{
    SwerveTwist robot;
    float c = cosf(yaw);
    float s = sinf(yaw);

    robot.vx =  field->vx * c + field->vy * s;
    robot.vy = -field->vx * s + field->vy * c;
    robot.wz = field->wz;   /* 角速度绕 z 轴，和水平面内的坐标系选择无关 */
    return robot;
}
    
/* 车体系 -> 场地系：正向旋转 yaw 角，是上面那个矩阵的逆（转置） */
SwerveTwist SwerveKin_RobotToField(const SwerveTwist *robot, float yaw)
{
    SwerveTwist field;
    float c = cosf(yaw);
    float s = sinf(yaw);

    field.vx = robot->vx * c - robot->vy * s;
    field.vy = robot->vx * s + robot->vy * c;
    field.wz = robot->wz;
    return field;
}
