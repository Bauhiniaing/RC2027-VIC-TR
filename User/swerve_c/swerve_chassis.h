/**
 * @file    swerve_chassis.h
 * @brief   舵轮底盘逻辑层：状态机、指令选择、限幅、加速度限制、停车锁死、
 *          安全保护，以及全部硬件接口（电机 / 陀螺仪 / 遥控器 / 激光 / 定位）
 *
 * ============================================================================
 *  这个文件是干什么的
 * ============================================================================
 *  swerve_kinematics 只做数学；本文件负责「把数学用起来」：
 *  每个控制周期读电机反馈、决定用谁的指令、做各种限制和保护、
 *  调用解算、最后把目标发给电机。
 *
 *  本文件不包含任何硬件头文件（没有 HAL、没有 CAN、没有 FreeRTOS）。
 *  所有硬件通过下面的「函数指针结构体」接入：
 *  你为每个硬件写几个小函数，把函数地址填进 SwerveHw，再调用 Swerve_Init。
 *  换电机 / 换传感器时只改你写的那几个小函数，本文件和解算文件都不用动。
 *
 * ============================================================================
 *  单位约定
 * ============================================================================
 *  同 swerve_kinematics.h：m、m/s、rad、rad/s、s。x 向前，y 向左，逆时针为正。
 *  编码器计数、erpm、减速比、极对数、舵向零点偏移等换算，
 *  全部放在你写的接口函数里，本文件只认国际单位。
 *
 * ============================================================================
 *  每个周期 Swerve_Update 做的事（数据流）
 * ============================================================================
 *
 *   读四个舵角、四个轮速 --> 正解 --> odom（实际底盘速度）
 *            |
 *            v
 *   状态机：INIT（等电机在线）/ READY（正常）/ FAULT（故障卸力）
 *            |  READY 时继续
 *            v
 *   选指令：遥控器接管 > Swerve_SetCommand（超时清零）> 零
 *            v
 *   速度限幅 --> 加速度限制 --> cmd_hook（你可以在这里按激光/定位改指令）
 *            v
 *   场地系模式时，用   陀螺仪把指令转到车体系
 *            v
 *   指令≈0 ？--是--> 刹车；停稳一段时间后摆 X 形锁死
 *            |否
 *            v
 *   逆解 --> 轮速去饱和 --> 劣弧优化 --> 余弦补偿 --> set_angle / set_speed
 *
 * ============================================================================
 *  使用步骤
 * ============================================================================
 *   1. Swerve_DefaultConfig(&cfg, 前后轮距, 左右轮距)，再按需修改 cfg
 *   2. 填写 SwerveHw（必填：4 个舵向、4 个驱动、get_us；其余可选）
 *   3. Swerve_Init(&chassis, &cfg, &hw)，返回 false 说明有必填项没填
 *   4. 周期调用 Swerve_Update(&chassis)（建议 1 kHz，至少 200 Hz）
 *   5. 上层（上位机 / 自动程序）用 Swerve_SetCommand 下发速度
 *
 *  接口函数怎么写（以舵向电机为例，假设你有一个自己的电机结构体 MyMotor）：
 *
 *      static void my_steer_set_angle(void *ctx, float rad)
 *      {
 *          MyMotor *m = (MyMotor *)ctx;        // ctx 就是下面填进去的 &steer_motor[i]
 *          m->pos_target = rad;                // 交给你自己的位置环 PID
 *      }
 *      static float my_steer_get_angle(void *ctx)
 *      {
 *          MyMotor *m = (MyMotor *)ctx;
 *          return (m->encoder - m->zero) * (2π / 8192);   // 计数 -> rad，扣零点
 *      }
 *      ...
 *      hw.steer[i].set_angle = my_steer_set_angle;
 *      hw.steer[i].get_angle = my_steer_get_angle;
 *      hw.steer[i].ctx       = &steer_motor[i];
 */
#ifndef SWERVE_CHASSIS_H
#define SWERVE_CHASSIS_H

#include "swerve_kinematics.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 预留的激光测距通道数。不够或用不完可以直接改这个数字，不影响其他代码 */
#define SWERVE_RANGE_NUM   4

/* ============================================================================
 *  硬件接口
 *
 *  每个接口是一个结构体，里面是若干函数指针和一个 ctx 指针。
 *  ctx（context，上下文）的作用：四个轮子可以共用同一组函数，
 *  本文件调用时把 ctx 原样传回去，你的函数靠它知道现在操作的是哪一个电机。
 *  不需要区分时 ctx 填 NULL 即可。
 *
 *  标注「必填」的函数指针不能为 NULL，否则 Swerve_Init 返回 false。
 *  标注「可选」的函数指针可以填 NULL，对应功能自动关闭或使用替代行为。
 *
 *  注意：这些函数会在 Swerve_Update 里被调用，每周期几十次，
 *  里面不要做阻塞操作（延时、等待队列等）。
 * ========================================================================== */

/** 舵向电机接口（每个轮子一个） */
typedef struct {
    /**
     * 【必填】设定目标舵角 rad。
     *
     * 传入的角度始终在 get_angle() 返回值的 ±90° 以内，
     * 和 get_angle() 用的是同一个坐标（同一圈）。
     * 所以它可能超出 [-π, π]（例如 get_angle 返回 400° 时，这里会给 390°）。
     * 你只需要把它当作位置环的目标：误差 = 传入值 - get_angle()，不要再做取余。
     *
     * 位置闭环（PID）本文件不做，由这个函数或电机驱动器自己完成。
     */
    void  (*set_angle)(void *ctx, float rad);

    /**
     * 【必填】读取实际舵角 rad。
     *
     * 要求：已扣除零点偏移，0 = 轮子朝车体正前方，逆时针为正。
     * 建议返回多圈连续角（转过一圈后继续累加，不跳回 0）。
     * 如果只能返回单圈角（例如 0~2π），解算仍然正确，
     * 但 set_angle 里要自己处理跨越 0/2π 时的最短路径。
     */
    float (*get_angle)(void *ctx);

    /**
     * 【可选】卸力（输出零电流）。进入故障状态后每周期调用。
     * 填 NULL：故障时不再给舵向发任何指令（舵向保持你位置环最后的状态）。
     */
    void  (*set_free)(void *ctx);

    /**
     * 【可选】电机是否在线（例如最近 100 ms 内收到过反馈帧）。
     * 填 NULL：视为始终在线，不做掉线保护。
     */
    bool  (*is_online)(void *ctx);

    void  *ctx;     /* 调用上面的函数时原样传回 */
} SwerveSteerIf;

/** 驱动电机接口（每个轮子一个） */
typedef struct {
    /**
     * 【必填】设定轮子线速度 m/s。
     * 正值 = 轮子沿舵角所指方向滚动，负值 = 反向。
     * 这里是「轮缘线速度」，换算成电机转速在你的函数里做：
     *   电机 rpm = mps / (2π·轮半径) · 60 · 减速比
     *   VESC 的 erpm 还要再乘以极对数
     * 如果某个轮子装反了（正转时车往后走），在这里取个负号。
     */
    void  (*set_speed)(void *ctx, float mps);

    /**
     * 【必填】读取实际轮子线速度 m/s，符号约定同 set_speed。
     * 用于正解（里程计）和判断车是否停稳。
     */
    float (*get_speed)(void *ctx);

    /**
     * 【可选】刹车。指令为零（停车）时每周期调用。
     * 填 NULL：改为调用 set_speed(0)，靠速度环把车停住。
     */
    void  (*set_brake)(void *ctx);

    /**
     * 【可选】卸力（输出零电流，轮子可以被推动）。
     * 未就绪（INIT）和故障（FAULT）时每周期调用。
     * 填 NULL：改为调用 set_speed(0)。
     */
    void  (*set_free)(void *ctx);

    /**
     * 【可选】读取实际电流，用于过流保护。
     * 单位自定（A、mA、原始值都行），只要和 SwerveConfig.overcurrent_limit 一致。
     * 正负都可以，内部取绝对值比较。
     * 填 NULL：这个轮子不参与过流判断。
     */
    float (*get_current)(void *ctx);

    /** 【可选】电机是否在线。填 NULL：视为始终在线 */
    bool  (*is_online)(void *ctx);

    void  *ctx;
} SwerveDriveIf;

/**
 * 陀螺仪接口（整个接口可选，不用就全部留 NULL）。
 * 只有 SWERVE_MODE_FIELD（场地坐标系模式）需要它。
 */
typedef struct {
    /**
     * 读取车体偏航角 rad，逆时针为正。
     * 建议是连续角；单圈角也可以（内部只用它算 sin/cos）。
     * 零点不重要，可以随时用 Swerve_ZeroYaw 把当前朝向设为 0。
     * 填 NULL = 没有陀螺仪。
     */
    float (*get_yaw)(void *ctx);

    /** 【可选】数据是否有效（校准完成、没掉线）。填 NULL：视为始终有效 */
    bool  (*is_ready)(void *ctx);

    void  *ctx;
} SwerveImuIf;

/** 底盘运动模式 */
typedef enum {
    SWERVE_MODE_ROBOT = 0,  /* 车体系：vx 是车头方向，车头转了「前」也跟着转 */
    SWERVE_MODE_FIELD,      /* 场地系：vx 是场地的固定方向，和车头朝向无关。
                               需要陀螺仪；没有或数据无效时自动按车体系处理 */
    SWERVE_MODE_LOCK_X,     /* 四个舵向锁在 0°，只响应 vx（走直线用），忽略 vy、wz */
    SWERVE_MODE_LOCK_Y      /* 四个舵向锁在 90°，只响应 vy（横移用），忽略 vx、wz */
} SwerveMode;

/**
 * 遥控器接口（整个接口可选）。
 * 接入后，每个周期都会调用 read：
 *   返回 true  -> 本周期使用遥控器给的指令，Swerve_SetCommand 的指令被忽略
 *   返回 false -> 遥控器不接管，使用 Swerve_SetCommand 的指令
 * 这样可以实现「遥控器随时抢过自动程序的控制权」。
 */
typedef struct {
    /**
     * 读取遥控器。
     * @param cmd  输出：已经换算成 m/s、rad/s 的速度指令。
     *             摇杆死区、通道映射、最大速度比例都在这个函数里做。
     * @param mode 输出：运动模式（比如由遥控器上的拨杆决定）
     * @return true  = 遥控器在线，且使能开关拨到了「手动接管」
     *         false = 遥控器失联或没有接管（失联时一定要返回 false，
     *                 否则会一直执行最后一次的摇杆值）
     * 填 NULL = 没有遥控器。
     */
    bool  (*read)(void *ctx, SwerveTwist *cmd, SwerveMode *mode);
    void  *ctx;
} SwerveRemoteIf;

/**
 * 激光测距接口（单点测距，可选，共 SWERVE_RANGE_NUM 路）。
 * 本文件不主动使用激光数据，只提供 Swerve_GetRange 让你读取。
 * 典型用法是在 cmd_hook 里读距离，再决定要不要减速 / 停车 / 对齐。
 */
typedef struct {
    /**
     * @param dist_m 输出：测到的距离 m
     * @return 数据是否有效（超量程、掉线时返回 false）
     * 填 NULL = 这一路没接。
     */
    bool  (*read)(void *ctx, float *dist_m);
    void  *ctx;
} SwerveRangeIf;

/** 位姿：车在场地坐标系里的位置和朝向 */
typedef struct {
    float x;    /* m */
    float y;    /* m */
    float yaw;  /* rad，逆时针为正 */
} SwervePose;

/**
 * 定位接口（可选）：激光雷达、码盘、视觉、全场定位等任何能给出位姿的来源。
 * 和激光一样，本文件不主动使用，只提供 Swerve_GetPose 让上层或 cmd_hook 读取。
 */
typedef struct {
    /**
     * @param pose 输出：当前位姿
     * @return 数据是否有效
     * 填 NULL = 没有定位。
     */
    bool  (*get_pose)(void *ctx, SwervePose *pose);
    void  *ctx;
} SwerveLocalizerIf;

struct SwerveChassis;   /* 前向声明，cmd_hook 的参数要用到 */

/** 全部硬件接口的集合。建议先 memset 清零，再填你用到的项 */
typedef struct {
    SwerveSteerIf     steer[SWERVE_WHEEL_NUM];   /* 【必填】四个舵向电机，顺序和轮位一致 */
    SwerveDriveIf     drive[SWERVE_WHEEL_NUM];   /* 【必填】四个驱动电机，顺序和轮位一致 */

    /**
     * 【必填】微秒时基：返回从某个固定时刻起经过的微秒数。
     * 用来计算每个周期的实际间隔 dt。
     * 允许 32 位回绕（约 71 分钟溢出一次），内部已经处理。
     * 精度不够（例如只有毫秒）也能用：返回 毫秒数 × 1000 即可，
     * 但这时控制周期最好不要快于 1 ms，否则 dt 会经常算出 0。
     */
    uint32_t        (*get_us)(void);

    SwerveImuIf       imu;                       /* 【可选】陀螺仪 */ 
    SwerveRemoteIf    remote;                    /* 【可选】遥控器 */
    SwerveRangeIf     range[SWERVE_RANGE_NUM];   /* 【可选】激光测距 */ 
    SwerveLocalizerIf localizer;                 /* 【可选】定位 */

    /**
     * 【可选】指令钩子：留给你插入自己逻辑的地方。
     *
     * 每个周期（仅 READY 状态）在「限幅和加速度限制之后、解算之前」调用一次。
     * 你可以直接修改 *cmd，改完的值就是本周期真正执行的速度。
     * 例：前方激光小于 0.1 m 时把 cmd->vx 清零（防撞）；
     *     或者根据定位误差叠加一个修正速度（自动对位）。
     *
     * @param chassis 底盘对象，可用 Swerve_GetRange / Swerve_GetPose / Swerve_GetYaw 等读数据
     * @param cmd     本周期的速度指令。所在坐标系由当前模式决定：
     *                FIELD 模式下是场地系，其余模式是车体系
     * @param ctx     就是下面的 cmd_hook_ctx
     *
     * 注意：这里的修改不再经过加速度限制，突然清零会急停。
     */
    void            (*cmd_hook)(struct SwerveChassis *chassis, SwerveTwist *cmd, void *ctx);
    void             *cmd_hook_ctx;

    /**
     * 【可选】安全钩子：防撞限速等「最后一道」限制。
     *
     * 每个周期（仅 READY 状态）在「场地系 → 车体系转换之后、解算之前」调用一次，
     * 所以 *cmd 永远是车体系（和装在车身上的激光方向一致），不管当前是什么模式。
     * 在 cmd_hook 之后执行，cmd_hook 的修改也会被它限制。
     * 只应该减小速度，不要加速度（这里的修改不经过加速度限制）。
     */
    void            (*safety_hook)(struct SwerveChassis *chassis, SwerveTwist *cmd, void *ctx);
    void             *safety_hook_ctx;
} SwerveHw;

/* ============================================================================
 *  配置参数
 *  用 Swerve_DefaultConfig 生成一份默认值，再改你关心的项。
 *  带「<=0 不限 / 不检查」的参数，填 0 就是关闭该功能。
 * ========================================================================== */
typedef struct {
    /* ---- 几何 ---- */
    SwerveWheelPos wheel_pos[SWERVE_WHEEL_NUM]; /* 各轮相对旋转中心的安装位置 m */

    /* ---- 速度上限：对指令做限幅，超过的部分直接截掉 ---- */
    float max_vx;               /* 前后速度上限 m/s，<=0 不限 */
    float max_vy;               /* 左右速度上限 m/s，<=0 不限 */
    float max_wz;               /* 旋转角速度上限 rad/s，<=0 不限 */
    float max_wheel_speed;      /* 单个轮子的线速度上限 m/s，<=0 不限。
                                   应填电机实际能达到的最高轮速。边走边转时
                                   某个轮子可能超过它，此时四轮等比例降速 */

    /* ---- 加速度限制：让速度指令平滑变化，防止打滑、翘头和电流冲击 ---- */
    float max_accel;            /* 平移加速度上限 m/s²，<=0 不限 */
    float max_ang_accel;        /* 旋转角加速度上限 rad/s²，<=0 不限 */

    /* ---- 停车判定：指令小于下面两个阈值就当作「要求停车」 ---- */
    float stop_lin_th;          /* 平移阈值 m/s：|vx|、|vy| 都小于它 */
    float stop_ang_th;          /* 旋转阈值 rad/s：且 |wz| 小于它 */

    /* ---- 停车锁死（X 形）---- */
    bool  park_enable;          /* true：停稳后把四个舵向摆成 X 形，防止被推动
                                   false：停车后舵向保持原方向 */
    float park_delay_s;         /* 停稳持续多久后才摆 X 形 s。
                                   太短会在走走停停时频繁转舵向 */
    float park_speed_th;        /* 四个轮子实际速度都低于它才算「停稳」 m/s */

    /* ---- 余弦补偿 ---- */
    bool  cos_scale_enable;     /* true：舵向还没转到位时，轮速乘以 cos(舵角误差)。
                                   误差 0° 时全速，误差 90° 时轮速为 0。
                                   作用：轮子方向不对时不使劲，减少侧滑和走偏 */

    /* ---- 指令超时（看门狗）---- */
    float cmd_timeout_s;        /* Swerve_SetCommand 超过这么久没被调用，指令自动清零 s。
                                   防止上位机死机 / 断线后车按最后的指令一直跑。
                                   <=0 不检查（指令一直有效）。
                                   上位机发送周期应明显小于这个值 */

    /* ---- 过流保护 ---- */
    float overcurrent_limit;    /* 驱动电流上限，单位和 get_current 的返回值一致。
                                   <=0 不检查（默认关闭） */
    float overcurrent_time_s;   /* 电流「连续」超限这么久才判为故障 s。
                                   期间只要有一个周期恢复正常，计时就清零 */
} SwerveConfig;

/* ============================================================================
 *  状态与故障
 * ========================================================================== */

/**
 * 底盘状态机：
 *
 *   上电 --> INIT --(全部电机在线)--> READY --(掉线 / 过流)--> FAULT
 *             ^                                                  |
 *             +---------------- Swerve_ClearFault ---------------+
 */
typedef enum {
    SWERVE_STATE_INIT = 0,  /* 等待全部电机在线。驱动卸力，舵向不发指令 */
    SWERVE_STATE_READY,     /* 正常运行，执行速度指令 */
    SWERVE_STATE_FAULT      /* 故障。驱动和舵向都卸力，不会自动恢复，
                               排除问题后调用 Swerve_ClearFault */
} SwerveState;

/* 故障码：按位表示，可以同时存在多个，用 & 判断。例：
 *   if (Swerve_GetFault(&chassis) & SWERVE_FAULT_OVERCURRENT) { ... }        */
#define SWERVE_FAULT_NONE           0x00u   /* 无故障 */
#define SWERVE_FAULT_STEER_OFFLINE  0x01u   /* 有舵向电机掉线 */
#define SWERVE_FAULT_DRIVE_OFFLINE  0x02u   /* 有驱动电机掉线 */
#define SWERVE_FAULT_OVERCURRENT    0x04u   /* 驱动电机持续过流 */

/**
 * 底盘对象：保存一台车的全部配置和运行状态。
 * 定义成全局或静态变量（不要放在任务栈上，它有几百字节）。
 * 成员可以在调试器里观察，但程序里请通过下面的函数访问，不要直接改。
 */
typedef struct SwerveChassis {
    SwerveConfig     cfg;       /* 配置（Init 时拷贝进来的副本） */
    SwerveHw         hw;        /* 硬件接口（Init 时拷贝进来的副本） */
    SwerveKinematics kin;       /* 运动学对象 */

    SwerveState state;          /* 当前状态 */
    uint32_t    fault;          /* 故障码（SWERVE_FAULT_xxx 的按位或） */

    SwerveTwist cmd;            /* Swerve_SetCommand 最近一次给的指令 */
    SwerveMode  cmd_mode;       /* 以及它的模式 */
    float       cmd_age_s;      /* 距离上次 Swerve_SetCommand 过了多久，用于超时判断 */

    SwerveTwist ramped;         /* 经过限幅和加速度限制后的指令（平滑后的速度） */
    SwerveTwist odom;           /* 正解得到的实际底盘速度（车体系） */

    SwerveWheelState meas[SWERVE_WHEEL_NUM];    /* 各轮实际状态（本周期读到的反馈） */
    SwerveWheelState target[SWERVE_WHEEL_NUM];  /* 各轮目标状态（本周期发给电机的值） */ 
    float lock_angle[SWERVE_WHEEL_NUM];         /* X 形锁死时各轮的舵角，Init 时算好 */

    float    yaw_zero;          /* 场地系零点：陀螺仪读数减去它才是场地系朝向 */
    float    stop_time_s;       /* 已经停稳了多久，用于判断何时摆 X 形 */
    float    overcurrent_s;     /* 已经连续过流了多久 */
    uint32_t last_us;           /* 上一次 Update 的时间戳 */
    bool     time_valid;        /* last_us 是否有效（第一次 Update 之前为 false） */
    bool     parked;            /* 是否已经摆成 X 形 */
    float    dt;                /* 本周期的时间间隔 s */
} SwerveChassis;  

/* ============================================================================
 *  函数
 * ========================================================================== */

/**
 * @brief  生成一份默认配置
 * @param  cfg       输出
 * @param  wheelbase 前后轮距 m
 * @param  track     左右轮距 m
 * @note   轮位按矩形布局生成（0 左前、1 右前、2 右后、3 左后）。
 *         默认值：最高 3 m/s、4 rad/s，单轮 4 m/s，加速度 3 m/s²、10 rad/s²，
 *         停稳 2 s 后摆 X 形，指令超时 0.1 s，过流保护关闭。
 *         这些只是起步用的数值，请按你的车调整。
 */
void Swerve_DefaultConfig(SwerveConfig *cfg, float wheelbase, float track);

/**
 * @brief  初始化（上电调用一次，在第一次 Swerve_Update 之前）
 * @param  chassis 底盘对象
 * @param  cfg     配置，内部会拷贝一份，调用后可以释放
 * @param  hw      硬件接口，内部会拷贝一份，调用后可以释放
 *                 （但各个 ctx 指向的对象必须一直有效）
 * @return true  成功，状态为 INIT
 *         false 失败：指针为空、必填接口有 NULL、或轮位非法。
 *               失败后不要调用 Swerve_Update。
 */
bool Swerve_Init(SwerveChassis *chassis, const SwerveConfig *cfg, const SwerveHw *hw);

/**
 * @brief  下发速度指令（上位机 / 自动程序用）
 * @param  cmd  期望速度。坐标系由 mode 决定
 * @param  mode 运动模式
 * @note   需要持续调用：超过 cfg.cmd_timeout_s 没有新指令，速度会自动清零。
 *         想停车就发全零的指令，或者干脆不发。
 * @note   遥控器接管期间（remote.read 返回 true），这里的指令不生效。
 * @note   如果和 Swerve_Update 不在同一个任务 / 中断里调用，
 *         需要在外面加临界区保护（否则可能读到写了一半的指令）。
 */
void Swerve_SetCommand(SwerveChassis *chassis, const SwerveTwist *cmd, SwerveMode mode);

/**
 * @brief  周期调用：读反馈、解算、下发。整套代码的「主循环」
 * @note   放在固定周期的任务里，建议 1 kHz，至少 200 Hz。
 *         周期不需要严格准确，内部用 get_us 计算实际 dt。
 */
void Swerve_Update(SwerveChassis *chassis);

/**
 * @brief  清除故障，回到 INIT 重新等待电机在线
 * @note   只清标志，不解决问题。如果电机仍然掉线会停在 INIT；
 *         如果仍然过流，回到 READY 后会再次计时并报故障。
 */
void Swerve_ClearFault(SwerveChassis *chassis);

/**
 * @brief  把当前车头方向设为场地坐标系的 0°（FIELD 模式用）
 * @note   通常在比赛开始、车摆正之后调用一次。无陀螺仪或数据无效时不起作用。
 */
void Swerve_ZeroYaw(SwerveChassis *chassis);

/** 读取当前状态（INIT / READY / FAULT） */
SwerveState Swerve_GetState(const SwerveChassis *chassis);

/** 读取故障码（SWERVE_FAULT_xxx 的按位或），无故障时为 0 */
uint32_t    Swerve_GetFault(const SwerveChassis *chassis);

/**
 * @brief  读取正解得到的实际底盘速度（车体系）
 * @note   可以发给上位机做里程计。每次 Swerve_Update 更新一次。
 */
SwerveTwist Swerve_GetOdomTwist(const SwerveChassis *chassis);

/**
 * @brief  读陀螺仪偏航角（已减去 Swerve_ZeroYaw 设的零点）
 * @param  yaw 输出：rad
 * @return 数据是否有效（没接陀螺仪或未就绪时返回 false，yaw 不被修改）
 */
bool Swerve_GetYaw(const SwerveChassis *chassis, float *yaw);

/**
 * @brief  读第 index 路激光测距
 * @param  index  0 ~ SWERVE_RANGE_NUM-1
 * @param  dist_m 输出：距离 m
 * @return 数据是否有效（index 越界、这一路没接、或传感器报无效时返回 false）
 */
bool Swerve_GetRange(const SwerveChassis *chassis, int index, float *dist_m);

/**
 * @brief  读定位
 * @param  pose 输出：位姿
 * @return 数据是否有效（没接定位或定位报无效时返回 false）
 */
bool Swerve_GetPose(const SwerveChassis *chassis, SwervePose *pose);

#ifdef __cplusplus
}
#endif

#endif /* SWERVE_CHASSIS_H */
