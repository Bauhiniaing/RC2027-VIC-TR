/**
 * @file  app_main.c
 * @brief 测试程序：闭环控制 + 每 0.5 秒打印电机状态到 USB 虚拟串口。
 *
 * 控制在 TIM6 的 1ms 中断里跑（app_1ms_tick），主循环只负责打印。
 * 默认一个电机都不控制、不发任何控制帧。要测试就改 test_start() 里的内容，
 * ⚠ 先把电机架空再测！
 */
#include "app_main.h"
#include "main.h"
#include "bsp_fdcan.h"
#include "dji_motor.h"
#include "motor_cfg.h"
#include "motor_ctrl.h"
#include "lcd.h"
#include "vofa.h"
#include "bsp_crsf.h"
#include "bsp_imu.h"
#include "DM_Motor.h"
#include "vesc.h"
#include "bsp_photo.h"
#include "bsp_lcd_key.h"
#include "ui_lcd.h"
#include "steer_home.h"
#include "arm.h"
#include "unitree_motor.h"
#include "swerve_hw_adapter.h"
#include <stdio.h>
#include <math.h>

#define PRINT_PERIOD_MS 500  /* 打印 2Hz */
#define TLM_PERIOD_MS   500  /* 回传遥控器 2Hz */

/* 1 = 用 VOFA+ 看波形调参（串口发二进制波形，状态表不再打印）；0 = 串口打印状态表 */
#define USE_VOFA        0   /* 0 = 串口每 500ms 打印电机状态文本；1 = VOFA+ 波形 */
#define VOFA_MOTOR      MOTOR_M3508_1  /* 开机默认看哪个电机，VOFA+ 里发 m=<下标> 可以换 */

extern TIM_HandleTypeDef htim6;  /* CubeMX 生成在 main.c，1kHz 控制定时器 */

static volatile uint8_t s_ready;  /* 初始化完成前中断里不做控制 */

/* 舵轮底盘：遥控器 → 解算 → 3508 舵向 + U10 驱动。舵向光电回正完成后才开始跑 */
static SwerveChassis s_chassis;
static volatile uint8_t s_swerve_ok;
static volatile uint8_t s_swerve_started;   /* 1 = 回正完成，底盘已经开始跑 */

/* 在这里写要测试的电机，单位都是输出轴的 */
/* ---------------- 宇树 8010 上电自转测试 ----------------
 * 1 = 上电后 ID 为 UNITREE_TEST_ID 的电机以输出轴 UNITREE_TEST_SPD 匀速转；0 = 关
 * 这个 ID 必须在 unitree_motor.c 的登记表里，否则无效。
 * 收到第一帧反馈之前驱动只发卸力帧，所以电机一连上就开始转。⚠ 先架空！测完改回 0 */
#define UNITREE_TEST_ENABLE  0
#define UNITREE_TEST_ID      0      /* 测哪个 ID 的电机 */
#define UNITREE_TEST_SPD     2.0f   /* 输出轴 rad/s（约 19 rpm），负数反转 */

/* ---------------- 达妙上电自转测试（查接线用） ----------------
 * 1 = 上电后 ID1(4340) 和 ID2(4310) 以 DM_TEST_SPD 匀速转；0 = 关
 * 电机使能完成（进入 RUN）后才会真正转。⚠ 先架空！测完改回 0 */
#define DM_TEST_ENABLE       0
#define DM_TEST_SPD          2.0f   /* 输出轴 rad/s，负数反转 */

/* ---------------- 角度环测试：8010 ID0 + 4340 ID1 + 4310 ID2 ----------------
 * 1 = 三台电机在 0° 和 ANGLE_TEST_DEG 之间来回转，每 ANGLE_TEST_PERIOD_MS 换一次目标；
 *     开了它，上面两个速度测试自动不生效。0 = 关
 * 0° = 上电位置。每次换目标前打印一行：各电机误差和是否到位。⚠ 先架空！测完改回 0 */
#define ANGLE_TEST_ENABLE    0

/* ---------------- 机械臂 (见 arm.h) ----------------
 * 1 = 启用：串口每 500ms 打印一行 [ARM]/[ARM-CAL]（代替电机状态表）；
 *     右摇杆点动末端（右推 = x 前伸，前推 = y 上升），按键 1 打印一行示教点位 [TEACH]。
 * arm.c 里 ARM_CALIBRATED = 0 时臂不会动，只打印标定数据。⚠ 第一次动先在空旷处、速度调小 */
#define ARM_ENABLE           1
#define ARM_JOG_MAX_MM_S     80.0f   /* 摇杆推满时末端速度 */
#define ARM_JOG_DEADBAND     0.08f
#define ANGLE_TEST_DEG       90.0f  /* 输出轴 度 */
#define ANGLE_TEST_SPD       2.0f   /* 转动速度 rad/s (输出轴) */
#define ANGLE_TEST_PERIOD_MS 3000U

static void test_start(void)
{
#if UNITREE_TEST_ENABLE && !ANGLE_TEST_ENABLE
    unitree_set_speed(UNITREE_TEST_ID, UNITREE_TEST_SPD);
#endif
    /* 2006 ID1 接 CAN2：输出轴转到 90°，限速 30 rpm。⚠ 板子要接电池供电，只插 USB 时 CAN 发不出去 */
    // motor_ctrl_set_pos(MOTOR_M2006_1, 90.0f, 30.0f);
    // motor_ctrl_set_speed(MOTOR_M2006_1, 60.0f); 
    /* 3508 调参：开机不动，在 VOFA+ 里发 spd=30 / pos=90 控制。3508 参数是借用 2006 的，先架空！ */
    // motor_ctrl_set_pos(MOTOR_M3508_1, 90.0f, 30.0f);

    /* 例子（去掉注释再用）：
     * motor_ctrl_set_speed(MOTOR_M3508_1, 60.0f);          // 3508 输出轴 60 rpm
     * motor_ctrl_set_pos(MOTOR_M2006_1, 90.0f, 30.0f);     // 2006 输出轴转到 90°，限速 30 rpm
     * motor_ctrl_set_open(MOTOR_M3508_2, 500);             // 直接给 500 电流
     */
}

/* ---------------- 遥控器测试：左摇杆前后 → U10(VESC) ----------------
 * 推得越多转得越快，回中停；遥控器失控时摇杆返回 0，电机停。
 * 3508 ID1 现在是舵向电机，由 steer_home.c 上电回正，摇杆不再控制它。
 * ⚠ 先把电机架空，最大速度先设小，确认方向和响应正常再加。 */
#define RC_TEST_ENABLE      0
#define RC_TEST_PERIOD_MS   10       /* 100Hz 更新目标值 */
#define RC_U10_MAX_ERPM     10000.0f /* 左摇杆推满时 U10 的电转速 ERPM（VESC 斜坡 10000 ERPM/s） */

static void rc_test(void)
{
    rc_sticks_t sk = crsf_get_sticks();  /* 前推为正，-1 ~ +1，失控全 0 */

    vesc_set_erpm(sk.ly * RC_U10_MAX_ERPM);

#if ARM_ENABLE
    /* 右摇杆点动机械臂末端；失控时摇杆全 0 → 停 */
    float vx = fabsf(sk.rx) > ARM_JOG_DEADBAND ? sk.rx * ARM_JOG_MAX_MM_S : 0.0f;
    float vy = fabsf(sk.ry) > ARM_JOG_DEADBAND ? sk.ry * ARM_JOG_MAX_MM_S : 0.0f;
    arm_jog(vx, vy);

    /* 按键 1 按下沿：打印示教点 */
    static int last_k1;
    int k1 = crsf_get_button(1);
    if (k1 && !last_k1) arm_teach();
    last_k1 = k1;
#endif
    /* 3508 ID1 归 steer_home 管，这里不再用摇杆控制它 */
    vesc_set_erpm_all(sk.ly * RC_U10_MAX_ERPM);
}

__attribute__((unused)) static void print_motors(void)
{
    uint32_t now = HAL_GetTick();
    printf("\r\n==== t=%lu ms ====\r\n", (unsigned long)now);

    for (int b = 1; b <= 3; b++) {
        FDCAN_HandleTypeDef *h = (b == 1) ? &hfdcan1 : (b == 2) ? &hfdcan2 : &hfdcan3;
        const bsp_fdcan_stat_t *s = bsp_fdcan_get_stat(h);
        printf("CAN%d rx=%lu tx=%lu tx_fail=%lu busoff=%lu\r\n", b,
               (unsigned long)s->rx_cnt, (unsigned long)s->tx_cnt,
               (unsigned long)s->tx_fail_cnt, (unsigned long)s->bus_off_cnt);
    }

    static const char *const k_mode[] = { "off", "open", "spd", "pos" };
    printf("%-10s %-6s bus id  %-4s %-3s %-4s %5s %6s %6s %4s %10s %9s\r\n",
           "name", "type", "st", "en", "mode", "ecd", "rpm", "cur", "T", "out_deg", "out_rpm");
    for (int i = 0; i < dji_motor_count(); i++) {
        const dji_motor_cfg_t *c = dji_motor_cfg(i);
        const dji_motor_t     *m = dji_motor_get(i);
        if (!dji_motor_is_online(i) && motor_ctrl_mode(i) == MOTOR_MODE_OFF) continue;  /* 没接也没用的不打印 */
        printf("%-10s %-6s  %d  %d  %-4s %-3s %-4s %5u %6d %6d %4u %10.2f %9.2f\r\n",
               c->name, dji_motor_type_name(c->type), bsp_fdcan_index(c->hcan), c->esc_id,
               dji_motor_is_online(i) ? "ON" : "--",
               dji_motor_is_active(i) ? "Y" : "-",
               k_mode[motor_ctrl_mode(i)],
               m->ecd, m->speed_rpm, m->current, m->temperature, m->out_angle_deg, m->out_speed_rpm);
    }

    /* 达妙电机(FDCAN3): 查"不转"时看这里
     *   pwr : PROBE=一直没收到反馈  CLR/ZERO/EN=卡在上电流程  RUN=已使能在发控制帧
     *   st  : 反馈状态码 1=使能 0=失能 8=过压 9=欠压 A=过流 B=MOS过温 C=线圈过温 D=通信丢失 E=过载
     *   rx  : 距离上次收到反馈多少 ms (never = 从没收到过)
     *   mode/pmax/vmax/tmax : 从电机读回的寄存器, mode 应为 1(MIT); 0xFF/0 = 没读到 */
    /* 宇树 8010: err 0=正常 1=过热 2=过流 3=过压 4=编码器; to=没回反馈次数 */
    for (int b = 0; b < UNITREE_BUS_NUM; b++) {
        const unitree_bus_stat_t *us = unitree_bus_stat((unitree_bus_t)b);
        printf("485_%d tx=%lu rx=%lu crc=%lu uart_err=%lu\r\n", b + 1, (unsigned long)us->tx_frames,
               (unsigned long)us->rx_frames, (unsigned long)us->crc_err, (unsigned long)us->uart_err);
    }
    printf("unitree unknown_id=%lu\r\n", (unsigned long)unitree_unknown_id_cnt);
    for (uint8_t i = 0; i <= UNITREE_ID_MAX; i++) {
        const unitree_motor_t *u = unitree_get(i);
        if (u == NULL) continue;   /* 没登记的 ID */
        printf("%-6s %s id%u T%3d err%u to=%-6lu deg%9.2f rad/s%7.2f Nm%6.2f\r\n",
               unitree_cfg(i)->name, unitree_is_online(i) ? "ON" : "--", unitree_cfg(i)->id,
               u->temp, u->merror, (unsigned long)u->timeout_cnt, u->out_deg, u->out_rad_s, u->out_Nm);
    }

    static const char *const k_pwr[] = { "PROBE", "CLR", "ZERO", "EN", "RUN" };
    printf("DM tx_drop=%lu unknown_id=%lu\r\n",
           (unsigned long)DM_Motor_TxDropCnt, (unsigned long)DM_Motor_UnknownIdCnt);
    printf("id type  pwr   st  rx(ms) mode  pmax  vmax  tmax   deg     rad/s  Nm\r\n");
    for (uint8_t id = DM_Motor_ID_MIN; id <= DM_Motor_ID_MAX; id++) {
        const DM_Motor_t *d = DM_Motor_GetMotor(id);
        if (d == NULL) continue;
        char rx[12];
        if (d->rx_tick == 0) snprintf(rx, sizeof(rx), "never");
        else snprintf(rx, sizeof(rx), "%lu", (unsigned long)(now - d->rx_tick));
        printf("%2u %-5s %-5s %X  %6s 0x%02lX %5.1f %5.1f %5.1f %7.1f %6.2f %5.2f\r\n",
               d->id, d->type == DM_J4310 ? "4310" : "4340",
               d->power_state <= DM_Motor_PWR_RUN ? k_pwr[d->power_state] : "?",
               d->state, rx, (unsigned long)d->ctrl_mode_read,
               d->pmax_read, d->vmax_read, d->tmax_read,
               d->position * 57.2957795f, d->speed, d->torque);
    }
}

/* 屏幕：开机画一次固定内容 */
static void lcd_draw_static(void)
{
    LCD_Fill(0, 0, LCD_W, LCD_H, BLACK);
}

/* 屏幕：周期刷新的内容（只重画数字，不清屏，避免闪烁） */
static void lcd_draw_status(void)
{
    uint32_t t = HAL_GetTick() / 1000;
    LCD_Printf(4, 4, WHITE, BLACK, 16, "up %02lu:%02lu:%02lu",
               (unsigned long)(t / 3600), (unsigned long)(t / 60 % 60), (unsigned long)(t % 60));

    for (int b = 1; b <= 3; b++) {
        FDCAN_HandleTypeDef *h = (b == 1) ? &hfdcan1 : (b == 2) ? &hfdcan2 : &hfdcan3;
        const bsp_fdcan_stat_t *s = bsp_fdcan_get_stat(h);
        LCD_Printf(4, 6 + b * 20, s->bus_off_cnt ? RED : GREEN, BLACK, 16,
                   "CAN%d rx%-8lu tx%-8lu", b, (unsigned long)s->rx_cnt, (unsigned long)s->tx_cnt);
    }

    int online = 0;
    for (int i = 0; i < dji_motor_count(); i++) online += dji_motor_is_online(i);
    LCD_Printf(4, 90, online ? GREEN : YELLOW, BLACK, 24, "motor %2d/%-2d", online, dji_motor_count());

    /* 遥控器：连上显示绿色 + 上行链路质量 + 前 4 路通道(us)；失控显示红色 */
    const crsf_link_t *lk = crsf_get_link();
    const crsf_stat_t *st = crsf_get_stat();
    if (crsf_is_connected()) {
        LCD_Printf(4, 120, GREEN, BLACK, 16, "RC OK  LQ%3u%% -%3udBm   ", lk->up_lq, lk->up_rssi1);
    } else {
        LCD_Printf(4, 120, RED, BLACK, 16, "RC LOST rx%-8lu crc%-5lu",
                   (unsigned long)st->rx_bytes, (unsigned long)st->crc_err);
    }
    /* 底盘（左）：一句话说明现在为什么不动 / 在跑什么模式
     *   WAIT HOME     舵向还在光电回正
     *   NO 3508 w1    舵向电机没反馈
     *   NO VESC FB w1 收不到 VESC 状态帧 → VESC Tool 打开 CAN Status 1，或 SWERVE_DRIVE_USE_FB 改 0
     *   SW1=x need 2  拨杆 1 没拨到接管档
     *   RC LOST       遥控器失联
     *   RUN ROBOT     正在遥控（SW2 选模式）
     *   FAULT fXX     01 舵向掉线 02 驱动掉线，要重新上电 */
    {
        char d[24];
        int lv = s_swerve_ok ? SwerveAdapter_Diag(&s_chassis, s_swerve_started, d, sizeof(d))
                             : (snprintf(d, sizeof(d), "INIT FAILED"), 2);
        LCD_Printf(4, 140, lv == 0 ? GREEN : lv == 1 ? YELLOW : RED, BLACK, 16, "%-19s", d);
    }
    /* 右：回正没完成显示回正状态；完成后显示右前轮 目标 t / 实际 m 舵角（底盘坐标，°） */
    if (steer_home_state() == HOME_FAIL)
        LCD_Printf(164, 140, RED, BLACK, 16, "HM FAIL%u   ", steer_home_fail_code());
    else if (steer_home_state() == HOME_DONE)
        LCD_Printf(164, 140, CYAN, BLACK, 16, "t%+4.0f m%+4.0f",
                   s_chassis.target[SWERVE_LCD_WHEEL].angle * 57.2957795f,
                   s_chassis.meas[SWERVE_LCD_WHEEL].angle * 57.2957795f);
    else
        LCD_Printf(164, 140, YELLOW, BLACK, 16, "HM %-5s    ", steer_home_state_name());
    /* 换算后的摇杆：前推、右推都应该是正数，用来核对方向 */
    rc_sticks_t sk = crsf_get_sticks();
    LCD_Printf(4, 160, CYAN, BLACK, 16, "L%+5.2f %+5.2f R%+5.2f %+5.2f ", sk.lx, sk.ly, sk.rx, sk.ry);
    /* 拨杆档位(0/1/2) + 6 个按键(1 = 按下)，用来核对新遥控器 */
    LCD_Printf(4, 174, CYAN, BLACK, 16, "SW %d %d  KEY %d%d%d%d%d%d   ",
               crsf_get_sw1(), crsf_get_sw2(),
               crsf_get_button(1), crsf_get_button(2), crsf_get_button(3),
               crsf_get_button(4), crsf_get_button(5), crsf_get_button(6));

    /* 陀螺仪：在线显示 roll/pitch/yaw；离线显示收到的字节数和 CRC 错，用来查接线 */
    const imu_stat_t *is = imu_get_stat();
    if (imu_is_online()) {
        LCD_Printf(4, 190, GREEN, BLACK, 16, "IMU R%+6.1f P%+6.1f Y%+6.1f ",
                   imu_roll_deg(), imu_pitch_deg(), imu_yaw_deg());
    } else {
        LCD_Printf(4, 190, RED, BLACK, 16, "IMU LOST b%-7lu crc%-6lu",
                   (unsigned long)is->bytes, (unsigned long)is->crc_err);
    }

    /* 驱动 VESC（右前轮）：set = 正在发给它的 ERPM（斜坡后），fb = 它回报的 ERPM，"--" = 收不到状态帧
     *   推摇杆 set 不变 → 底盘没接管（看上面一行）；set 变了 fb 不跟 → VESC 那边的问题（ID/模式/限流/ERPM 太低启动不了） */
    {
        float fb;
        uint8_t vi = (uint8_t)VESC_U10_2;
        if (vesc_get_erpm(vi, &fb))
            LCD_Printf(4, 210, GREEN, BLACK, 16, "V32 set%+7.0f fb%+7.0f  ", vesc_get_out_erpm(vi), fb);
        else
            LCD_Printf(4, 210, YELLOW, BLACK, 16, "V32 set%+7.0f fb --      ", vesc_get_out_erpm(vi));
    }

    /* 光电对比（挡住时变黄）：
     *   E13 中断：第 2 个数=当前是否挡住  hit=有效触发次数  edge=中断总次数（比 hit 多 = 有抖动）
     *   E9  轮询：第 2 个数=消抖后状态    hit=遮挡次数 */
    /* 屏幕是 280x240 横屏，下面没地方了，放在第一行和 motor 行的右边空白处；次数只显示后 3 位 */
    const photo_t *pe = photo_exti(), *pp = photo_poll();
    LCD_Printf(104, 4, pe->state ? YELLOW : WHITE, BLACK, 16, "E13 %d h%-3lu e%-3lu",
               pe->state, (unsigned long)(pe->hits % 1000), (unsigned long)(pe->edges % 1000));
    LCD_Printf(148, 94, pp->state ? YELLOW : WHITE, BLACK, 16, "E9  %d h%-3lu",
               pp->state, (unsigned long)(pp->hits % 1000));
}

void app_init(void)
{
    crsf_init();      /* ELRS 接收机：UART7 PE7/PE8 */
    photo_init();     /* 光电 PE13 / PE9 */
    imu_init();       /* HiPNUC 陀螺仪：USART10，见 User/imu/imu_uart.h */
    bsp_fdcan_init();
    int err = dji_motor_init();
    motor_ctrl_init();
    unitree_init();   /* 宇树 8010：板载 485 USART2 / USART3，见 unitree_motor.h */
#if ARM_ENABLE
    arm_init();       /* 机械臂：8010 方案 B 零点，必须在 unitree_init() 之后 */
#endif

    LCD_Init();
    lcd_key_init();   /* 屏幕五向键：PA5 ADC1_INP19，ADC 由 CubeMX 初始化 */
    ui_init();        /* 多页面显示，五向键切页，见 ui_lcd.h */

    HAL_Delay(1500);  /* 等电脑把 USB 串口枚举好，不然开机信息看不到 */
    printf("\r\nH7_TR boot, SYSCLK=%lu MHz\r\n", (unsigned long)(HAL_RCC_GetSysClockFreq() / 1000000));
    printf("dji motors in table: %d, config errors: %d\r\n", dji_motor_count(), err);
    for (int i = 0; i < err; i++) {
        const char *e = dji_motor_cfg_error(i);
        if (e) printf("  CFG ERROR: %s\r\n", e);
    }

    vofa_init(VOFA_MOTOR);
    test_start();
    steer_home_start();   /* 3508 ID1 上电回正（光电见 STEER_HOME_USE_EXTI），见 steer_home.h */
    s_swerve_ok = SwerveAdapter_Init(&s_chassis);   /* 内部会 vesc_init() 挂 VESC 反馈 */
    if (!s_swerve_ok) printf("SwerveAdapter_Init failed!\r\n");
    s_ready = 1;

    if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK) {
        printf("TIM6 start failed!\r\n");
        Error_Handler();
    }
}

/* 1ms 调一次（在中断里），F4 里 TIM3 中断那段 */
void app_1ms_tick(void)
{
    if (!s_ready) return;
    photo_tick_1ms();
    /* 底盘必须在 motor_ctrl_update / vesc_update 之前：本周期算出的目标本周期就发出去。
     * 回正完成前不跑，避免和 steer_home 抢 3508 */
    if (s_swerve_ok && steer_home_state() == HOME_DONE) {
        static uint8_t started;
        if (!started) { SwerveAdapter_Start(); started = 1; s_swerve_started = 1; }   /* 换成转向用的加速度 */
        Swerve_Update(&s_chassis);
    }
    motor_ctrl_update();
    vesc_update();
    unitree_tick_1ms();
    vofa_sample_isr();
}

/* HAL 定时器回调，以后其他定时器的中断也写在这里 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6) {
        app_1ms_tick();
    }
}

void app_loop(void)
{
    static uint32_t last_print, last_tlm, last_rc;
    uint32_t now = HAL_GetTick();
    ui_poll(now);     /* 屏幕按键 + 页面刷新 */
#if ANGLE_TEST_ENABLE
    {
        /* 每圈都设一次目标(目标不变时只是查表); 原因同下面达妙速度测试 */
        static uint32_t sw_tick;
        static uint8_t  at_far;
        if (now - sw_tick >= ANGLE_TEST_PERIOD_MS) {
            float tgt = at_far ? ANGLE_TEST_DEG : 0.0f;
            if (sw_tick != 0U) {
                /* 换目标前打印本段结果: 误差(度)、是否到位 */
                printf("[ANGLE] tgt %.1f | 8010 err %+.2f %s | 4340 err %+.2f %s | 4310 err %+.2f %s\r\n",
                       tgt,
                       unitree_angle_deg(0) - tgt, unitree_is_reached(0, 1.0f) ? "OK" : "--",
                       DM_Motor_GetAngle(1) - tgt, DM_Motor_IsReached(1) ? "OK" : "--",
                       DM_Motor_GetAngle(2) - tgt, DM_Motor_IsReached(2) ? "OK" : "--");
            }
            sw_tick = now ? now : 1U;
            at_far = !at_far;
        }
        float tgt = at_far ? ANGLE_TEST_DEG : 0.0f;
        unitree_set_pos(0, tgt, ANGLE_TEST_SPD);
        DM_Motor_SetAngle(1, tgt, ANGLE_TEST_SPD);   /* 4340 */
        DM_Motor_SetAngle(2, tgt, ANGLE_TEST_SPD);   /* 4310 */
    }
#elif DM_TEST_ENABLE
    /* 不能放在 test_start()：main.c 在 app_init() 之后才调 DM_Motor_AllInit()，会把设定清掉。
     * 每圈设一次，目标不变时只是查表，开销很小 */
    DM_Motor_SetSpeed(1, DM_TEST_SPD);   /* 4340 */
    DM_Motor_SetSpeed(2, DM_TEST_SPD);   /* 4310 */
#endif
    imu_poll();       /* 串口字节交给解码器，越勤越好 */
#if ARM_ENABLE
    arm_poll();       /* 机械臂插补，内部 10ms 一次 */
#endif
    steer_home_poll();
#if RC_TEST_ENABLE
    if (now - last_rc >= RC_TEST_PERIOD_MS) {
        last_rc = now;
        rc_test();
    }
#else
    (void)last_rc;
#endif
    if (now - last_tlm >= TLM_PERIOD_MS) {
        last_tlm = now;
        /* 回传给遥控器，先发个模式字符串验证回传链路；有电压采样后可以加 crsf_send_battery() */
        crsf_send_flight_mode(crsf_is_connected() ? "TR RUN" : "TR IDLE");
    }
#if USE_VOFA
    (void)last_print;
    vofa_poll();
#else
    if (now - last_print >= PRINT_PERIOD_MS) {
        last_print = now;
#if ARM_ENABLE
        arm_print();
#else
        print_motors();
#endif
    }
#endif
}
