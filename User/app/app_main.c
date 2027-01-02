/**
 * @file  app_main.c
 * @brief 公共骨架：只做公共外设初始化和调度，具体功能分到两个文件：
 *          app_p1.c      —— P1 分支：机械臂、电机测试、串口打印、屏幕
 *          app_chassis.c —— P2 分支：舵轮底盘
 *        两个分支各改各的文件，这个文件尽量别动（要动先跟对方说一声）。
 *
 * 控制在 TIM6 的 1ms 中断里跑（app_1ms_tick），主循环跑非实时任务。
 */
#include "app_main.h"
#include "app_p1.h"
#include "app_chassis.h"
#include "main.h"
#include "bsp_fdcan.h"
#include "bsp_crsf.h"
#include "bsp_imu.h"
#include "bsp_photo.h"
#include "dji_motor.h"
#include "motor_ctrl.h"
#include "vesc.h"
#include "unitree_motor.h"
#include "steer_home.h"
#include "steer_test.h"
#include "bsp_servo.h"
#include "DM_Motor.h"
#include "arm.h"
#include "robstride.h"
#include <stdio.h>
#include <math.h>
#include "lcd.h"

#define TLM_PERIOD_MS   500  /* 回传遥控器 2Hz */
#define IMU_ENABLE      0    /* 陀螺仪开关：0 = 关闭（不初始化串口、不解析，场地系/航向保持也不生效） */

extern TIM_HandleTypeDef htim6;  /* CubeMX 生成在 main.c，1kHz 控制定时器 */

static volatile uint8_t s_ready;  /* 初始化完成前中断里不做控制 */

void app_init(void)
{
    crsf_init();      /* ELRS 接收机：UART7 PE7/PE8 */
    photo_init();     /* 光电 4 路 EXTI：PE13 / PE9 / PA0 / PA2 */
    servo_init();     /* 舵机 PWM：TIM1_CH2 PA9，上电给中位 */
#if IMU_ENABLE
    imu_init();       /* HiPNUC 陀螺仪：USART10，见 User/imu/imu_uart.h */
#endif
    bsp_fdcan_init();
    int err = dji_motor_init();
    motor_ctrl_init();
    unitree_init();   /* 宇树 8010：板载 485 USART2 / USART3，见 unitree_motor.h */

    p1_init();        /* 机械臂 + 屏幕 */

    HAL_Delay(1500);  /* 等电脑把 USB 串口枚举好，不然开机信息看不到 */
    printf("\r\nH7_TR boot, SYSCLK=%lu MHz\r\n", (unsigned long)(HAL_RCC_GetSysClockFreq() / 1000000));
    printf("dji motors in table: %d, config errors: %d\r\n", dji_motor_count(), err);
    for (int i = 0; i < err; i++) {
        const char *e = dji_motor_cfg_error(i);
        if (e) printf("  CFG ERROR: %s\r\n", e);
    }

    p1_post_init();       /* VOFA + 上电测试 */
    steer_home_start();   /* 四路 3508 上电回正：ID1~4 ↔ 光电 PE13/PE9/PA0/PA2，见 steer_home.h */
    chassis_init();       /* 舵轮底盘 */
#if STEER_TEST_ENABLE
    steer_test_init();    /* 舵向角度测试模式（此时底盘不驱动，只用屏幕五向键调角） */
#endif
    s_ready = 1;

    if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK) {
        printf("TIM6 start failed!\r\n");
        Error_Handler();
    }
}

/* 1ms 调一次（在中断里） */
void app_1ms_tick(void)
{
    if (!s_ready) return;
#if !STEER_TEST_ENABLE
    chassis_1ms();        /* 必须在 motor_ctrl_update / vesc_update 之前；测试模式下底盘不驱动 */
#endif
    motor_ctrl_update();
    vesc_update();
    unitree_tick_1ms();
    p1_1ms();
}

/* HAL 定时器回调，以后其他定时器的中断也写在这里 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6) {
        app_1ms_tick();
    }
}

/* ================= 回传给遥控器串口屏的状态行（0x21 文本帧） =================
 * 遥控器按首字符分流：'M' → t_mot（电机在线）, 'A' → t_arm（机械臂）,
 * 其他 → t_mode（车状态）。IMU 姿态走标准 0x1E attitude 帧 → t_imu。 */
static int rnd_int(float v)
{
    return (int)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}

/* "M<DJI在线>/<总数> <DM在线>/<总数> <8010在线>/<总数>"，例 "M19/19 2/2 3/3" */
static void tlm_send_motors(void)
{
    char buf[32];
    uint32_t now = HAL_GetTick();

    int dji_on = 0, dji_tot = dji_motor_count();
    for (int i = 0; i < dji_tot; i++) dji_on += dji_motor_is_online(i) ? 1 : 0;

    int dm_on = 0, dm_tot = 0;
    for (uint8_t id = DM_Motor_ID_MIN; id <= DM_Motor_ID_MAX; id++) {
        const DM_Motor_t *d = DM_Motor_GetMotor(id);
        if (!d) continue;
        dm_tot++;
        if (d->rx_tick != 0 && (now - d->rx_tick) < 100U) dm_on++;   /* 同 ui_lcd 的在线判定 */
    }

    int u_on = 0, u_tot = 0;
    for (uint8_t i = 0; i <= UNITREE_ID_MAX; i++) {
        if (!unitree_get(i)) continue;
        u_tot++;
        u_on += unitree_is_online(i) ? 1 : 0;
    }

    snprintf(buf, sizeof(buf), "M%d/%d %d/%d %d/%d", dji_on, dji_tot, dm_on, dm_tot, u_on, u_tot);
    crsf_send_flight_mode(buf);
}

/* "A <状态> <q1> <q2> <ext>"，状态 R=READY W=WAIT F=FAULT U=UNCAL；例 "A R 45 -30 120" */
static void tlm_send_arm(void)
{
    char buf[32];
    char st;
    float q1, q2, ext;

    switch (arm_state()) {
    case ARM_READY: st = 'R'; break;
    case ARM_WAIT:  st = 'W'; break;
    case ARM_FAULT: st = 'F'; break;
    default:        st = 'U'; break;
    }
    if (st == 'F') {
        snprintf(buf, sizeof(buf), "A F%d", (int)arm_fault());
    } else if (arm_get_joint(&q1, &q2) == 0 && arm_get_ext(&ext) == 0) { 
        snprintf(buf, sizeof(buf), "A %c %d %d %d", st, rnd_int(q1), rnd_int(q2), rnd_int(ext));
    } else {
        snprintf(buf, sizeof(buf), "A %c --", st);
    }
    crsf_send_flight_mode(buf);
}
 
/* IMU 姿态：标准 0x1E attitude 帧，弧度 */
static void tlm_send_attitude(void)
{
    const float d2r = 0.0174532925f;
    if (!imu_is_online()) return;   /* 离线不发，遥控器那边超时显示 -- */
    crsf_send_attitude(imu_pitch_deg() * d2r, imu_roll_deg() * d2r, imu_yaw_deg() * d2r);
}

/* ------------------------- 各电机状态页：分组在线数 + 在线 ID -------------------------
 * 统一格式 "<前缀> <在线>/<总数> <id,id,...>"，例 "T 4/8 1,2,3,4"；没有在线电机时 ID 处写 "-"。
 * 遥控器按首字符分流到 crsf_txt[CRSF_TXT_xxx]，见 crsf.h。 */

/* DJI 一组：type 选 3508 / 2006 / 6020，key 是对应的前缀字符 */
static void tlm_send_dji(dji_type_t type, char key)
{
    char buf[32], ids[20];
    int on = 0, tot = 0, len = 0;
    for (int i = 0; i < dji_motor_count(); i++) {
        const dji_motor_cfg_t *c = dji_motor_cfg(i);
        if (c == NULL || c->type != type) continue;
        tot++;
        if (!dji_motor_is_online(i)) continue;
        on++;
        if (len < (int)sizeof(ids) - 4) len += snprintf(ids + len, sizeof(ids) - len, "%s%u", on > 1 ? "," : "", (unsigned)c->esc_id);
    }
    if (on == 0) snprintf(ids, sizeof(ids), "-");
    snprintf(buf, sizeof(buf), "%c %d/%d %s", key, on, tot, ids);
    crsf_send_flight_mode(buf);
}

/* 达妙："B 2/4 1,3"（在线判定同 ui_lcd：100ms 内收到过反馈） */
static void tlm_send_dm(void)
{
    char buf[32], ids[20];
    int on = 0, tot = 0, len = 0;
    uint32_t now = HAL_GetTick();
    for (uint8_t id = DM_Motor_ID_MIN; id <= DM_Motor_ID_MAX; id++) {
        const DM_Motor_t *d = DM_Motor_GetMotor(id);
        if (d == NULL) continue;
        tot++;
        if (d->rx_tick == 0 || (now - d->rx_tick) >= 100U) continue;
        on++;
        if (len < (int)sizeof(ids) - 4) len += snprintf(ids + len, sizeof(ids) - len, "%s%u", on > 1 ? "," : "", (unsigned)id);
    }
    if (on == 0) snprintf(ids, sizeof(ids), "-");
    snprintf(buf, sizeof(buf), "B %d/%d %s", on, tot, ids);
    crsf_send_flight_mode(buf);
}

/* 宇树 8010："U 2/2 0,1" */
static void tlm_send_8010(void)
{
    char buf[32], ids[20];
    int on = 0, tot = 0, len = 0;
    for (uint8_t id = 0; id <= UNITREE_ID_MAX; id++) {
        if (unitree_get(id) == NULL) continue;
        tot++;
        if (!unitree_is_online(id)) continue;
        on++;
        if (len < (int)sizeof(ids) - 4) len += snprintf(ids + len, sizeof(ids) - len, "%s%u", on > 1 ? "," : "", (unsigned)id);
    }
    if (on == 0) snprintf(ids, sizeof(ids), "-");
    snprintf(buf, sizeof(buf), "U %d/%d %s", on, tot, ids);
    crsf_send_flight_mode(buf);
}

/* VESC："V 4/4 31,32,33,34"（以收到 ERPM 反馈为在线） */
static void tlm_send_vesc(void)
{
    char buf[32], ids[20];
    int on = 0, len = 0;
    float erpm;
    for (uint8_t i = 0; i < VESC_NUM; i++) {
        if (!vesc_get_erpm(i, &erpm)) continue;
        on++;
        if (len < (int)sizeof(ids) - 4) len += snprintf(ids + len, sizeof(ids) - len, "%s%u", on > 1 ? "," : "", (unsigned)vesc_ctrl_id(i));
    }
    if (on == 0) snprintf(ids, sizeof(ids), "-");
    snprintf(buf, sizeof(buf), "V %d/%d %s", on, (int)VESC_NUM, ids);
    crsf_send_flight_mode(buf);
}

/* 灵足 Z 轴："R 1/1 2" */
static void tlm_send_rs(void)
{
    char buf[32];
    const rs_info_t *ri = rs_info();
    if (ri->online) snprintf(buf, sizeof(buf), "R 1/1 %u", (unsigned)RS_MOTOR_ID);
    else            snprintf(buf, sizeof(buf), "R 0/1 -");
    crsf_send_flight_mode(buf);
}

/* 通信状态："C <bus>:<state> ..."，bus = 1/2/3 是 FDCAN1/2/3，485 是宇树 USART2。
 * state：ok=有新帧；tx=只在发、对方没回（或只有发送失败）；err=CRC/串口错误；BO=进过 bus-off；--=没动静。
 * 每路和前一次采样比较（~6s 一次），所以 ok 表示这 6s 内收到过帧。 */
typedef struct {
    uint32_t rx, tx, err, bo;
    uint8_t  init;
} tlm_comm_prev_t;

static const char *tlm_comm_state(tlm_comm_prev_t *p, uint32_t rx, uint32_t tx, uint32_t err, uint32_t bo)
{
    if (!p->init) {
        p->init = 1;
        p->rx = rx; p->tx = tx; p->err = err; p->bo = bo;
        return rx > 0 ? "ok" : "--";
    }
    uint32_t drx = rx - p->rx, dtx = tx - p->tx, derr = err - p->err, dbo = bo - p->bo;
    p->rx = rx; p->tx = tx; p->err = err; p->bo = bo;
    if (dbo > 0) return "BO";
    if (derr > 0) return "err";
    if (drx > 0) return "ok";
    if (dtx > 0) return "tx";
    return "--";
}

static void tlm_send_comm(void)
{
    static tlm_comm_prev_t prev_can[3];
    static tlm_comm_prev_t prev_485;
    char buf[32];
    FDCAN_HandleTypeDef *const cans[3] = { &hfdcan1, &hfdcan2, &hfdcan3 };
    const char *st[3];
    char bus2[4] = "--";   /* 宇树总线 2（USART3）本板未接，不显示 */

    for (int i = 0; i < 3; i++) {
        const bsp_fdcan_stat_t *c = bsp_fdcan_get_stat(cans[i]);
        st[i] = c ? tlm_comm_state(&prev_can[i], c->rx_cnt, c->tx_fail_cnt, 0U, c->bus_off_cnt) : "--";
    }
    const unitree_bus_stat_t *u = unitree_bus_stat(UNITREE_BUS_485_1);
    const char *s485 = u ? tlm_comm_state(&prev_485, u->rx_frames, u->tx_frames, u->crc_err + u->uart_err, 0U) : "--";
    (void)bus2;

    snprintf(buf, sizeof(buf), "C 1:%s 2:%s 3:%s 485:%s", st[0], st[1], st[2], s485);
    crsf_send_flight_mode(buf);
}

void app_loop(void)
{
    static uint32_t last_tlm;
    static uint8_t tlm_slot;
    uint32_t now = HAL_GetTick();

#if IMU_ENABLE
    imu_poll();           /* 串口字节交给解码器，越勤越好 */
#endif
    steer_home_poll();
#if STEER_TEST_ENABLE
    steer_test_poll(now);
#endif

    p1_loop(now);
    // LCD_ShowChinese(84, 100, (const char *)"张佳歆小乐乐", WHITE, BLACK, 16, 0);

    chassis_loop(now);

    if (now - last_tlm >= TLM_PERIOD_MS) {
        last_tlm = now;
        /* 每 500ms 发一帧，12 帧轮一遍（每项约 6s 一次），错开避免挤爆 ELRS 回传带宽 */
        switch (tlm_slot++ % 12U) {
        case 0:  crsf_send_flight_mode(crsf_is_connected() ? "TR RUN" : "TR IDLE"); break;
        case 1:  tlm_send_motors(); break;
        case 2:  tlm_send_attitude(); break;
        case 3:  tlm_send_arm(); break;
        case 4:  tlm_send_dji(DJI_M3508, 'T'); break;
        case 5:  tlm_send_dji(DJI_M2006, 'S'); break;
        case 6:  tlm_send_dji(DJI_GM6020, 'G'); break;
        case 7:  tlm_send_dm(); break;
        case 8:  tlm_send_8010(); break;
        case 9:  tlm_send_vesc(); break;
        case 10: tlm_send_rs(); break;
        default: tlm_send_comm(); break;
        }
    }
}
