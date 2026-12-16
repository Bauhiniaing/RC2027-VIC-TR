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
#include <stdio.h>
#include "lcd.h"

#define TLM_PERIOD_MS   500  /* 回传遥控器 2Hz */

extern TIM_HandleTypeDef htim6;  /* CubeMX 生成在 main.c，1kHz 控制定时器 */

static volatile uint8_t s_ready;  /* 初始化完成前中断里不做控制 */

void app_init(void)
{
    crsf_init();      /* ELRS 接收机：UART7 PE7/PE8 */
    photo_init();     /* 光电 PE13 / PE9 */
    imu_init();       /* HiPNUC 陀螺仪：USART10，见 User/imu/imu_uart.h */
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
    steer_home_start();   /* 3508 ID1 上电回正（光电见 STEER_HOME_USE_EXTI），见 steer_home.h */
    chassis_init();       /* 舵轮底盘 */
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
    photo_tick_1ms();
    chassis_1ms();        /* 必须在 motor_ctrl_update / vesc_update 之前 */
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

void app_loop(void)
{
    static uint32_t last_tlm;
    uint32_t now = HAL_GetTick();

    imu_poll();           /* 串口字节交给解码器，越勤越好 */
    steer_home_poll();

    p1_loop(now);
    // LCD_ShowChinese(84, 100, (const char *)"张佳歆小乐乐", WHITE, BLACK, 16, 0);

    chassis_loop(now);

    if (now - last_tlm >= TLM_PERIOD_MS) {
        last_tlm = now;
        /* 回传给遥控器，有电压采样后可以加 crsf_send_battery() */
        crsf_send_flight_mode(crsf_is_connected() ? "TR RUN" : "TR IDLE");
    }
}
