/**
 * @file  bsp_servo.h
 * @brief 舵机 PWM：TIM1_CH2 → PA9（板子顶部 USART1 排针的 TX 脚），50Hz
 *
 * CubeMX：PA9 = TIM1_CH2，TIM1 PSC=239 / ARR=19999（APB2 定时器 240MHz → 1MHz tick，
 *          20ms 周期），PWM mode 1，Pulse 1500，CH Polarity High，Output compare preload。
 * 脉宽 500~2500us（1 tick = 1us，CCR 直接写 us），对应 0~180°（180° 舵机）。
 * 舵机 5V/6V 单独供电，和板子共地，信号线接 PA9，GND 接同排针的 GND。
 */
#ifndef BSP_SERVO_H
#define BSP_SERVO_H

#include <stdint.h>

#define SERVO_DEG_MAX        180.0f /* 舵机行程：180° 舵机 */
#define SERVO_PULSE_MIN_US   500    /* 0° 的脉宽，按舵机实测微调（常见 500~2500，也有 600~2400） */
#define SERVO_PULSE_MAX_US   2500   /* 180° 的脉宽 */
#define SERVO_PULSE_MID_US   1500   /* 中位（90°），上电先给这个 */

void servo_init(void);                  /* app_init() 里调一次：设中位并启动 PWM */
void servo_set_us(uint16_t us);         /* 直接给脉宽 us，自动限幅到 MIN~MAX */
void servo_set_deg(float deg);          /* 0~180° 线性换算到 MIN~MAX 脉宽 */
uint16_t servo_get_us(void);            /* 当前脉宽 us */

#endif
