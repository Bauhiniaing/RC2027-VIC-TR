#include "bsp_servo.h"
#include "main.h"

#define SERVO_TIM       (&htim1)
#define SERVO_CHANNEL   TIM_CHANNEL_2   /* PA9；如果舵机改到 PA10 就改成 TIM_CHANNEL_3 */

extern TIM_HandleTypeDef htim1;         /* CubeMX 生成在 main.c */

static uint16_t s_us = SERVO_PULSE_MID_US;

void servo_init(void)
{
    __HAL_TIM_SET_COMPARE(SERVO_TIM, SERVO_CHANNEL, s_us);   /* 先给中位，再启动 */
    HAL_TIM_PWM_Start(SERVO_TIM, SERVO_CHANNEL);             /* 高级定时器会自动开 MOE */
}

void servo_set_us(uint16_t us)
{
    if (us < SERVO_PULSE_MIN_US) us = SERVO_PULSE_MIN_US;
    if (us > SERVO_PULSE_MAX_US) us = SERVO_PULSE_MAX_US;
    s_us = us;
    __HAL_TIM_SET_COMPARE(SERVO_TIM, SERVO_CHANNEL, s_us);
}

void servo_set_deg(float deg)
{
    if (deg < 0.0f) deg = 0.0f;
    if (deg > SERVO_DEG_MAX) deg = SERVO_DEG_MAX;
    float us = SERVO_PULSE_MIN_US + deg * (SERVO_PULSE_MAX_US - SERVO_PULSE_MIN_US) / SERVO_DEG_MAX;
    servo_set_us((uint16_t)(us + 0.5f));
}

uint16_t servo_get_us(void)
{
    return s_us;
}
