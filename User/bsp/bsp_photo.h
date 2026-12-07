/**
 * @file  bsp_photo.h
 * @brief 光电开关（舵向回正用），两个引脚各用一种方案做对比：
 *   PE13 (PHOTO_EXTI)：下降沿外部中断，触发瞬间记录时间（以后在这里抓电机角度）
 *                      PHOTO_EXTI_LOCKOUT_MS 内的重复边沿算抖动，不算有效触发
 *   PE9  (PHOTO_POLL)：TIM6 1ms 中断里读引脚，连续 PHOTO_DEBOUNCE_MS 次一致才算变化
 *
 * CubeMX：PE13 GPIO_EXTI13 下降沿 + 上拉，PE9 GPIO_Input + 上拉，NVIC 开 EXTI line[15:10]。
 */
#ifndef BSP_PHOTO_H
#define BSP_PHOTO_H

#include <stdint.h>

#define PHOTO_ACTIVE_LOW      1   /* 1 = 挡住时低电平（NPN）；PNP 改 0，CubeMX 也要改成上升沿 + 下拉 */
#define PHOTO_DEBOUNCE_MS     3   /* PE9 轮询消抖：连续 3ms 一致 */
#define PHOTO_EXTI_LOCKOUT_MS 20  /* PE13 有效触发后 20ms 内的边沿算抖动 */

typedef struct {
    volatile uint32_t edges;     /* PE13：中断总次数（含抖动） */
    volatile uint32_t hits;      /* 有效触发次数 */
    volatile uint32_t hit_us;    /* 最近一次有效触发的时间 us */
    volatile uint8_t  state;     /* PE9：消抖后状态；PE13：当前电平 */
    uint8_t           same_cnt;  /* PE9 消抖计数 */
} photo_t;

void photo_init(void);
void photo_tick_1ms(void);          /* 放进 app_1ms_tick() */

uint8_t photo_exti_raw(void);       /* PE13 当前电平：1 = 挡住 */
uint8_t photo_poll_raw(void);       /* PE9  当前电平：1 = 挡住 */
const photo_t *photo_exti(void);    /* PE13 */
const photo_t *photo_poll(void);    /* PE9 */

/* 有效触发（挡住）时调用的回调，在中断里执行（PE13 在 EXTI 中断，PE9 在 TIM6 中断），只做记录 */
typedef void (*photo_cb_t)(void);
void photo_set_exti_cb(photo_cb_t cb);
void photo_set_poll_cb(photo_cb_t cb);

#endif
