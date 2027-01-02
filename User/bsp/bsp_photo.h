/**
 * @file  bsp_photo.h
 * @brief 光电开关（4 路，全部走外部中断，互相独立）：
 *   PHOTO_CH_STEER  PE13 (PHOTO_EXTI)   舵向回正用
 *   PHOTO_CH_2      PE9  (PHOTO_EXTI2)
 *   PHOTO_CH_3      PA0  (PHOTO_EXTI3)
 *   PHOTO_CH_4      PA2  (PHOTO_EXTI4)
 *
 * 每路：电平翻转即触发（上升沿 + 下降沿都触发），触发瞬间记录时间戳（us）；
 *       PHOTO_EXTI_LOCKOUT_MS 内的重复边沿算抖动，不算有效触发。
 *       每路有自己的 edges / hits / hit_us 和回调，互不影响。
 *
 * CubeMX：四个脚 GPIO_EXTIx + Rising/Falling edge trigger + Pull-up；
 *          NVIC 开 EXTI line0 / line2 / line[9:5] / line[15:10]。
 * 接线：NPN 光电门，挡光时把引脚拉低（5V 供电，共地）。
 */
#ifndef BSP_PHOTO_H
#define BSP_PHOTO_H

#include <stdint.h>

#define PHOTO_ACTIVE_LOW      1   /* 1 = 挡住时低电平（NPN）；PNP 改 0（只影响 photo_raw 电平判断，触发已是双沿） */
#define PHOTO_EXTI_LOCKOUT_MS 20  /* 每路有效触发后 20ms 内的边沿算抖动 */

typedef enum {
    PHOTO_CH_STEER = 0,   /* PE13  PHOTO_EXTI  舵向回正 */
    PHOTO_CH_2,           /* PE9   PHOTO_EXTI2 */
    PHOTO_CH_3,           /* PA0   PHOTO_EXTI3 */
    PHOTO_CH_4,           /* PA2   PHOTO_EXTI4 */
    PHOTO_CH_NUM
} photo_ch_t;

typedef struct {
    volatile uint32_t edges;     /* 中断总次数（含抖动） */
    volatile uint32_t hits;      /* 有效触发次数（过了抖动锁定期） */
    volatile uint32_t hit_us;    /* 最近一次有效触发的时间 us */
} photo_t;

/* 有效触发（挡住）时调用的回调，在 EXTI 中断里执行，只做记录 */
typedef void (*photo_cb_t)(photo_ch_t ch);

void photo_init(void);                       /* 开机调一次（app_init 里） */

uint8_t photo_raw(photo_ch_t ch);            /* 当前电平：1 = 挡住 */
const photo_t *photo_get(photo_ch_t ch);     /* 该路的计数 / 时间戳 */
void photo_set_cb(photo_ch_t ch, photo_cb_t cb);

#endif
