/**
 * @file  bsp_lcd_key.h
 * @brief LCD 屏幕自带五向按键（上/下/左/右/中）
 *
 * 硬件：五个键通过不同分压接到同一个脚 PA5 (ADC1_INP19)，读 ADC 值区分是哪个键。
 * ADC1 由 CubeMX 配置（12 位、连续转换、数据存 DR、溢出覆盖），这里只负责校准、启动和读数。
 *
 * 用法：
 *   lcd_key_init();                 // 开机调一次（在 MX_ADC1_Init 之后）
 *   lcd_key_poll();                 // 主循环里每 10ms 调一次
 *   lcd_key_evt_t e;
 *   while (lcd_key_get_event(&e)) { // 取出按键事件
 *       if (e.key == LCD_KEY_UP && e.type == LCD_KEY_CLICK) { ... }
 *   }
 *   lcd_key_now();                  // 当前按着哪个键（不消抖的话用 lcd_key_raw 自己判断）
 */
#ifndef BSP_LCD_KEY_H
#define BSP_LCD_KEY_H

#include <stdint.h>

typedef enum {
    LCD_KEY_NONE = 0,
    LCD_KEY_MID,
    LCD_KEY_UP,
    LCD_KEY_DOWN,
    LCD_KEY_LEFT,
    LCD_KEY_RIGHT,
    LCD_KEY_NUM
} lcd_key_t;

typedef enum {
    LCD_KEY_CLICK = 0,   /* 短按：松手时触发（没触发过长按） */
    LCD_KEY_LONG,        /* 长按：按住超过 LCD_KEY_LONG_MS 触发一次 */
    LCD_KEY_REPEAT,      /* 长按后继续按着，每 LCD_KEY_REPEAT_MS 触发一次（调参数时连加用） */
} lcd_key_evt_type_t;

typedef struct {
    lcd_key_t          key;
    lcd_key_evt_type_t type;
} lcd_key_evt_t;

#define LCD_KEY_POLL_MS     10     /* lcd_key_poll() 的调用周期 */
#define LCD_KEY_DEBOUNCE_MS 50     /* 键值连续稳定这么久才算数，还嫌灵敏就加大 */
#define LCD_KEY_MIN_PRESS_MS 40    /* 消抖后至少再按住这么久，松手才算一次短按 */
#define LCD_KEY_LONG_MS     1000    /* 长按判定时间 */
#define LCD_KEY_REPEAT_MS   150    /* 长按连发间隔 */

void        lcd_key_init(void);
void        lcd_key_poll(void);
int         lcd_key_get_event(lcd_key_evt_t *e);  /* 有事件返回 1 */
lcd_key_t   lcd_key_now(void);                    /* 消抖后当前按下的键 */
uint16_t    lcd_key_raw(void);                    /* ADC 原始值 0~4095，标定阈值用 */
const char *lcd_key_name(lcd_key_t k);

#endif
