/**
 * @file  bsp_lcd_key.c
 * @brief LCD 五向按键：ADC 读数 → 键值 → 消抖 → 短按/长按/连发事件
 */
#include "bsp_lcd_key.h"
#include "main.h"

extern ADC_HandleTypeDef hadc1;   /* CubeMX 生成在 main.c */

/* 例程实测各键 ADC 值（12 位）：中≈0~200 右≈700~1000 左≈1500~1800 上≈2200~2500 下≈2800~3500 松开≈4095
 * 每个键只认自己的窗口，窗口之间的值（按下/松开过程中电压滑过的中间值）算无效，直接忽略，
 * 这样按"上"时电压从 4095 滑过"下"的区间也不会误判。读数不对时看屏幕上的 adc 值改这里 */
typedef struct { uint16_t lo, hi; lcd_key_t key; } key_win_t;
static const key_win_t k_win[] = {
    {    0,  300, LCD_KEY_MID   },
    {  650, 1050, LCD_KEY_RIGHT },
    { 1450, 1850, LCD_KEY_LEFT  },
    { 2150, 2550, LCD_KEY_UP    },
    { 2800, 3500, LCD_KEY_DOWN  },
    { 3600, 4095, LCD_KEY_NONE  },   /* 松开：H7_TR 实测松开值可能不到 4095，放宽 */
};
#define KEY_INVALID ((lcd_key_t)0xFF)

#define EVT_FIFO_LEN   8

static uint16_t  s_raw = 4095;
static lcd_key_t s_cand = LCD_KEY_NONE;   /* 正在消抖的候选键 */
static uint16_t  s_cand_ms;
static lcd_key_t s_key = LCD_KEY_NONE;    /* 消抖后的键 */
static uint32_t  s_hold_ms;               /* 当前键已按住时间 */
static uint8_t   s_long_sent;
static uint32_t  s_repeat_ms;

static lcd_key_evt_t s_fifo[EVT_FIFO_LEN];
static volatile uint8_t s_head, s_tail;

static void push_evt(lcd_key_t k, lcd_key_evt_type_t t)
{
    uint8_t next = (uint8_t)((s_head + 1U) % EVT_FIFO_LEN);
    if (next == s_tail) return;            /* 满了就丢，不阻塞 */
    s_fifo[s_head].key  = k;
    s_fifo[s_head].type = t;
    s_head = next;
}

static lcd_key_t decode(uint16_t v)
{
    for (unsigned i = 0; i < sizeof(k_win) / sizeof(k_win[0]); i++)
        if (v >= k_win[i].lo && v <= k_win[i].hi) return k_win[i].key;
    return KEY_INVALID;
}

void lcd_key_init(void)
{
    HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);
    HAL_ADC_Start(&hadc1);   /* 连续转换，之后直接读 DR 拿最新值 */
}

void lcd_key_poll(void)
{
    s_raw = (uint16_t)HAL_ADC_GetValue(&hadc1);
    lcd_key_t k = decode(s_raw);
    if (k == KEY_INVALID) return;          /* 过渡中的中间值：不算数，也不打断消抖计时 */

    /* 消抖：同一个键值连续保持 LCD_KEY_DEBOUNCE_MS 才接受 */
    if (k != s_cand) {
        s_cand = k;
        s_cand_ms = 0;
        return;
    }
    if (s_cand_ms < LCD_KEY_DEBOUNCE_MS) {
        s_cand_ms += LCD_KEY_POLL_MS;
        if (s_cand_ms < LCD_KEY_DEBOUNCE_MS) return;
    }

    if (k != s_key) {
        /* 只有"按住 → 完全松开"才算一次短按；从一个键直接变成另一个键（误判/滑动）不出事件 */
        if (s_key != LCD_KEY_NONE && k == LCD_KEY_NONE && !s_long_sent && s_hold_ms >= LCD_KEY_MIN_PRESS_MS)
            push_evt(s_key, LCD_KEY_CLICK);
        s_key = k;
        s_hold_ms = 0;
        s_long_sent = 0;
        s_repeat_ms = 0;
        return;
    }

    if (s_key == LCD_KEY_NONE) return;
    s_hold_ms += LCD_KEY_POLL_MS;
    if (!s_long_sent) {
        if (s_hold_ms >= LCD_KEY_LONG_MS) {
            push_evt(s_key, LCD_KEY_LONG);
            s_long_sent = 1;
        }
    } else {
        s_repeat_ms += LCD_KEY_POLL_MS;
        if (s_repeat_ms >= LCD_KEY_REPEAT_MS) {
            s_repeat_ms = 0;
            push_evt(s_key, LCD_KEY_REPEAT);
        }
    }
}

int lcd_key_get_event(lcd_key_evt_t *e)
{
    if (s_tail == s_head) return 0;
    *e = s_fifo[s_tail];
    s_tail = (uint8_t)((s_tail + 1U) % EVT_FIFO_LEN);
    return 1;
}

lcd_key_t lcd_key_now(void) { return s_key; }
uint16_t  lcd_key_raw(void) { return s_raw; }

const char *lcd_key_name(lcd_key_t k)
{
    static const char *const names[LCD_KEY_NUM] = { "NONE", "MID", "UP", "DOWN", "LEFT", "RIGHT" };
    return (k < LCD_KEY_NUM) ? names[k] : "?";
}
