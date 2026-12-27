#include "bsp_photo.h"
#include "main.h"

typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
} photo_hw_t;

/* 顺序必须和 photo_ch_t 一致 */
static const photo_hw_t k_hw[PHOTO_CH_NUM] = {
    [PHOTO_CH_STEER] = { PHOTO_EXTI_GPIO_Port,  PHOTO_EXTI_Pin  },   /* PE13 */
    [PHOTO_CH_2]     = { PHOTO_EXTI2_GPIO_Port, PHOTO_EXTI2_Pin },   /* PE9  */
    [PHOTO_CH_3]     = { PHOTO_EXTI3_GPIO_Port, PHOTO_EXTI3_Pin },   /* PA0  */
    [PHOTO_CH_4]     = { PHOTO_EXTI4_GPIO_Port, PHOTO_EXTI4_Pin },   /* PA2  */
};

static photo_t s_ch[PHOTO_CH_NUM];
static volatile photo_cb_t s_cb[PHOTO_CH_NUM];

/* DWT 周期计数器做 us 时间戳（480MHz 约 8.9s 回绕，只用差值） */
static inline uint32_t now_us(void)
{
    return DWT->CYCCNT / (SystemCoreClock / 1000000U);
}

static inline uint8_t active(GPIO_PinState s)
{
    return PHOTO_ACTIVE_LOW ? (s == GPIO_PIN_RESET) : (s == GPIO_PIN_SET);
}

uint8_t photo_raw(photo_ch_t ch)
{
    if ((unsigned)ch >= PHOTO_CH_NUM) return 0;
    return active(HAL_GPIO_ReadPin(k_hw[ch].port, k_hw[ch].pin));
}

const photo_t *photo_get(photo_ch_t ch)
{
    if ((unsigned)ch >= PHOTO_CH_NUM) return 0;
    return &s_ch[ch];
}

void photo_set_cb(photo_ch_t ch, photo_cb_t cb)
{
    if ((unsigned)ch < PHOTO_CH_NUM) s_cb[ch] = cb;
}

void photo_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/* 四路 EXTI 都进这里（EXTI0 / EXTI2 / EXTI9_5 / EXTI15_10 各自的 IRQHandler
 * 调 HAL_GPIO_EXTI_IRQHandler，再按 GPIO_Pin 分发到这里） */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    for (unsigned i = 0; i < PHOTO_CH_NUM; i++) {
        if (k_hw[i].pin != GPIO_Pin) continue;
        uint32_t t = now_us();
        s_ch[i].edges++;
        if (s_ch[i].hits == 0 || t - s_ch[i].hit_us >= PHOTO_EXTI_LOCKOUT_MS * 1000U) {
            s_ch[i].hits++;
            s_ch[i].hit_us = t;
            photo_cb_t cb = s_cb[i];
            if (cb) cb((photo_ch_t)i);
        }
        return;
    }
}
