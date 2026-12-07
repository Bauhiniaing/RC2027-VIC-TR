#include "bsp_photo.h"
#include "main.h"

static photo_t s_exti;  /* PE13 */
static photo_t s_poll;  /* PE9 */
static volatile photo_cb_t s_exti_cb, s_poll_cb;

void photo_set_exti_cb(photo_cb_t cb) { s_exti_cb = cb; }
void photo_set_poll_cb(photo_cb_t cb) { s_poll_cb = cb; }

/* DWT 周期计数器做 us 时间戳（480MHz 约 8.9s 回绕，只用差值） */
static inline uint32_t now_us(void)
{
    return DWT->CYCCNT / (SystemCoreClock / 1000000U);
}

static inline uint8_t active(GPIO_PinState s)
{
    return PHOTO_ACTIVE_LOW ? (s == GPIO_PIN_RESET) : (s == GPIO_PIN_SET);
}

uint8_t photo_exti_raw(void) { return active(HAL_GPIO_ReadPin(PHOTO_EXTI_GPIO_Port, PHOTO_EXTI_Pin)); }
uint8_t photo_poll_raw(void) { return active(HAL_GPIO_ReadPin(PHOTO_POLL_GPIO_Port, PHOTO_POLL_Pin)); }
const photo_t *photo_exti(void) { return &s_exti; }
const photo_t *photo_poll(void) { return &s_poll; }

void photo_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    s_poll.state = photo_poll_raw();
}

/* PE13：外部中断（CubeMX 生成的 EXTI15_10_IRQHandler 会调到这里） */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin != PHOTO_EXTI_Pin) return;
    uint32_t t = now_us();
    s_exti.edges++;
    if (s_exti.hits == 0 || t - s_exti.hit_us >= PHOTO_EXTI_LOCKOUT_MS * 1000U) {
        s_exti.hits++;
        s_exti.hit_us = t;
        if (s_exti_cb) s_exti_cb();
    }
}

/* PE9：1ms 轮询 + 消抖 */
void photo_tick_1ms(void)
{
    s_exti.state = photo_exti_raw();

    uint8_t r = photo_poll_raw();
    if (r == s_poll.state) { s_poll.same_cnt = 0; return; }
    if (++s_poll.same_cnt < PHOTO_DEBOUNCE_MS) return;
    s_poll.same_cnt = 0;
    s_poll.state = r;
    if (r) {
        s_poll.hits++;
        s_poll.edges++;
        s_poll.hit_us = now_us();
        if (s_poll_cb) s_poll_cb();
    }
}
