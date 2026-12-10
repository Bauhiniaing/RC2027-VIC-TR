/**
 * @file  unitree_motor.c
 * @brief 宇树 GO-M8010-6 驱动 (从 F4 工程 8010/ME/Go1.c 移植并重写)。
 *
 * 协议 (宇树官方 SDK):
 *   控制帧 17B: FE EE | id:4 status:3 | T q8 | W q8/2π | Pos q15/2π (int32) | Kp*1280 | Kw*1280 | CRC16
 *   反馈帧 16B: FD EE | id:4 status:3 | T q8 | W q8/2π | Pos q15/2π (int32) | temp | err:3 force:12 | CRC16
 *   CRC = CRC-CCITT (反射, 初值 0), 小端。电机收到控制帧才回一帧反馈 (一问一答)。
 *
 * 调度: 每 1ms (TIM6) 每路 485 开一"轮": 发给一个电机, 收到它的反馈后马上发下一个,
 *   一轮把这路上的电机都问一遍 → 每个电机 1kHz。某个电机没回 → 这一轮在它这里停,
 *   下一 ms 从它后面那个开始, 所以掉线的电机不会拖住别的电机。
 *
 * 串口由 CubeMX 初始化 (USART2: 4Mbps, 8 倍过采样, RS485 硬件 DE, FIFO 开, NVIC 开)。
 * 不用 DMA: H7 的 .bss 在 DTCM, DMA1/2 访问不到。用 FIFO + 自己的中断处理, 不走 HAL 收发。
 */
#include "unitree_motor.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

#define UNITREE_BAUD             4000000U
#define UNITREE_DEFAULT_POS_SPD  3.0f    /* 位置模式默认最大速度 (输出轴 rad/s) */
/* 速度模式积分 (主控算, 作为力矩前馈 T 下发): 消掉纯阻尼(P)留下的稳态误差
 * KI 单位 输出轴 N.m/(rad/s·s), 0 = 关; I_MAX 是积分力矩限幅 (输出轴 N.m) */
#define UNITREE_SPD_KI           1.0f
#define UNITREE_SPD_I_MAX        2.0f
#define UNITREE_GAP_US           10U     /* 收到反馈后隔多久发下一帧, 给对方 485 释放总线 */
#define UNITREE_IRQ_PRIO         0U

/* ★ 两路 485 用的 CubeMX 串口句柄; 没配的填 NULL */
extern UART_HandleTypeDef huart2;
#define UNITREE_485_1_HANDLE     (&huart2)   /* USART2 PD5/PD6/PD4 */
#define UNITREE_485_2_HANDLE     NULL        /* USART3 PD8/PD9/PB14: CubeMX 配好后改成 (&huart3) 并加 extern */

#define TX_LEN  17
#define RX_LEN  16
#define TWO_PI  6.28318531f
#define RAD2DEG 57.2957795f

/* ★ 电机登记表: 一行一个电机, 接口里直接用电机 ID 控制 (ID 在两路 485 之间也不能重复)
 *   没登记的 ID 调接口无效, unitree_unknown_id_cnt++ (用来查 ID 写错) */
static const unitree_cfg_t g_unitree_cfg[] = {
    /* 名字    总线                ID 方向 pos_kp pos_kw spd_kw */
    { "go_0", UNITREE_BUS_485_1, 0,  1,   0.5f,  0.05f, 0.05f },
    { "go_1", UNITREE_BUS_485_1, 1,  1,   0.5f,  0.05f, 0.05f },
};
#define UNITREE_NUM  ((int)(sizeof(g_unitree_cfg) / sizeof(g_unitree_cfg[0])))
_Static_assert(sizeof(g_unitree_cfg) / sizeof(g_unitree_cfg[0]) <= UNITREE_MAX_MOTORS,
               "unitree: 登记表超过 UNITREE_MAX_MOTORS");

/* ---------------- 内部数据 ---------------- */
typedef struct {
    volatile unitree_mode_t mode;
    float target;          /* 位置: 度; 速度: rad/s; 力矩: N.m (输出轴) */
    float max_spd;         /* 位置模式最大速度 rad/s */
    float kp, kw;
    float ref_deg;         /* 位置模式斜坡中的目标 */
    float spd_i;           /* 速度模式积分力矩 (输出轴 N.m) */
    uint8_t ref_reset;     /* 1 = 下个 tick 把斜坡起点设为当前位置 */
    /* 协议量 (转子侧), tick 里算, 中断里打包 */
    uint8_t status;
    float T, W, Pos, Kp, Kw;
    uint8_t raw_status;
    float raw_T, raw_W, raw_Pos, raw_Kp, raw_Kw;
} ctrl_t;

typedef struct {
    UART_HandleTypeDef *h;     /* NULL = 这一路没在 CubeMX 里配 */
    IRQn_Type irq;
    int     order[UNITREE_MAX_MOTORS];
    int     n;
    int     next;
    volatile int waiting;      /* 正在等哪个电机的反馈, -1 = 没有 */
    volatile int round_left;   /* 这一轮还要问几个 */
    uint8_t tx[TX_LEN];
    volatile uint8_t tx_pos;
    uint8_t rx[RX_LEN];
    uint8_t rx_n;
    unitree_bus_stat_t stat;
} bus_t;

static unitree_motor_t s_m[UNITREE_MAX_MOTORS];
static ctrl_t          s_c[UNITREE_MAX_MOTORS];
static int8_t          s_slot[UNITREE_ID_MAX + 1];   /* 电机 ID -> 登记表下标, -1 = 没登记 */
volatile uint32_t      unitree_unknown_id_cnt;
static bus_t           s_bus[UNITREE_BUS_NUM];
static volatile uint8_t s_ready;

/* ---------------- CRC-CCITT ---------------- */
static uint16_t crc_ccitt(const uint8_t *p, int len)
{
    uint16_t crc = 0;
    while (len--) {
        crc ^= *p++;
        for (int i = 0; i < 8; i++)
            crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x8408) : (uint16_t)(crc >> 1);
    }
    return crc;
}

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
/* 电机 ID -> 内部下标; 没登记返回 -1 并计数 */
static int slot(uint8_t id)
{
    int i = (id <= UNITREE_ID_MAX) ? s_slot[id] : -1;
    if (i < 0) unitree_unknown_id_cnt++;
    return i;
}

/* ---------------- 帧打包 / 解析 ---------------- */
static void build_frame(bus_t *b, int idx)
{
    const ctrl_t *c = &s_c[idx];
    uint8_t *f = b->tx;
    int16_t  t  = (int16_t)(clampf(c->T, -127.99f, 127.99f) * 256.0f);
    int16_t  w  = (int16_t)(clampf(c->W, -804.0f, 804.0f) * 256.0f / TWO_PI);
    int32_t  p  = (int32_t)(clampf(c->Pos, -411774.0f, 411774.0f) * 32768.0f / TWO_PI);
    uint16_t kp = (uint16_t)(clampf(c->Kp, 0.0f, 25.599f) * 1280.0f);
    uint16_t kw = (uint16_t)(clampf(c->Kw, 0.0f, 25.599f) * 1280.0f);

    f[0] = 0xFE; f[1] = 0xEE;
    f[2] = (uint8_t)((g_unitree_cfg[idx].id & 0x0F) | ((c->status & 0x07) << 4));
    f[3] = (uint8_t)t;  f[4] = (uint8_t)(t >> 8);
    f[5] = (uint8_t)w;  f[6] = (uint8_t)(w >> 8);
    f[7] = (uint8_t)p;  f[8] = (uint8_t)(p >> 8); f[9] = (uint8_t)(p >> 16); f[10] = (uint8_t)(p >> 24);
    f[11] = (uint8_t)kp; f[12] = (uint8_t)(kp >> 8);
    f[13] = (uint8_t)kw; f[14] = (uint8_t)(kw >> 8);
    uint16_t crc = crc_ccitt(f, 15);
    f[15] = (uint8_t)crc; f[16] = (uint8_t)(crc >> 8);
}

static int find_motor(const bus_t *b, uint8_t id)
{
    for (int k = 0; k < b->n; k++)
        if (g_unitree_cfg[b->order[k]].id == id) return b->order[k];
    return -1;
}

static void parse_frame(bus_t *b, const uint8_t *f)
{
    int idx = find_motor(b, f[2] & 0x0F);
    if (idx < 0) return;

    unitree_motor_t *m = &s_m[idx];
    const unitree_cfg_t *cfg = &g_unitree_cfg[idx];
    uint32_t now = HAL_GetTick();
    uint8_t was_offline = (m->rx_tick == 0) || (now - m->rx_tick > UNITREE_OFFLINE_MS);

    m->mode      = (f[2] >> 4) & 0x07;
    m->rotor_T   = (int16_t)(f[3] | (f[4] << 8)) / 256.0f;
    m->rotor_W   = (int16_t)(f[5] | (f[6] << 8)) / 256.0f * TWO_PI;
    m->rotor_pos = (int32_t)((uint32_t)f[7] | ((uint32_t)f[8] << 8) | ((uint32_t)f[9] << 16) | ((uint32_t)f[10] << 24))
                   / 32768.0f * TWO_PI;
    m->temp      = (int8_t)f[11];
    m->merror    = f[12] & 0x07;
    m->force     = (uint16_t)((f[12] >> 3) | ((f[13] & 0x7F) << 5));
    if (m->merror) m->err_cnt++;

    if (!m->zero_ok) {
        if (m->zero_ref_on) {
            /* 选和参考角相差最小的那一圈: 真实转子角 = rotor_pos + k*2π */
            float k = roundf((m->zero_ref - m->rotor_pos) / TWO_PI);
            m->zero_rotor_pos = m->zero_ref - k * TWO_PI;
        } else {
            m->zero_rotor_pos = m->rotor_pos;
        }
        m->zero_ok = 1;
    }
    m->out_deg   = cfg->dir * (m->rotor_pos - m->zero_rotor_pos) / UNITREE_GEAR_RATIO * RAD2DEG;
    m->out_rad_s = cfg->dir * m->rotor_W / UNITREE_GEAR_RATIO;
    m->out_Nm    = cfg->dir * m->rotor_T * UNITREE_GEAR_RATIO;
    m->rx_tick   = now ? now : 1;
    m->rx_cnt++;
    if (was_offline) s_c[idx].ref_reset = 1;
}

/* ---------------- 串口底层 ---------------- */
static void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT, cyc = us * (SystemCoreClock / 1000000U);
    while (DWT->CYCCNT - start < cyc) {}
}

static void tx_fill(bus_t *b)
{
    USART_TypeDef *u = b->h->Instance;
    while (b->tx_pos < TX_LEN && (u->ISR & USART_ISR_TXE_TXFNF))
        u->TDR = b->tx[b->tx_pos++];
    if (b->tx_pos < TX_LEN) u->CR1 |= USART_CR1_TXEIE_TXFNFIE;
    else                    u->CR1 &= ~USART_CR1_TXEIE_TXFNFIE;
}

/* 发给本轮下一个电机 (调用者保证不会被同一路中断打断) */
static void send_next(bus_t *b)
{
    if (b->n == 0 || b->round_left <= 0) return;
    int idx = b->order[b->next];
    b->next = (b->next + 1) % b->n;
    b->round_left--;
    build_frame(b, idx);
    b->tx_pos = 0;
    b->waiting = idx;
    s_m[idx].tx_cnt++;
    b->stat.tx_frames++;
    tx_fill(b);
}

static void bus_isr(bus_t *b)
{
    USART_TypeDef *u = b->h->Instance;
    uint32_t isr = u->ISR;

    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
        u->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
        b->stat.uart_err++;
        b->rx_n = 0;
    }

    while (u->ISR & USART_ISR_RXNE_RXFNE) {
        uint8_t c = (uint8_t)u->RDR;
        b->stat.rx_bytes++;
        if (b->rx_n == 0 && c != 0xFD) continue;
        if (b->rx_n == 1 && c != 0xEE) { b->rx_n = (c == 0xFD); if (b->rx_n) b->rx[0] = c; continue; }
        b->rx[b->rx_n++] = c;
        if (b->rx_n < RX_LEN) continue;
        b->rx_n = 0;
        if (crc_ccitt(b->rx, 14) != (uint16_t)(b->rx[14] | (b->rx[15] << 8))) { b->stat.crc_err++; continue; }
        b->stat.rx_frames++;
        parse_frame(b, b->rx);
        if (b->waiting >= 0 && g_unitree_cfg[b->waiting].id == (b->rx[2] & 0x0F)) {
            b->waiting = -1;
            if (b->round_left > 0) { delay_us(UNITREE_GAP_US); send_next(b); }
        }
    }

    if ((u->CR1 & USART_CR1_TXEIE_TXFNFIE) && (u->ISR & USART_ISR_TXE_TXFNF))
        tx_fill(b);
}

/* 串口中断入口: 在 stm32h7xx_it.c 的 USER CODE BEGIN USARTx_IRQn 0 里调用, 然后 return (不走 HAL) */
void unitree_uart_irq(UART_HandleTypeDef *huart)
{
    for (int k = 0; k < UNITREE_BUS_NUM; k++)
        if (s_bus[k].h == huart) { bus_isr(&s_bus[k]); return; }
    /* 没登记电机的总线: 清掉标志, 防止中断卡死 */
    huart->Instance->ICR = 0xFFFFFFFFU;
    while (huart->Instance->ISR & USART_ISR_RXNE_RXFNE) (void)huart->Instance->RDR;
}

/* 串口由 CubeMX 初始化好 (4Mbps, RS485 DE, FIFO), 这里只打开接收和错误中断 */
static int bus_hw_init(bus_t *b, unitree_bus_t id)
{
    b->h = (id == UNITREE_BUS_485_1) ? UNITREE_485_1_HANDLE : UNITREE_485_2_HANDLE;
    if (b->h == NULL) return -1;
    USART_TypeDef *u = b->h->Instance;
    b->irq = (u == USART2) ? USART2_IRQn : (u == USART3) ? USART3_IRQn : USART2_IRQn;
    while (u->ISR & USART_ISR_RXNE_RXFNE) (void)u->RDR;
    u->ICR = 0xFFFFFFFFU;
    u->CR1 |= USART_CR1_RXNEIE_RXFNEIE;
    u->CR3 |= USART_CR3_EIE;
    HAL_NVIC_SetPriority(b->irq, UNITREE_IRQ_PRIO, 0);   /* CubeMX 已经开过, 这里再确认一次 */
    HAL_NVIC_EnableIRQ(b->irq);
    return 0;
}

/* ---------------- 对外接口 ---------------- */
void unitree_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    memset(s_m, 0, sizeof(s_m));
    memset(s_c, 0, sizeof(s_c));
    memset(s_bus, 0, sizeof(s_bus));
    memset(s_slot, -1, sizeof(s_slot));

    for (int i = 0; i < UNITREE_NUM; i++) {
        const unitree_cfg_t *cfg = &g_unitree_cfg[i];
        if (cfg->bus >= UNITREE_BUS_NUM || cfg->id > UNITREE_ID_MAX) {
            printf("UNITREE CFG ERROR: %s bad bus/id\r\n", cfg->name);
            continue;
        }
        if (s_slot[cfg->id] >= 0) {
            printf("UNITREE CFG ERROR: %s id %u duplicated\r\n", cfg->name, cfg->id);
            continue;
        }
        bus_t *b = &s_bus[cfg->bus];
        s_slot[cfg->id] = (int8_t)i;
        b->order[b->n++] = i;
        s_c[i].kp = cfg->pos_kp;
        s_c[i].kw = cfg->pos_kw;
        s_c[i].status = 1;      /* FOC, 全 0 = 卸力 */
    }

    for (int k = 0; k < UNITREE_BUS_NUM; k++) {
        s_bus[k].waiting = -1;
        if (s_bus[k].n == 0) continue;
        if (bus_hw_init(&s_bus[k], (unitree_bus_t)k) != 0)
            printf("UNITREE 485_%d init failed\r\n", k + 1);
    }
    printf("unitree: 485_1 %d motors, 485_2 %d motors\r\n", s_bus[0].n, s_bus[1].n);
    s_ready = 1;
}

/* 485 中断和 TIM6 中断互斥 (只关自己那两路, 不关全局) */
static void irq_off(void) { for (int k = 0; k < UNITREE_BUS_NUM; k++) if (s_bus[k].n) HAL_NVIC_DisableIRQ(s_bus[k].irq); }
static void irq_on(void)  { for (int k = 0; k < UNITREE_BUS_NUM; k++) if (s_bus[k].n) HAL_NVIC_EnableIRQ(s_bus[k].irq); }

/* 1ms: 算每个电机的协议量, 然后每路开一轮 */
void unitree_tick_1ms(void)
{
    if (!s_ready) return;
    uint32_t now = HAL_GetTick();

    for (int i = 0; i < UNITREE_NUM; i++) {
        ctrl_t *c = &s_c[i];
        unitree_motor_t *m = &s_m[i];
        const unitree_cfg_t *cfg = &g_unitree_cfg[i];
        float d = (float)cfg->dir, r = UNITREE_GEAR_RATIO;
        float T = 0, W = 0, P = 0, Kp = 0, Kw = 0;
        uint8_t st = 1;
        unitree_mode_t mode = c->mode;

        if (mode == UNITREE_MODE_RAW) {
            st = c->raw_status; T = c->raw_T; W = c->raw_W; P = c->raw_Pos; Kp = c->raw_Kp; Kw = c->raw_Kw;
        } else if (!m->zero_ok) {
            /* 还没收到过反馈: 发卸力帧探测 */
        } else if (mode == UNITREE_MODE_TORQUE) {
            T = d * c->target / r;
        } else if (mode == UNITREE_MODE_SPEED) {
            c->spd_i += UNITREE_SPD_KI * (c->target - m->out_rad_s) * 0.001f;
            c->spd_i  = clampf(c->spd_i, -UNITREE_SPD_I_MAX, UNITREE_SPD_I_MAX);
            T  = d * c->spd_i / r;
            W  = d * c->target * r;
            Kw = c->kw;
        } else if (mode == UNITREE_MODE_POS) {
            if (c->ref_reset) { c->ref_deg = m->out_deg; c->ref_reset = 0; }
            float step = c->max_spd * RAD2DEG * 0.001f;
            float err = c->target - c->ref_deg, ff = 0;
            if (err > step)       { c->ref_deg += step; ff =  c->max_spd; }
            else if (err < -step) { c->ref_deg -= step; ff = -c->max_spd; }
            else                    c->ref_deg = c->target;
            P  = m->zero_rotor_pos + d * (c->ref_deg / RAD2DEG) * r;
            W  = d * ff * r;
            Kp = c->kp;
            Kw = c->kw;
        }
        /* 离线时不给力 (位置模式重连时 ref_reset 会把目标拉回当前位置) */
        if (mode != UNITREE_MODE_RAW && m->rx_tick && now - m->rx_tick > UNITREE_OFFLINE_MS) {
            T = W = P = Kp = Kw = 0;
            c->spd_i = 0;
            c->ref_reset = 1;
        }

        irq_off();   /* 485 中断里会打包这些量, 改的时候不能被打断 */
        c->status = st; c->T = T; c->W = W; c->Pos = P; c->Kp = Kp; c->Kw = Kw;
        irq_on();
    }

    for (int k = 0; k < UNITREE_BUS_NUM; k++) {
        bus_t *b = &s_bus[k];
        if (b->n == 0) continue;
        irq_off();
        if (b->waiting >= 0) { s_m[b->waiting].timeout_cnt++; b->waiting = -1; }
        b->rx_n = 0;
        b->round_left = b->n;
        send_next(b);
        irq_on();
    }
}

static void set_mode(int idx, unitree_mode_t mode)
{
    if (s_c[idx].mode != mode) {
        if (mode == UNITREE_MODE_POS) s_c[idx].ref_reset = 1;
        s_c[idx].spd_i = 0;   /* 换模式清积分 */
        const unitree_cfg_t *cfg = &g_unitree_cfg[idx];
        s_c[idx].kp = cfg->pos_kp;
        s_c[idx].kw = (mode == UNITREE_MODE_SPEED) ? cfg->spd_kw : cfg->pos_kw;
    }
    s_c[idx].mode = mode;
}

void unitree_set_pos(uint8_t id, float out_deg, float max_rad_s)
{
    int idx = slot(id);
    if (idx < 0) return;
    s_c[idx].max_spd = max_rad_s > 0 ? max_rad_s : UNITREE_DEFAULT_POS_SPD;
    s_c[idx].target = out_deg;
    set_mode(idx, UNITREE_MODE_POS);
}

void unitree_set_speed(uint8_t id, float out_rad_s)
{
    int idx = slot(id);
    if (idx < 0) return;
    s_c[idx].target = out_rad_s;
    set_mode(idx, UNITREE_MODE_SPEED);
}

void unitree_set_torque(uint8_t id, float out_Nm)
{
    int idx = slot(id);
    if (idx < 0) return;
    s_c[idx].target = out_Nm;
    set_mode(idx, UNITREE_MODE_TORQUE);
}

void unitree_set_gain(uint8_t id, float kp, float kw)
{
    int idx = slot(id);
    if (idx < 0) return;
    s_c[idx].kp = kp;
    s_c[idx].kw = kw;
}

void unitree_set_raw(uint8_t id, uint8_t mode, float T, float W, float Pos, float kp, float kw)
{
    int idx = slot(id);
    if (idx < 0) return;
    ctrl_t *c = &s_c[idx];
    c->raw_status = mode; c->raw_T = T; c->raw_W = W; c->raw_Pos = Pos; c->raw_Kp = kp; c->raw_Kw = kw;
    c->mode = UNITREE_MODE_RAW;
}

void unitree_off(uint8_t id)
{
    int idx = slot(id);
    if (idx < 0) return;
    s_c[idx].mode = UNITREE_MODE_OFF;
}

void unitree_reset_zero(uint8_t id)
{
    int idx = slot(id);
    if (idx < 0) return;
    s_m[idx].zero_ok = 0;          /* 下一帧反馈作为新零点 */
    s_c[idx].ref_reset = 1;
}

void unitree_set_zero_ref(uint8_t id, float ref_rotor_rad)
{
    int idx = slot(id);
    if (idx < 0) return;
    irq_off();
    s_m[idx].zero_ref    = ref_rotor_rad;
    s_m[idx].zero_ref_on = 1;
    s_m[idx].zero_ok     = 0;      /* 下一帧反馈按参考角重新定零点 */
    irq_on();
    s_c[idx].ref_reset = 1;
}

uint8_t unitree_is_online(uint8_t id)
{
    int idx = slot(id);
    if (idx < 0 || s_m[idx].rx_tick == 0) return 0;
    return HAL_GetTick() - s_m[idx].rx_tick <= UNITREE_OFFLINE_MS;
}

float unitree_angle_deg(uint8_t id) { int i = slot(id); return i >= 0 ? s_m[i].out_deg : 0; }
float unitree_speed(uint8_t id)     { int i = slot(id); return i >= 0 ? s_m[i].out_rad_s : 0; }
float unitree_torque(uint8_t id)    { int i = slot(id); return i >= 0 ? s_m[i].out_Nm : 0; }
unitree_mode_t unitree_mode(uint8_t id) { int i = slot(id); return i >= 0 ? s_c[i].mode : UNITREE_MODE_OFF; }

uint8_t unitree_is_reached(uint8_t id, float tol_deg)
{
    int idx = slot(id);
    if (idx < 0 || s_c[idx].mode != UNITREE_MODE_POS || !unitree_is_online(id)) return 0;
    return fabsf(s_m[idx].out_deg - s_c[idx].target) < tol_deg;
}

/* 只读查询: 没登记返回 NULL, 不计入 unknown_id (打印时会逐个 ID 扫一遍) */
static int peek(uint8_t id) { return id <= UNITREE_ID_MAX ? s_slot[id] : -1; }
const unitree_motor_t *unitree_get(uint8_t id) { int i = peek(id); return i >= 0 ? &s_m[i] : NULL; }
const unitree_cfg_t   *unitree_cfg(uint8_t id) { int i = peek(id); return i >= 0 ? &g_unitree_cfg[i] : NULL; }
const unitree_bus_stat_t *unitree_bus_stat(unitree_bus_t bus) { return bus < UNITREE_BUS_NUM ? &s_bus[bus].stat : NULL; }
