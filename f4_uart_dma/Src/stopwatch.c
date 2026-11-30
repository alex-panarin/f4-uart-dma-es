#include "stopwatch.h"
#include "logger.h"
#include "rtc.h"
#include "power.h"
#include "clock.h"

/* ---------- GPIO / RCC ---------- */
#define GPIOE_BASE 0x40021000UL
#define GPIO_MODER(b) (*(volatile uint32_t *)((b) + 0x00UL))
#define GPIO_PUPDR(b) (*(volatile uint32_t *)((b) + 0x0CUL))

#define RCC_BASE     0x40023800UL
#define RCC_AHB1ENR  (*(volatile uint32_t *)(RCC_BASE + 0x30UL))
#define RCC_APB2ENR  (*(volatile uint32_t *)(RCC_BASE + 0x44UL))

/* ---------- SYSCFG / EXTI ---------- */
#define SYSCFG_BASE    0x40013800UL
#define SYSCFG_EXTICR(n) (*(volatile uint32_t *)(SYSCFG_BASE + 0x08UL + (n) * 4UL))

#define EXTI_BASE 0x40013C00UL
#define EXTI_IMR  (*(volatile uint32_t *)(EXTI_BASE + 0x00UL))
#define EXTI_FTSR (*(volatile uint32_t *)(EXTI_BASE + 0x0CUL))
#define EXTI_PR   (*(volatile uint32_t *)(EXTI_BASE + 0x14UL))

#define NVIC_ISER0 (*(volatile uint32_t *)0xE000E100UL)

#define DWT_CYCCNT (*(volatile uint32_t *)0xE0001004UL)
#define MS_CYC(n)  ((uint32_t)(n) * (HCLK_HZ / 1000U))

/* ---------- Backup: секундомер переживает питание ---------- */
#define BKP_SW_MAGIC (*(volatile uint32_t *)0x40002864UL)  /* BKP5R */
#define BKP_SW_EPOCH (*(volatile uint32_t *)0x40002868UL)  /* BKP6R */
#define BKP_SW_SUB   (*(volatile uint32_t *)0x4000286CUL)  /* BKP7R */
#define SW_MAGIC_VAL 0x53572152UL

/* ---------- Кнопки по схеме: K0=PE4, K1=PE3, активны на землю ---------- */
typedef struct {
    uint8_t pin;      /* порт один для обеих — E */
} btn_def_t;

static const btn_def_t g_btns[2] = {
    { 4U },   /* BTN_RUN = K0 = PE4 */
    { 3U },   /* BTN_AUX = K1 = PE3 */
};

typedef struct {
    uint8_t  running;
    uint32_t start_epoch;
    uint16_t start_sub;
    uint32_t lap_count;
    uint32_t stopped_elapsed_ms;
} sw_state_t;

static sw_state_t g_sw;
static uint32_t g_sw_auto = 0U;
static volatile uint32_t g_btn_event = BTN_NONE;

/* ---------- настройка кнопок ---------- */

void btn_init(void)
{
    RCC_AHB1ENR |= (1UL << 4);      /* GPIOE */
    RCC_APB2ENR |= (1UL << 14);     /* SYSCFG */
    __asm volatile ("dsb sy" ::: "memory");

    for (uint32_t i = 0U; i < 2U; i++) {
        uint8_t pin = g_btns[i].pin;

        /* вход с подтяжкой к питанию */
        GPIO_MODER(GPIOE_BASE) &= ~(0x3UL << (pin * 2));
        GPIO_PUPDR(GPIOE_BASE) = (GPIO_PUPDR(GPIOE_BASE) & ~(0x3UL << (pin * 2)))
                                 | (0x1UL << (pin * 2));

        /* EXTI pin -> порт E (idx 4) */
        uint32_t r = pin / 4U, sh = (pin % 4U) * 4U;
        SYSCFG_EXTICR(r) = (SYSCFG_EXTICR(r) & ~(0xFUL << sh)) | (0x4UL << sh);

        EXTI_FTSR |= (1UL << pin);   /* спадающий фронт: нажатие на землю */
        EXTI_IMR  |= (1UL << pin);

        /* EXTI3 = IRQ9, EXTI4 = IRQ10 */
        NVIC_ISER0 |= (1UL << (6U + pin));
    }
}

/* ---------- ISR ---------- */

static void btn_scan(void)
{
    for (uint32_t i = 0U; i < 2U; i++) {
        uint32_t line = g_btns[i].pin;
        if (EXTI_PR & (1UL << line)) {
            EXTI_PR = (1UL << line);
            g_btn_event = BTN_RUN + i;
        }
    }
}

void EXTI3_IRQHandler(void) { btn_scan(); }
void EXTI4_IRQHandler(void) { btn_scan(); }

/* ---------- секундомер ---------- */

uint32_t sw_running(void)     { return g_sw.running; }
uint32_t sw_lap_count(void)   { return g_sw.lap_count; }
uint32_t sw_start_epoch(void) { return g_sw.start_epoch; }

uint32_t sw_elapsed_ms(void)
{
    if (!g_sw.running) {
        return g_sw.stopped_elapsed_ms;
    }
    rtc_time_t t;
    rtc_get(&t);
    int32_t d = (int32_t)(rtc_epoch(&t) - g_sw.start_epoch) * 1000
                + (int32_t)t.sub_ms - (int32_t)g_sw.start_sub;
    return (d > 0) ? (uint32_t)d : 0U;
}

void sw_init(void)
{
    if (BKP_SW_MAGIC == SW_MAGIC_VAL) {
        g_sw.running     = 1U;
        g_sw.start_epoch = BKP_SW_EPOCH;
        g_sw.start_sub   = (uint16_t)BKP_SW_SUB;
    } else {
        g_sw.running = 0U;
    }
    g_sw.lap_count = 0U;
    g_sw.stopped_elapsed_ms = 0U;
    g_sw_auto = 0U;
    g_btn_event = BTN_NONE;
}

void sw_start(void)
{
    if (g_sw.running) {
        return;
    }
    rtc_time_t t;
    rtc_get(&t);
    g_sw.running     = 1U;
    g_sw.start_epoch = rtc_epoch(&t);
    g_sw.start_sub   = t.sub_ms;
    g_sw.lap_count   = 0U;

    BKP_SW_EPOCH = g_sw.start_epoch;
    BKP_SW_SUB   = g_sw.start_sub;
    BKP_SW_MAGIC = SW_MAGIC_VAL;

    logger_log_event(LOG_TYPE_SW_START, 0U);
}

void sw_stop(void)
{
    if (!g_sw.running) {
        return;
    }
    uint32_t el = sw_elapsed_ms();
    g_sw.running = 0U;
    g_sw.stopped_elapsed_ms = el;
    BKP_SW_MAGIC = 0U;
    logger_log_event(LOG_TYPE_SW_STOP, el);
    logger_flush();
}

void sw_lap(void)
{
    if (!g_sw.running) {
        return;
    }
    g_sw.lap_count++;
    logger_log_event(LOG_TYPE_SW_LAP, sw_elapsed_ms());
}

void sw_reset(void)
{
    g_sw.running = 0U;
    g_sw.stopped_elapsed_ms = 0U;
    g_sw.lap_count = 0U;
    BKP_SW_MAGIC = 0U;
    logger_log_event(LOG_TYPE_SW_RESET, 0U);
}

/* ---------- автономный режим ---------- */

void sw_arm(void)         { g_sw_auto = 1U; }
uint32_t sw_is_auto(void) { return g_sw_auto; }

void sw_disarm(void)
{
    g_sw_auto = 0U;
    logger_flush();
}

static void debounce_delay(void)
{
    uint32_t t0 = DWT_CYCCNT;
    while ((DWT_CYCCNT - t0) < MS_CYC(30U)) { }
}

void stopwatch_sleep_cycle(void)
{
    power_stop_ex(0);

    if (g_btn_event != BTN_NONE) {
        uint32_t b = g_btn_event;
        g_btn_event = BTN_NONE;
        debounce_delay();

        switch (b) {
        case BTN_RUN:
            if (g_sw.running) {
                sw_stop();
            } else {
                sw_start();
            }
            break;
        case BTN_AUX:                 /* K1: круг при ходе, сброс при останове */
            if (g_sw.running) {
                sw_lap();
            } else {
                sw_reset();
            }
            break;
        default:
            break;
        }
        logger_flush();
    } else if (rtc_wake_flag()) {
        rtc_clear_wake();
    } else {
        g_sw_auto = 0U;               /* UART-пробуждение: пауза, хост говорит */
    }
}
