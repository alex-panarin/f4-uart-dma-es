#include "adc.h"
#include "clock.h"

/* ---------- RCC ---------- */
#define RCC_BASE     0x40023800UL
#define RCC_APB2ENR  (*(volatile uint32_t *)(RCC_BASE + 0x44UL))
#define RCC_AHB1ENR   (*(volatile uint32_t *)(RCC_BASE + 0x30UL))
#define RCC_APB1ENR  (*(volatile uint32_t *)(RCC_BASE + 0x40UL))
/* ---------- ADC1 ---------- */
#define ADC1_BASE  0x40012000UL
#define ADC1_SR    (*(volatile uint32_t *)(ADC1_BASE + 0x00UL))
#define ADC1_CR1   (*(volatile uint32_t *)(ADC1_BASE + 0x04UL))
#define ADC1_CR2   (*(volatile uint32_t *)(ADC1_BASE + 0x08UL))
#define ADC1_SMPR1 (*(volatile uint32_t *)(ADC1_BASE + 0x0CUL))
#define ADC1_SMPR2 (*(volatile uint32_t *)(ADC1_BASE + 0x10UL))
#define ADC1_SQR1  (*(volatile uint32_t *)(ADC1_BASE + 0x2CUL))
#define ADC1_SQR3  (*(volatile uint32_t *)(ADC1_BASE + 0x34UL))
#define ADC1_DR    (*(volatile uint32_t *)(ADC1_BASE + 0x4CUL))

/* Общий блок ADC (CSR/CCR/CDR) */
#define ADC_CCR    (*(volatile uint32_t *)0x40012304UL)

#define SR_EOC      (1UL << 1)
#define SR_OVR      (1UL << 5)
#define CR2_ADON    (1UL << 0)
#define CR2_EOCS    (1UL << 10)
#define CR2_SWSTART (1UL << 30)

#define CCR_ADCPRE_MASK (0x3UL << 16)
#define CCR_ADCPRE_DIV4 (0x1UL << 16)
#define CCR_VBATE       (1UL << 22)
#define CCR_TSVREFE     (1UL << 23)

/* Backup: калибровка переживает Stop и сброс */
#define BKP_ADC_VREF  (*(volatile uint32_t *)0x40002870UL)  /* BKP8R */
#define BKP_ADC_MAGIC (*(volatile uint32_t *)0x40002874UL)  /* BKP9R */
#define ADC_CAL_MAGIC 0x41444331UL   /* 'ADC1' */

#define DWT_CYCCNT (*(volatile uint32_t *)0xE0001004UL)
#define US_CYC(n)  ((uint32_t)(n) * (HCLK_HZ / 1000000U))
#define MS_CYC(n)  ((uint32_t)(n) * (HCLK_HZ / 1000U))

/* TIM2: APB1 таймер, 84 МГц */
#define TIM2_BASE 0x40000000UL
#define TIM2_CR1  (*(volatile uint32_t *)(TIM2_BASE + 0x00UL))
#define TIM2_CR2  (*(volatile uint32_t *)(TIM2_BASE + 0x04UL))
#define TIM2_EGR  (*(volatile uint32_t *)(TIM2_BASE + 0x14UL))
#define TIM2_PSC  (*(volatile uint32_t *)(TIM2_BASE + 0x28UL))
#define TIM2_ARR  (*(volatile uint32_t *)(TIM2_BASE + 0x2CUL))

/* DMA2 Stream4, Channel 0 = ADC1  (по RM0090 Rev 22) */
#define DMA2_BASE   0x40026400UL
#define DMA2_S4CR   (*(volatile uint32_t *)(DMA2_BASE + 0x70UL + 0x00UL))
#define DMA2_S4NDTR (*(volatile uint32_t *)(DMA2_BASE + 0x70UL + 0x04UL))
#define DMA2_S4PAR  (*(volatile uint32_t *)(DMA2_BASE + 0x70UL + 0x08UL))
#define DMA2_S4M0AR (*(volatile uint32_t *)(DMA2_BASE + 0x70UL + 0x0CUL))
#define DMA2_HISR  (*(volatile uint32_t *)(DMA2_BASE + 0x04UL))
#define DMA2_HIFCR (*(volatile uint32_t *)(DMA2_BASE + 0x0CUL))
#define DMA_TCIF4  (1UL << 5)
#define DMA_TCIE   (1UL << 2)

#define NVIC_ISER1 (*(volatile uint32_t *)0xE000E104UL)
#define DMA2_STREAM4_IRQN 60U

static volatile uint32_t g_dma_wraps = 0U;

#define ADC1_DR_ADDR (ADC1_BASE + 0x4CUL)

#define CR2_DMA     (1UL << 8)
#define CR2_DDS     (1UL << 9)
#define CR2_EXTEN_RISE (0x1UL << 28)
#define CR2_EXTSEL_TIM2TRGO (0x6UL << 24)

static adc_stats_t g_adc;
static uint16_t g_sample_buf[ADC_BUF_SAMPLES * ADC_NUM_CH];
static uint32_t g_sampling = 0U;
static uint32_t g_rate_hz = 0U;
static uint32_t g_total_hw = 0U;   /* полуслова, монотонно */

const adc_stats_t *adc_stats(void) { return &g_adc; }

#define TIM2_CNT (*(volatile uint32_t *)(TIM2_BASE + 0x24UL))

uint32_t adc_sample_dbg_sr(void)      { return ADC1_SR; }
uint32_t adc_sample_dbg_tim_cnt(void) { return TIM2_CNT; }
uint32_t adc_sample_dbg_tim_cr1(void) { return TIM2_CR1; }
uint32_t adc_sample_dbg_dma_cr(void)  { return DMA2_S4CR; }
uint32_t adc_sample_dbg_wraps(void)   { return g_dma_wraps; }
uint32_t adc_sample_dbg_active(void)  { return g_sampling; }

static void delay_us(uint32_t us)
{
    uint32_t t0 = DWT_CYCCNT;
    while ((DWT_CYCCNT - t0) < US_CYC(us)) { }
}

uint32_t adc_sample_active(void) { return g_sampling; }
uint32_t adc_sample_ndtr(void)   { return DMA2_S4NDTR; }
uint32_t adc_sample_rate(void)   { return g_rate_hz; }

/* Время выборки: 480 тактов для внутренних, 112 для внешних. */
static void set_sampling(uint8_t ch)
{
    uint32_t val = (ch >= 16U) ? 7U : 5U;   /* 7=480, 5=112 */
    if (ch <= 9U) {
        uint32_t sh = ch * 3U;
        ADC1_SMPR2 = (ADC1_SMPR2 & ~(0x7UL << sh)) | (val << sh);
    } else {
        uint32_t sh = (ch - 10U) * 3U;
        ADC1_SMPR1 = (ADC1_SMPR1 & ~(0x7UL << sh)) | (val << sh);
    }
}

void adc_sample_probe(uint32_t out[16])
{
    out[0]  = RCC_APB1ENR;
    out[1]  = RCC_AHB1ENR;
    out[2]  = TIM2_CR1;
    out[3]  = TIM2_CR2;
    out[4]  = TIM2_PSC;
    out[5]  = TIM2_ARR;
    out[6]  = TIM2_CNT;
    out[7]  = DMA2_S4NDTR;
    out[8]  = DMA2_HISR;
    out[9]  = ADC1_CR2;
    out[10] = ADC1_SQR1;
    out[11] = ADC1_SR;

    delay_us(1000U);                 /* 1 мс: должен ли CNT уйти? */

    out[12] = TIM2_CNT;
    out[13] = DMA2_S4NDTR;
    out[14] = g_dma_wraps;
    out[15] = g_sampling;
}

int adc_sample_start(uint32_t rate_hz)
{
    if (g_sampling) {
        adc_sample_stop();
    }
    if ((rate_hz < 15U) || (rate_hz > 14000U)) {
        return -1;
    }


    /* --- TIM2: тактируем, но держим остановленным --- */
    RCC_APB1ENR |= (1UL << 0);             /* TIM2EN */
    __asm volatile ("dsb sy" ::: "memory");
    (void)RCC_APB1ENR;                     /* readback: такт точно дошёл */
    if (!(RCC_APB1ENR & 1UL)) {
        return -2;                         /* такт не включился */
    }

    /* --- TIM2: частота --- */
    TIM2_CR1 = 0UL;
    TIM2_PSC = 83U;
    TIM2_ARR = (1000000UL / rate_hz) - 1U;
    TIM2_EGR = (1UL << 0);
    TIM2_CR2 = (0x2UL << 4);

    /* --- АЦП: конфигурируем ТОЛЬКО при выключенном питании --- */
    ADC1_CR2 &= ~CR2_ADON;                 /* выключить АЦП */
    delay_us(5U);

    set_sampling(ADC_CH_VREFINT);
    set_sampling(ADC_CH_TEMP);
    set_sampling(ADC_CH_VBAT);

    ADC1_CR1 = (1UL << 8);                 /* SCAN=1, RES=00 (12 бит) */
    ADC1_SQR1 = (2UL << 20);               /* L=2 -> 3 конверсии */
    ADC1_SQR3 = ((uint32_t)ADC_CH_VREFINT << 0)
              | ((uint32_t)ADC_CH_TEMP    << 5)
              | ((uint32_t)ADC_CH_VBAT    << 10);

    /* CR2 пока без ADON */
    ADC1_CR2 = CR2_EOCS | CR2_DMA | CR2_DDS
             | CR2_EXTEN_RISE | CR2_EXTSEL_TIM2TRGO;

	TIM2_CR1 = (1UL << 0);     /* CEN = 1 (Counter enable) */

    /* --- DMA2 Stream4 Ch0: ADC_DR -> буфер, по кругу --- */
    RCC_AHB1ENR |= (1UL << 22);
    __asm volatile ("dsb sy" ::: "memory");

    DMA2_S4CR = 0UL;
    while (DMA2_S4CR & 1UL) { }            /* дождаться остановки */

    /* сбросить ВСЕ флаги Stream4, не только TC */
    DMA2_HIFCR = (1UL << 0) | (1UL << 2) | (1UL << 3) | (1UL << 4) | (1UL << 5);
    DMA2_S4NDTR = ADC_BUF_SAMPLES * ADC_NUM_CH;
    DMA2_S4PAR  = ADC1_DR_ADDR;
    DMA2_S4M0AR = (uint32_t)g_sample_buf;

    DMA2_S4CR = (0x0UL << 25)              /* CHSEL = 0 (ADC1) */
              | (0x2UL << 16)              /* PL = high */
              | (0x1UL << 13)              /* MSIZE = 16 бит */
              | (0x1UL << 11)              /* PSIZE = 16 бит */
              | (1UL << 10)                /* MINC */
              | (1UL << 8)                 /* CIRC */
              | (0x0UL << 6);              /* DIR = P2M */

    g_dma_wraps = 0U;
    g_total_hw  = 0U;
    g_rate_hz   = rate_hz;

    DMA2_HIFCR = (1UL << 0) | (1UL << 2) | (1UL << 3) | (1UL << 4) | (1UL << 5);

    /* --- порядок включения: DMA -> АЦП -> таймер --- */
    DMA2_S4CR |= (1UL << 0);               /* 1. DMA готов принимать */
    while (!(DMA2_S4CR & 1UL)) { }         /* дождаться фактического включения */

    ADC1_SR = 0UL;                          /* 2. сброс флагов */
    ADC1_CR2 |= CR2_ADON;                  /*    включить АЦП */
    delay_us(20U);                          /*    стабилизация */

    TIM2_CR1 |= (1UL << 0);
    while (!(TIM2_CR1 & 1UL)) { }               /* 3. таймер -> триггеры */

    g_sampling = 1U;
    return 0;
}

void adc_sample_poll(void)
{
    if (!g_sampling) {
        return;
    }
    if (DMA2_HISR & DMA_TCIF4) {
        DMA2_HIFCR = DMA_TCIF4;      /* write-1-to-clear */
        g_dma_wraps++;
    }
}

static void adc_sample_update(void)
{
	adc_sample_poll();               /* подхватить отложенный оборот */
    uint32_t total = ADC_BUF_SAMPLES * ADC_NUM_CH;
    uint32_t w1, w2, ndtr;

    /* согласованное чтение счётчика оборотов и NDTR */
    do {
        w1   = g_dma_wraps;
        ndtr = DMA2_S4NDTR;
        w2   = g_dma_wraps;
    } while (w1 != w2);

    uint32_t pos = total - ndtr;
    if (ndtr == 0U) {
        pos = total;               /* цикл завершён, ISR ещё мог не отработать */
    }

    uint32_t hw = w1 * total + pos;
    if (hw < g_total_hw) {
        hw = g_total_hw;           /* монотонность */
    }
    g_total_hw = hw;
}

int adc_sample_stop(void)
{
    if (!g_sampling) {
        return 0;
    }

    adc_sample_update();
    TIM2_CR1 &= ~(1UL << 0);                   /* стоп таймер */
    DMA2_S4CR &= ~(1UL << 0);              		/* стоп DMA */
    DMA2_S4CR &= ~DMA_TCIE;

    /* вернуть АЦП в режим одиночных чтений Дня 25 */
    ADC1_CR1 = 0UL;
    ADC1_CR2 = CR2_ADON | CR2_EOCS;

    g_sampling = 0U;
    return 0;
}

uint32_t adc_sample_count(void)
{
    if (g_sampling) {
        adc_sample_update();
    }
    return g_total_hw / ADC_NUM_CH;
}

uint32_t adc_sample_latest_mv(uint32_t *vdda_out, uint32_t *ts_out, uint32_t *vbat_out)
{
    if (g_sampling) {
        adc_sample_update();
    }
    uint32_t n = g_total_hw / ADC_NUM_CH;
    if (n == 0U) {
        return 0U;
    }

    uint32_t idx  = (n - 1U) % ADC_BUF_SAMPLES;
    uint32_t base = idx * ADC_NUM_CH;

    uint32_t vref_raw = g_sample_buf[base + 0];
    uint32_t ts_raw   = g_sample_buf[base + 1];
    uint32_t vbat_raw = g_sample_buf[base + 2];
    if (vref_raw == 0U) {
        return 0U;
    }

    uint32_t vref_mv = g_adc.cal_present ? g_adc.vrefint_mv : ADC_VREFINT_TYP_MV;
    uint32_t vdda    = (vref_mv * ADC_FULL_SCALE) / vref_raw;
    uint32_t ts_mv   = (ts_raw * vdda) / ADC_FULL_SCALE;
    uint32_t vbat_mv = ((vbat_raw * vdda) / ADC_FULL_SCALE) * ADC_VBAT_DIV;

    if (vdda_out)  *vdda_out  = vdda;
    if (ts_out)    *ts_out    = ts_mv;
    if (vbat_out)  *vbat_out  = vbat_mv;
    return n;
}


void adc_init(void)
{
    RCC_APB2ENR |= (1UL << 8);              /* ADC1EN */
    __asm volatile ("dsb sy" ::: "memory");

    /* PCLK2/4 = 21 МГц — в пределах 36 МГц */
    ADC_CCR = (ADC_CCR & ~CCR_ADCPRE_MASK) | CCR_ADCPRE_DIV4;

    /* Включаем внутренние источники и ждём их запуска. */
    ADC_CCR |= (CCR_TSVREFE | CCR_VBATE);

    ADC1_CR1 = 0UL;                          /* RES=00 (12 бит), SCAN=0 */
    ADC1_CR2 = CR2_ADON | CR2_EOCS;          /* одиночные, без DMA */

    delay_us(20U);                           /* tSTAB + запуск TS/VREF */

    if (BKP_ADC_MAGIC == ADC_CAL_MAGIC) {
        g_adc.vrefint_mv  = BKP_ADC_VREF;
        g_adc.cal_present = 1U;
    } else {
        g_adc.vrefint_mv  = ADC_VREFINT_TYP_MV;
        g_adc.cal_present = 0U;
    }
}
int adc_read_sum(uint8_t channel, uint32_t nsamples, uint32_t *sum_out)
{
    if (g_sampling) {
        return -1;
    }
    if ((channel > 18U) || (sum_out == (void *)0)) {
        return -1;
    }
    if (nsamples == 0U) {
        nsamples = 1U;
    }
    if (nsamples > 64U) {
        nsamples = 64U;
    }

    set_sampling(channel);
    ADC1_SQR1 = 0UL;
    ADC1_SQR3 = channel;

    uint32_t acc = 0U;
    for (uint32_t i = 0U; i < nsamples; i++) {
        ADC1_SR = 0UL;
        ADC1_CR2 |= CR2_SWSTART;

        uint32_t t0 = DWT_CYCCNT;
        while (!(ADC1_SR & SR_EOC)) {
            if ((DWT_CYCCNT - t0) > MS_CYC(1U)) {
                g_adc.timeouts++;
                return -1;
            }
        }
        if (ADC1_SR & SR_OVR) {
            g_adc.overruns++;
            ADC1_SR = 0UL;
        }
        acc += (ADC1_DR & 0xFFFU);
        g_adc.conversions++;
    }

    *sum_out = acc;
    return 0;
}

int adc_read_raw(uint8_t channel, uint32_t nsamples, uint32_t *raw_out)
{
    if (nsamples == 0U) {
        nsamples = 1U;
    }
    if (nsamples > 64U) {
        nsamples = 64U;
    }
    uint32_t sum = 0U;
    int rc = adc_read_sum(channel, nsamples, &sum);
    if (rc != 0) {
        return rc;
    }
    if (raw_out) {
        *raw_out = sum / nsamples;
    }
    return 0;
}


uint32_t adc_vdda_mv(void)
{
    uint32_t code = 0U;
    if (adc_read_raw(ADC_CH_VREFINT, 16U, &code) != 0) {
        return 0U;
    }
    if (code == 0U) {
        return 0U;
    }

    uint32_t vref = g_adc.cal_present ? g_adc.vrefint_mv : ADC_VREFINT_TYP_MV;
    uint32_t vdda = (vref * ADC_FULL_SCALE) / code;
    g_adc.last_vdda_mv = vdda;
    return vdda;
}

uint32_t adc_raw_to_mv(uint32_t raw, uint8_t channel)
{
    uint32_t vdda = g_adc.last_vdda_mv;
    if (vdda == 0U) {
        vdda = adc_vdda_mv();
    }
    uint32_t mv = (raw * vdda) / ADC_FULL_SCALE;
    if (channel == ADC_CH_VBAT) {
        mv *= ADC_VBAT_DIV;                  /* мост /4 */
    }
    return mv;
}

int adc_calibrate(uint32_t vdda_measured_mv)
{
    /* правдоподобный диапазон питания */
    if ((vdda_measured_mv < 1800U) || (vdda_measured_mv > 3600U)) {
        return -1;
    }

    uint32_t code = 0U;
    if (adc_read_raw(ADC_CH_VREFINT, 64U, &code) != 0) {
        return -1;
    }
    if (code == 0U) {
        return -1;
    }

    /* обратный ход: свой VREFINT из известного VDDA */
    uint32_t vref = (vdda_measured_mv * code) / ADC_FULL_SCALE;

    g_adc.vrefint_mv  = vref;
    g_adc.cal_present = 1U;
    BKP_ADC_VREF      = vref;
    BKP_ADC_MAGIC     = ADC_CAL_MAGIC;

    g_adc.last_vdda_mv = 0U;                 /* пересчитать при следующем чтении */
    return 0;
}
