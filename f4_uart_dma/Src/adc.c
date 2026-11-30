#include "adc.h"
#include "clock.h"

/* ---------- RCC ---------- */
#define RCC_BASE     0x40023800UL
#define RCC_APB2ENR  (*(volatile uint32_t *)(RCC_BASE + 0x44UL))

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

static adc_stats_t g_adc;

const adc_stats_t *adc_stats(void) { return &g_adc; }

static void delay_us(uint32_t us)
{
    uint32_t t0 = DWT_CYCCNT;
    while ((DWT_CYCCNT - t0) < US_CYC(us)) { }
}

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

int adc_read_raw(uint8_t channel, uint32_t nsamples, uint32_t *raw_out)
{
    if ((channel > 18U) || (raw_out == (void *)0)) {
        return -1;
    }
    if (nsamples == 0U) {
        nsamples = 1U;
    }
    if (nsamples > 64U) {
        nsamples = 64U;
    }

    set_sampling(channel);
    ADC1_SQR1 = 0UL;                         /* L=0 -> одна конверсия */
    ADC1_SQR3 = channel;                     /* SQ1 */

    uint32_t acc = 0U;
    for (uint32_t i = 0U; i < nsamples; i++) {
        ADC1_SR = 0UL;                       /* сброс EOC/OVR/STRT */
        ADC1_CR2 |= CR2_SWSTART;

        uint32_t t0 = DWT_CYCCNT;
        while (!(ADC1_SR & SR_EOC)) {
            if ((DWT_CYCCNT - t0) > MS_CYC(1U)) {
                g_adc.timeouts++;            /* граница ожидания: 1 мс */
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

    *raw_out = acc / nsamples;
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
