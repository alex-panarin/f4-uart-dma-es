#ifndef ADC_H
#define ADC_H

#include <stdint.h>

/*
 * ADC1, 12 бит, одиночные преобразования с усреднением.
 *
 * Такт: PCLK2 = 84 МГц, ADCPRE = /4 -> 21 МГц (предел 36 МГц).
 * Внутренние каналы STM32F407:
 *   16 = TS (датчик температуры кристалла)
 *   17 = VREFINT (~1.21 В)
 *   18 = VBAT/2
 * Внешние: 0..15.
 *
 * Милливольты получаем через VDDA, вычисленное по VREFINT.
 * VREFINT калибруется один раз по мультиметру и хранится в backup.
 */

#define ADC_CH_TEMP     16U
#define ADC_CH_VREFINT  17U
#define ADC_CH_VBAT     18U

#define ADC_VREFINT_TYP_MV 1210U   /* datasheet typ, разброс 1180..1240 */
#define ADC_VBAT_DIV       2U      /* мост на F4 делит на 2 */
#define ADC_FULL_SCALE     4095U

/* Периодическая выборка: скан [VREFINT, TS, VBAT] по таймеру через DMA. */
#define ADC_NUM_CH       3U
#define ADC_BUF_SAMPLES  128U

int      adc_sample_start(uint32_t rate_hz);
int      adc_sample_stop(void);
uint32_t adc_sample_active(void);
uint32_t adc_sample_count(void);
uint32_t adc_sample_latest_mv(uint32_t *vdda, uint32_t *ts, uint32_t *vbat);
uint32_t adc_sample_ndtr(void);
uint32_t adc_sample_rate(void);
void adc_sample_poll(void);
/* Сумма N отсчётов без деления — для передискретизации с сохранением дроби. */
int adc_read_sum(uint8_t channel, uint32_t nsamples, uint32_t *sum_out);

uint32_t adc_sample_dbg_sr(void);
uint32_t adc_sample_dbg_tim_cnt(void);
uint32_t adc_sample_dbg_tim_cr1(void);
uint32_t adc_sample_dbg_dma_cr(void);
uint32_t adc_sample_dbg_wraps(void);
uint32_t adc_sample_dbg_active(void);
void adc_sample_probe(uint32_t out[16]);

typedef struct {
    uint32_t conversions;
    uint32_t timeouts;
    uint32_t overruns;
    uint32_t cal_present;    /* 0 = даташит-типовое, 1 = калибровано */
    uint32_t vrefint_mv;
    uint32_t last_vdda_mv;
} adc_stats_t;

void     adc_init(void);
int      adc_read_raw(uint8_t channel, uint32_t nsamples, uint32_t *raw_out);
uint32_t adc_vdda_mv(void);
uint32_t adc_raw_to_mv(uint32_t raw, uint8_t channel);
int      adc_calibrate(uint32_t vdda_measured_mv);

const adc_stats_t *adc_stats(void);

#endif /* ADC_H */
