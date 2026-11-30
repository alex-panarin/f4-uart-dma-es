#include "temp.h"
#include "adc.h"

/* Backup: BKP10..15 */
#define BKP_TS_MAGIC  (*(volatile uint32_t *)0x40002878UL)
#define BKP_TS_V25    (*(volatile uint32_t *)0x4000287CUL)
#define BKP_TS_SLOPE  (*(volatile uint32_t *)0x40002880UL)
#define BKP_TS_OFF    (*(volatile uint32_t *)0x40002884UL)
#define BKP_TS_P1V    (*(volatile uint32_t *)0x40002888UL)
#define BKP_TS_P1T    (*(volatile uint32_t *)0x4000288CUL)
#define TS_MAGIC_VAL  0x54533030UL   /* 'TS00': младший ниббл свободен под cal_mode */

static temp_state_t g_ts;

const temp_state_t *temp_state(void) { return &g_ts; }

static void backup_save(void)
{
    BKP_TS_V25   = g_ts.v25_uV;
    BKP_TS_SLOPE = g_ts.slope_uV;
    BKP_TS_OFF   = (uint32_t)g_ts.offset_cdeg;
    BKP_TS_P1V   = g_ts.p1_v_uV;
    BKP_TS_P1T   = (uint32_t)g_ts.p1_cdeg;
    BKP_TS_MAGIC = TS_MAGIC_VAL | (g_ts.cal_mode & 0xFU);
}

void temp_init(void)
{
    g_ts.v25_uV      = TS_V25_UV_DEFAULT;
    g_ts.slope_uV    = TS_SLOPE_UV_DEFAULT;
    g_ts.offset_cdeg = 0;
    g_ts.cal_mode    = 0U;
    g_ts.p1_v_uV     = 0U;
    g_ts.p1_cdeg     = 0;
    g_ts.reads       = 0U;

    if ((BKP_TS_MAGIC & ~0xFUL) == TS_MAGIC_VAL) {
        g_ts.v25_uV      = BKP_TS_V25;
        g_ts.slope_uV    = BKP_TS_SLOPE;
        g_ts.offset_cdeg = (int32_t)BKP_TS_OFF;
        g_ts.p1_v_uV     = BKP_TS_P1V;
        g_ts.p1_cdeg     = (int32_t)BKP_TS_P1T;
        g_ts.cal_mode    = BKP_TS_MAGIC & 0xFU;

        if ((g_ts.slope_uV < 1000U) || (g_ts.slope_uV > 5000U)) {
            g_ts.slope_uV = TS_SLOPE_UV_DEFAULT;
        }
        if ((g_ts.v25_uV < 500000U) || (g_ts.v25_uV > 1100000U)) {
            g_ts.v25_uV = TS_V25_UV_DEFAULT;
        }
    }
}

static uint32_t sum_to_uV(uint32_t sum, uint32_t n, uint32_t vdda_mv)
{
    uint64_t num = (uint64_t)sum * (uint64_t)vdda_mv * 1000ULL;
    uint64_t den = (uint64_t)ADC_FULL_SCALE * (uint64_t)n;
    return (uint32_t)(num / den);
}

static int32_t uV_to_cdeg(uint32_t v_uV)
{
    int32_t dv    = (int32_t)v_uV - (int32_t)g_ts.v25_uV;
    int32_t slope = (int32_t)g_ts.slope_uV;
    if (slope < 500) {
        slope = (int32_t)TS_SLOPE_UV_DEFAULT;
    }
    int32_t t = 2500 + (int32_t)(((int64_t)dv * 100) / slope);
    return t + g_ts.offset_cdeg;
}

static int measure_uV(uint32_t *v_uV)
{
    uint32_t vdda = adc_vdda_mv();
    if (vdda == 0U) {
        return -1;
    }
    uint32_t sum = 0U;
    if (adc_read_sum(ADC_CH_TEMP, TS_NSAMPLES, &sum) != 0) {
        return -1;
    }
    *v_uV = sum_to_uV(sum, TS_NSAMPLES, vdda);
    return 0;
}

int temp_read(int32_t *cdeg, uint32_t *raw, uint32_t *mv)
{
    uint32_t vdda = adc_vdda_mv();
    if (vdda == 0U) {
        return -1;
    }
    uint32_t sum = 0U;
    if (adc_read_sum(ADC_CH_TEMP, TS_NSAMPLES, &sum) != 0) {
        return -1;
    }

    uint32_t v_uV = sum_to_uV(sum, TS_NSAMPLES, vdda);
    int32_t  t    = uV_to_cdeg(v_uV);

    if (cdeg) { *cdeg = t; }
    if (raw)  { *raw  = sum / TS_NSAMPLES; }
    if (mv)   { *mv   = v_uV / 1000U; }
    g_ts.reads++;
    return 0;
}

static int ref_ok(int32_t r)
{
    return ((r >= -4000) && (r <= 12500));
}

int temp_cal1(int32_t ref_cdeg)
{
    if (!ref_ok(ref_cdeg)) {
        return -1;
    }

    int32_t save = g_ts.offset_cdeg;
    g_ts.offset_cdeg = 0;

    uint32_t v_uV = 0U;
    if (measure_uV(&v_uV) != 0) {
        g_ts.offset_cdeg = save;
        return -1;
    }

    int32_t bare = uV_to_cdeg(v_uV);
    g_ts.offset_cdeg = ref_cdeg - bare;
    g_ts.p1_v_uV     = v_uV;
    g_ts.p1_cdeg     = ref_cdeg;
    if (g_ts.cal_mode == 0U) {
        g_ts.cal_mode = 1U;
    }
    backup_save();
    return 0;
}

int temp_cal2(int32_t ref_cdeg)
{
    if ((g_ts.cal_mode == 0U) || !ref_ok(ref_cdeg)) {
        return -1;
    }
    int32_t d = ref_cdeg - g_ts.p1_cdeg;
    if ((d > -500) && (d < 500)) {
        return -1;                     /* нужен разнос >= 5 °C */
    }

    uint32_t v2 = 0U;
    if (measure_uV(&v2) != 0) {
        return -1;
    }

    int32_t dv    = (int32_t)v2 - (int32_t)g_ts.p1_v_uV;
    int32_t slope = (int32_t)(((int64_t)dv * 100) / d);
    if ((slope < 1000) || (slope > 5000)) {
        return -1;                     /* наклон вне правдоподобия */
    }

    int32_t v25 = (int32_t)g_ts.p1_v_uV
                - (int32_t)(((int64_t)slope * (g_ts.p1_cdeg - 2500)) / 100);
    if ((v25 < 500000) || (v25 > 1100000)) {
        return -1;
    }

    g_ts.slope_uV    = (uint32_t)slope;
    g_ts.v25_uV      = (uint32_t)v25;
    g_ts.offset_cdeg = 0;
    g_ts.cal_mode    = 2U;
    backup_save();
    return 0;
}
