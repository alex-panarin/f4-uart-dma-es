#ifndef TEMP_H
#define TEMP_H

#include <stdint.h>

/*
 * Датчик температуры кристалла (ADC1_IN16).
 *
 * T = (Vsense - V25) / slope + 25, всё в целых сотых градуса (cdeg).
 * Даташит-типовые: V25 = 0.76 В, slope = 2.5 мВ/°C.
 * V25 имеет разброс => абсолютная точность требует калибровки.
 * Калибровка хранится в backup-регистрах.
 */

#define TS_V25_UV_DEFAULT   760000U
#define TS_SLOPE_UV_DEFAULT 2500U
#define TS_NSAMPLES         64U

typedef struct {
    uint32_t v25_uV;
    uint32_t slope_uV;
    int32_t  offset_cdeg;
    uint32_t cal_mode;      /* 0 даташит, 1 одна точка, 2 две точки */
    uint32_t p1_v_uV;
    int32_t  p1_cdeg;
    uint32_t reads;
} temp_state_t;

void temp_init(void);
int  temp_read(int32_t *cdeg, uint32_t *raw, uint32_t *mv);
int  temp_cal1(int32_t ref_cdeg);
int  temp_cal2(int32_t ref_cdeg);

const temp_state_t *temp_state(void);

#endif /* TEMP_H */
