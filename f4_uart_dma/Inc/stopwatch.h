#ifndef STOPWATCH_H
#define STOPWATCH_H

#include <stdint.h>

/*
 * Кнопки по схеме платы:
 *   K0 = PE4, K1 = PE3, обе при нажатии притягивают пин на GND.
 *
 * Логика секундомера на двух кнопках:
 *   K0 : старт/стоп (переключение)
 *   K1 : круг (во время хода) или сброс (когда остановлен)
 *
 * Между событиями CPU спит в Stop, время идёт на LSE.
 */

#define BTN_NONE 0U
#define BTN_RUN  1U   /* K0, PE4 */
#define BTN_AUX  2U   /* K1, PE3: lap при ходе, reset при останове */

void sw_init(void);
void btn_init(void);
void sw_start(void);
void sw_stop(void);
void sw_lap(void);
void sw_reset(void);

uint32_t sw_running(void);
uint32_t sw_elapsed_ms(void);
uint32_t sw_lap_count(void);
uint32_t sw_start_epoch(void);

void sw_arm(void);
void sw_disarm(void);
uint32_t sw_is_auto(void);
void stopwatch_sleep_cycle(void);

#endif /* STOPWATCH_H */
