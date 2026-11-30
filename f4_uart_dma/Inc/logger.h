#ifndef LOGGER_H
#define LOGGER_H

#include <stdint.h>

/*
 * Журнал событий с метками RTC.
 *
 * Три уровня хранения:
 *   - SRAM-буфер на 16 записей (одна страница флеша), переживает Stop;
 *   - внешняя Flash, область 0x110000..0x117FFF, переживает всё;
 *   - backup-регистры (указатель и счётчик), переживают всё при батарейке.
 *
 * Запись 16 байт; страница 256 байт = 16 записей.
 */

#define LOG_TYPE_WAKE 0U
#define LOG_TYPE_BOOT 1U
#define LOG_TYPE_USER 2U

#define LOG_BUF_CAP    16U
#define LOG_ENTRY_SZ   16U

typedef struct {
    uint32_t epoch;
    uint16_t sub_ms;
    uint8_t  type;
    uint8_t  flags;
    uint32_t seq;
    uint32_t extra;
} log_entry_t;   /* 16 байт без дополнения */

/* Типы событий секундомера. */
#define LOG_TYPE_SW_START 3U
#define LOG_TYPE_SW_LAP   4U
#define LOG_TYPE_SW_STOP  5U
#define LOG_TYPE_SW_RESET 6U
#define LOG_TYPE_TEMP 7U

void logger_log_event(uint8_t type, uint32_t extra);

void logger_init(void);

int  logger_log_init(void);              /* стереть область и сбросить состояние */
void logger_start(uint32_t period, uint32_t count);
void logger_stop(void);
void logger_sleep_cycle(void);           /* один цикл сна в главном цикле */
void logger_flush(void);                 /* сбросить SRAM-буфер во флеш */
void logger_log_user(uint32_t extra);    /* ручное событие */

uint32_t logger_is_active(void);
uint32_t logger_committed(void);
uint32_t logger_pending(void);
uint32_t logger_flash_addr(void);
uint32_t logger_total_wakes(void);
uint32_t logger_flushes(void);
uint32_t logger_overflow(void);
uint32_t logger_full(void);
uint32_t logger_init_fail_sector(void);
uint32_t logger_init_rc(void);

/* Режим регистратора: по RTC-пробуждению писать TEMP, а не WAKE. */
void     logger_start_temp(uint32_t period, uint32_t count);
uint32_t logger_temp_mode(void);
uint32_t logger_last_temp(void);
uint32_t logger_active_ms(void);
uint32_t logger_period(void);
uint32_t logger_remaining(void);

/* Выгрузка до 16 записей начиная с логического индекса start.
 * Возвращает число заполненных записей. */
uint32_t logger_dump(uint32_t start, log_entry_t *out, uint32_t max);

#endif /* LOGGER_H */
