#include "logger.h"
#include "rtc.h"
#include "w25_dma.h"
#include "power.h"
#include "temp.h"
#include "clock.h"

#define DWT_CYCCNT (*(volatile uint32_t *)0xE0001004UL)
/* Область журнала: 8 секторов по 4 КБ = 32 КБ = 2048 записей. */
#define LOG_JOURNAL_BASE    0x110000UL
#define LOG_JOURNAL_SECTORS 8U
#define LOG_JOURNAL_SIZE    (LOG_JOURNAL_SECTORS * 4096U)

#define LOG_STATE_MAGIC     0x4C4F4721UL   /* 'LOG!' */

/* Backup-регистры (после RTC_BKP0R/BKP1R из Дня 22). */
#define BKP_LOG_COMMITTED (*(volatile uint32_t *)0x40002858UL)  /* BKP2R */
#define BKP_LOG_FLASHADDR (*(volatile uint32_t *)0x4000285CUL)  /* BKP3R */
#define BKP_LOG_MAGIC     (*(volatile uint32_t *)0x40002860UL)  /* BKP4R */

typedef struct {
    uint8_t  active;
    uint32_t period;
    uint32_t remaining;
    uint32_t session_wakes;
    uint32_t total_wakes;

    log_entry_t buf[LOG_BUF_CAP];
    uint32_t buf_count;
    uint32_t init_fail_sector;
    uint32_t init_rc;
    uint32_t committed;     /* зафиксировано во флеше */
    uint32_t flash_addr;    /* следующий адрес записи */
    uint32_t flushes;
    uint32_t overflow;
    uint8_t  full;
    uint8_t  temp_mode;
    uint32_t last_temp;
    uint64_t active_cycles;
} log_state_t;

static log_state_t g_log;

/* ---------- геттеры ---------- */

uint32_t logger_is_active(void)   { return g_log.active; }
uint32_t logger_committed(void)   { return g_log.committed; }
uint32_t logger_pending(void)     { return g_log.buf_count; }
uint32_t logger_flash_addr(void)  { return g_log.flash_addr; }
uint32_t logger_total_wakes(void) { return g_log.total_wakes; }
uint32_t logger_flushes(void)     { return g_log.flushes; }
uint32_t logger_overflow(void)    { return g_log.overflow; }
uint32_t logger_full(void)        { return g_log.full; }
uint32_t logger_temp_mode(void) { return g_log.temp_mode; }
uint32_t logger_last_temp(void) { return g_log.last_temp; }
uint32_t logger_period(void)    { return g_log.period; }
uint32_t logger_remaining(void) { return g_log.remaining; }
uint32_t logger_init_fail_sector(void) { return g_log.init_fail_sector; }
uint32_t logger_init_rc(void)          { return g_log.init_rc; }

uint32_t logger_active_ms(void)
{
    return (uint32_t)(g_log.active_cycles / (HCLK_HZ / 1000U));
}
/* ---------- служебное ---------- */

static void logger_save_state(void)
{
    BKP_LOG_COMMITTED = g_log.committed;
    BKP_LOG_FLASHADDR = g_log.flash_addr;
    BKP_LOG_MAGIC     = LOG_STATE_MAGIC;
}

static void append_entry(uint8_t type, uint32_t extra)
{
    if (g_log.full) {
        g_log.overflow++;
        return;
    }
    if (g_log.buf_count >= LOG_BUF_CAP) {
        logger_flush();
        if (g_log.buf_count >= LOG_BUF_CAP) {
            g_log.overflow++;
            return;
        }
    }

    rtc_time_t t;
    rtc_get(&t);

    log_entry_t *e = &g_log.buf[g_log.buf_count];
    e->epoch  = rtc_epoch(&t);
    e->sub_ms = t.sub_ms;
    e->type   = type;
    e->flags  = 0U;
    e->seq    = g_log.committed + g_log.buf_count;
    e->extra  = extra;

    g_log.buf_count++;
}

/* ---------- публичные операции ---------- */

void logger_init(void)
{
    if (BKP_LOG_MAGIC == LOG_STATE_MAGIC) {
        g_log.committed  = BKP_LOG_COMMITTED;
        g_log.flash_addr = BKP_LOG_FLASHADDR;
        if ((g_log.flash_addr < LOG_JOURNAL_BASE) ||
            (g_log.flash_addr > LOG_JOURNAL_BASE + LOG_JOURNAL_SIZE)) {
            g_log.committed  = 0U;
            g_log.flash_addr = LOG_JOURNAL_BASE;
        }
    } else {
        g_log.committed  = 0U;
        g_log.flash_addr = LOG_JOURNAL_BASE;
    }

    g_log.buf_count    = 0U;
    g_log.active       = 0U;
    g_log.total_wakes  = 0U;
    g_log.flushes      = 0U;
    g_log.overflow     = 0U;
    g_log.full         = 0U;

    append_entry(LOG_TYPE_BOOT, rtc_stats()->boots);
}

int logger_log_init(void)
{
    g_log.init_fail_sector = 0xFFFFFFFFU;
    g_log.init_rc          = 0U;

    for (uint32_t s = 0U; s < LOG_JOURNAL_SECTORS; s++) {
        int rc = -1;
        for (uint32_t attempt = 0U; attempt < 3U; attempt++) {
            rc = w25_sector_erase(LOG_JOURNAL_BASE + s * 4096U);
            if (rc == 0) {
                break;
            }
        }
        if (rc != 0) {
            g_log.init_fail_sector = s;
            g_log.init_rc          = (uint32_t)rc;
            return -1;
        }
    }

    g_log.committed  = 0U;
    g_log.flash_addr = LOG_JOURNAL_BASE;
    g_log.buf_count  = 0U;
    g_log.full       = 0U;
    logger_save_state();
    return 0;
}

void logger_start(uint32_t period, uint32_t count)
{
	g_log.temp_mode = 0U;
    g_log.period       = period;
    g_log.remaining    = count;
    g_log.session_wakes = 0U;
    g_log.active       = 1U;
    g_log.total_wakes   = 0U;
    g_log.active_cycles = 0ULL;
    rtc_wut_arm(period);
}

void logger_start_temp(uint32_t period, uint32_t count)
{
    logger_start(period, count);
    g_log.temp_mode = 1U;
}

void logger_stop(void)
{
    if (g_log.active) {
        g_log.active = 0U;
        rtc_wut_disarm();
        logger_flush();
    }
}

void logger_log_user(uint32_t extra)
{
    append_entry(LOG_TYPE_USER, extra);
}

void logger_flush(void)
{
	if (g_log.buf_count == 0U) {
	        return;
	    }

	/* Защита: указатель обязан лежать внутри области журнала.
	   Иначе возвращаемся к базе, а не пишем в чужой флеш. */
	if ((g_log.flash_addr < LOG_JOURNAL_BASE) ||
		(g_log.flash_addr > LOG_JOURNAL_BASE + LOG_JOURNAL_SIZE)) {
		g_log.flash_addr = LOG_JOURNAL_BASE;
	}

	uint32_t n = g_log.buf_count;
    if (g_log.flash_addr + n * LOG_ENTRY_SZ > LOG_JOURNAL_BASE + LOG_JOURNAL_SIZE) {
        g_log.full = 1U;
        return;   /* записи остаются в SRAM и переживут только Stop */
    }

    uint32_t addr = g_log.flash_addr;
    uint32_t i = 0U;

    while (i < n) {
        uint32_t off  = addr & 0xFFU;          /* смещение внутри 256-байтной страницы */
        uint32_t room = 256U - off;
        uint32_t remain_bytes = (n - i) * LOG_ENTRY_SZ;
        uint32_t chunk = (remain_bytes < room) ? remain_bytes : room;
        chunk &= ~(LOG_ENTRY_SZ - 1U);         /* кратно 16; off кратно 16 по построению */
        if (chunk == 0U) {
            chunk = LOG_ENTRY_SZ;
        }

        if (w25_page_program(addr, (const uint8_t *)&g_log.buf[i], (uint16_t)chunk) != 0) {
            break;
        }
        addr += chunk;
        i    += chunk / LOG_ENTRY_SZ;
    }

    uint32_t written = i;
    g_log.flash_addr = addr;
    g_log.committed += written;
    g_log.buf_count  = 0U;
    g_log.flushes++;

    logger_save_state();
}

void logger_sleep_cycle(void)
{
    uint32_t a0 = DWT_CYCCNT;

    power_stop_ex(0);

    if (rtc_wake_flag())
    {
        rtc_clear_wake();
        g_log.total_wakes++;
        g_log.session_wakes++;

        if (g_log.temp_mode) {
            int32_t  t = 0;
            uint32_t raw = 0U, mv = 0U;
            if (temp_read(&t, &raw, &mv) == 0) {
                g_log.last_temp = (uint32_t)t;
                append_entry(LOG_TYPE_TEMP, (uint32_t)t);
            } else {
                append_entry(LOG_TYPE_TEMP, 0xFFFFFFFFU);
            }
        } else {
            append_entry(LOG_TYPE_WAKE, g_log.session_wakes);
        }

        if (g_log.remaining > 0U) {
            g_log.remaining--;
        }
        if (g_log.remaining == 0U) {
            g_log.active = 0U;
            logger_flush();
        } else {
            rtc_wut_arm(g_log.period);
        }
    }
    else
    {
        /* UART-пробуждение: хост хочет говорить. Ставим на паузу,
           гасим таймер и остаёмся бодрствовать (W4-09). */
        g_log.active = 0U;
        rtc_wut_disarm();
    }

    g_log.active_cycles += (uint64_t)(DWT_CYCCNT - a0);
}

uint32_t logger_dump(uint32_t start, log_entry_t *out, uint32_t max)
{
    uint32_t total = g_log.committed + g_log.buf_count;
    if (start >= total) {
        return 0U;
    }
    uint32_t count = total - start;
    if (count > max) {
        count = max;
    }

    /* часть из флеша — одним чтением */
    uint32_t flash_n = 0U;
    if (start < g_log.committed) {
        flash_n = g_log.committed - start;
        if (flash_n > count) {
            flash_n = count;
        }
        w25_read(LOG_JOURNAL_BASE + start * LOG_ENTRY_SZ,
                 (uint8_t *)out, (uint16_t)(flash_n * LOG_ENTRY_SZ));
    }

    /* часть из SRAM */
    for (uint32_t k = flash_n; k < count; k++) {
        uint32_t bufidx = (start + k) - g_log.committed;
        out[k] = g_log.buf[bufidx];
    }

    return count;
}

void logger_log_event(uint8_t type, uint32_t extra)
{
    append_entry(type, extra);
}
