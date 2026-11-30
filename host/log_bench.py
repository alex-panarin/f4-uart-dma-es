#!/usr/bin/env python3
"""Стенд Log: журнал событий с метками RTC.

Режимы:
  init   - стереть область журнала и сбросить состояние
  start  - запустить периодический логгер (период, число пробуждений)
  stop   - остановить логгер
  status - состояние журнала
  flush  - сбросить SRAM-буфер во флеш
  dump   - выгрузить записи
  event  - добавить ручное событие
  run    - init + start + ожидание + status + flush + dump

Примеры:
  python log_bench.py -p COM5 init
  python log_bench.py -p COM5 run --period 2 --count 10
  python log_bench.py -p COM5 dump
  python log_bench.py -p COM5 status
"""

import argparse
import struct
import time
from datetime import datetime, timezone

import serial

SYNC = 0xA5
CMD_LOG_INIT, CMD_LOG_START, CMD_LOG_STOP = 0x30, 0x31, 0x32
CMD_LOG_STATUS, CMD_LOG_FLUSH, CMD_LOG_DUMP, CMD_LOG_EVENT = 0x33, 0x34, 0x35, 0x36
EPOCH_2000 = 946684800


def _tbl():
    t = []
    for i in range(256):
        c = i << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
        t.append(c)
    return t


_T = _tbl()


def crc16(d):
    c = 0xFFFF
    for b in d:
        c = ((c << 8) & 0xFFFF) ^ _T[((c >> 8) ^ b) & 0xFF]
    return c


def frame(cmd, payload=b''):
    body = struct.pack('<H', len(payload)) + bytes([cmd]) + payload
    return bytes([SYNC]) + body + struct.pack('<H', crc16(body))


def call(s, cmd, payload=b'', timeout=5.0):
    s.reset_input_buffer()
    s.write(frame(cmd, payload))
    s.flush()
    buf = bytearray()
    end = time.time() + timeout
    while time.time() < end:
        b = s.read(s.in_waiting or 1)
        if b:
            buf.extend(b)
        i = buf.find(bytes([SYNC]))
        if i >= 0 and len(buf) >= i + 6:
            ln = struct.unpack('<H', buf[i + 1:i + 3])[0]
            if len(buf) >= i + 6 + ln:
                body = bytes(buf[i + 1:i + 4 + ln])
                rx = struct.unpack('<H', buf[i + 4 + ln:i + 6 + ln])[0]
                if crc16(body) == rx:
                    return buf[i + 3], bytes(buf[i + 4:i + 4 + ln])
                del buf[:i + 6 + ln]
    return None


def wake_call(s, cmd, payload=b'', timeout=5.0):
    """Будим устройство: длинная преамбула + пауза на восстановление тактов."""
    s.write(b'\x00' * 20)
    s.flush()
    time.sleep(0.06)
    return call(s, cmd, payload, timeout)


def mode_status(s):
    r = wake_call(s, CMD_LOG_STATUS)
    if not r or len(r[1]) < 32:
        print('LOG_STATUS: нет ответа')
        return
    act, com, pen, faddr, wakes, fl, ov, full = struct.unpack('<8I', r[1])
    print(f'LOG: active={act} committed={com} pending={pen}')
    print(f'     flash_addr={faddr:#x} total_wakes={wakes} flushes={fl} overflow={ov} full={full}')


def mode_dump(s):
    start = 0
    total = 0
    while True:
        r = wake_call(s, CMD_LOG_DUMP, struct.pack('<II', start, 16))
        if not r or len(r[1]) < 2:
            print('LOG_DUMP: нет ответа')
            break
        cnt = struct.unpack('<H', r[1][:2])[0]
        if cnt == 0:
            break
        for k in range(cnt):
            e = r[1][2 + k * 16: 2 + (k + 1) * 16]
            epoch, sub, typ, flags, seq, extra = struct.unpack('<IHBBII', e)
            ts = datetime.fromtimestamp(EPOCH_2000 + epoch, tz=timezone.utc)
            tname = {0: 'WAKE', 1: 'BOOT', 2: 'USER', 3: 'SW_START', 4: 'SW_LAP',
                5: 'SW_STOP', 6: 'SW_RESET', 7: 'TEMP'}.get(typ, str(typ))
            if typ == 7:
                cdeg = struct.unpack('<i', struct.pack('<I', extra))[0]
                ex = f' T={cdeg / 100:.2f} °C'
            elif typ in (4, 5):
                ex = f' elapsed={fmt_ms(extra)}'
            else:
                ex = f' extra={extra}'
            print(f'  seq={seq:5d} {tname:4s} {ts.strftime("%H:%M:%S")}.{sub:03d} {ex}')
        start += cnt
        total += cnt
        if cnt < 16:
            break
    print(f'всего выгружено: {total}')


def mode_run(s, period, count):
    wake_call(s, CMD_LOG_INIT)
    print('init: отправлено')
    wake_call(s, CMD_LOG_START, struct.pack('<II', period, count))
    print('start: отправлено')
    wait = period * count + 2
    print(f'логгер: {count} пробуждений по {period} с; ждём {wait} с...')
    time.sleep(wait)
    mode_status(s)
    wake_call(s, CMD_LOG_FLUSH)
    mode_dump(s)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-p', '--port', required=True)
    ap.add_argument('-b', '--baud', type=int, default=460800)
    ap.add_argument('mode', choices=['init', 'start', 'stop', 'status',
                                     'flush', 'dump', 'event', 'run'])
    ap.add_argument('--period', type=int, default=2)
    ap.add_argument('--count', type=int, default=10)
    ap.add_argument('--extra', type=int, default=0)
    a = ap.parse_args()

    s = serial.Serial(a.port, a.baud, timeout=0.05)

    if a.mode == 'init':
        r = wake_call(s, CMD_LOG_INIT, timeout=20.0)
        if not r:
            print('init: нет ответа (таймаут)')
        elif len(r[1]) >= 12:
            st, sec, rc = struct.unpack('<3I', r[1][:12])
            if st == 0:
                print('init: OK')
            else:
                print(f'init: FAIL sector={sec} rc={rc}')
        else:
            print('init:', 'OK' if r[1][0] == 0 else 'FAIL')
    elif a.mode == 'start':
        r = wake_call(s, CMD_LOG_START, struct.pack('<II', a.period, a.count))
        print(f'start: {"OK" if r and r[1][0] == 0 else "FAIL"}')
    elif a.mode == 'stop':
        wake_call(s, CMD_LOG_STOP)
        mode_status(s)
    elif a.mode == 'status':
        mode_status(s)
    elif a.mode == 'flush':
        wake_call(s, CMD_LOG_FLUSH)
        mode_status(s)
    elif a.mode == 'dump':
        mode_dump(s)
    elif a.mode == 'event':
        wake_call(s, CMD_LOG_EVENT, struct.pack('<I', a.extra))
        mode_status(s)
    else:
        mode_run(s, a.period, a.count)

    s.close()


if __name__ == '__main__':
    main()  