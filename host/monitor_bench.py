#!/usr/bin/env python3
"""Стенд Дня 28: автономный регистратор температуры.

Режимы:
  start  - запустить регистрацию (период, число точек)
  stop   - остановить
  status - состояние и доля активного времени
  run    - start + ожидание + status + flush + dump
  dump   - выгрузка журнала с расшифровкой TEMP

Примеры:
  python monitor_bench.py -p COM5 run --period 5 --count 12
  python monitor_bench.py -p COM5 status
"""

import argparse
import struct
import time
from datetime import datetime, timezone

import serial

SYNC = 0xA5
CMD_MON_START, CMD_MON_STOP, CMD_MON_STATUS = 0x60, 0x61, 0x62
CMD_LOG_FLUSH, CMD_LOG_DUMP = 0x34, 0x35
EPOCH_2000 = 946684800
EVT = {0: 'WAKE', 1: 'BOOT', 2: 'USER', 3: 'SW_START', 4: 'SW_LAP',
       5: 'SW_STOP', 6: 'SW_RESET', 7: 'TEMP'}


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
    s.write(b'\x00' * 20)
    s.flush()
    time.sleep(0.06)
    return call(s, cmd, payload, timeout)


def mode_status(s):
    r = wake_call(s, CMD_MON_STATUS)
    if not r or len(r[1]) < 52:
        print('MON_STATUS: нет ответа')
        return None
    (act, com, pen, faddr, wakes, fl, ov, full,
     tmode, last, active_ms, remaining, period) = struct.unpack('<13I', r[1])
    print(f'MON: active={act} temp_mode={tmode} period={period} remaining={remaining}')
    print(f'     committed={com} pending={pen} flash_addr={faddr:#x} flushes={fl}')
    print(f'     cycles={wakes} overflow={ov} full={full} last_T={last / 100:.2f} °C')
    if wakes > 0 and period > 0:
        avg = active_ms / wakes
        duty = avg / (period * 1000) * 100
        print(f'     активное={active_ms} мс, среднее {avg:.2f} мс/цикл, duty={duty:.3f} %')
    return dict(wakes=wakes, period=period, active_ms=active_ms)


def mode_dump(s):
    start = 0
    total = 0
    prev_epoch = None
    while True:
        r = wake_call(s, CMD_LOG_DUMP, struct.pack('<II', start, 16))
        if not r or len(r[1]) < 2:
            break
        cnt = struct.unpack('<H', r[1][:2])[0]
        if cnt == 0:
            break
        for k in range(cnt):
            e = r[1][2 + k * 16: 2 + (k + 1) * 16]
            epoch, sub, typ, flags, seq, extra = struct.unpack('<IHBBII', e)
            ts = datetime.fromtimestamp(EPOCH_2000 + epoch, tz=timezone.utc)
            name = EVT.get(typ, str(typ))
            if typ == 7:
                cdeg = struct.unpack('<i', struct.pack('<I', extra))[0]
                ex = f' T={cdeg / 100:.2f} °C'
                if prev_epoch is not None:
                    ex += f'  Δt={epoch - prev_epoch} с'
                prev_epoch = epoch
            else:
                ex = f' extra={extra}'
                prev_epoch = None
            print(f'  seq={seq:5d} {name:8s} {ts.strftime("%H:%M:%S")}.{sub:03d}{ex}')
        start += cnt
        total += cnt
        if cnt < 16:
            break
    print(f'всего: {total}')


def mode_run(s, period, count):
    r = wake_call(s, CMD_MON_START, struct.pack('<II', period, count))
    if not r:
        print('MON_START: нет ответа (таймаут)')
        return
    reason, ln, per, cnt = struct.unpack('<4I', r[1][:16])
    if reason:
        print(f'MON_START: отказ reason={reason} len={ln} period={per} count={cnt}')
        return
    print(f'MON_START: OK len={ln} period={per} count={cnt}')
    wait = period * count + 2
    print(f'регистратор: {count} точек по {period} с; ждём {wait} с...')
    time.sleep(wait)
    mode_status(s)
    wake_call(s, CMD_LOG_FLUSH)
    print('--- журнал ---')
    mode_dump(s)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-p', '--port', required=True)
    ap.add_argument('-b', '--baud', type=int, default=460800)
    ap.add_argument('mode', choices=['start', 'stop', 'status', 'run', 'dump'])
    ap.add_argument('--period', type=int, default=5)
    ap.add_argument('--count', type=int, default=12)
    a = ap.parse_args()

    s = serial.Serial(a.port, a.baud, timeout=0.05)
    if a.mode == 'start':
        r = wake_call(s, CMD_MON_START, struct.pack('<II', a.period, a.count))
        print('start:', 'OK' if r and r[1][0] == 0 else 'FAIL')
    elif a.mode == 'stop':
        wake_call(s, CMD_MON_STOP)
        mode_status(s)
    elif a.mode == 'status':
        mode_status(s)
    elif a.mode == 'run':
        mode_run(s, a.period, a.count)
    else:
        mode_dump(s)
    s.close()


if __name__ == '__main__':
    main()