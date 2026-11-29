#!/usr/bin/env python3
"""Стенд Дня 24: секундомер с энергосбережением.

Режимы:
  probe   - зондирование кнопок (нажимайте кнопки между запусками)
  start / lap / stop / reset / status - управление по UART
  arm / disarm - автономный режим со сном
  demo    - полный сценарий по UART: старт, 3 круга, стоп, дамп
  dump    - выгрузка журнала (события секундомера)

Примеры:
  python sw_bench.py -p COM5 probe
  python sw_bench.py -p COM5 demo
  python sw_bench.py -p COM5 arm
"""

import argparse
import struct
import time
from datetime import datetime, timezone

import serial

SYNC = 0xA5
CMD_SW_START, CMD_SW_STOP, CMD_SW_LAP, CMD_SW_RESET = 0x40, 0x41, 0x42, 0x43
CMD_SW_STATUS, CMD_SW_ARM, CMD_SW_DISARM = 0x44, 0x46, 0x47
CMD_LOG_DUMP, CMD_LOG_FLUSH = 0x35, 0x34
EPOCH_2000 = 946684800
PORTS = {0: 'A', 1: 'B', 2: 'C', 3: 'D', 4: 'E'}
EVT = {0: 'WAKE', 1: 'BOOT', 2: 'USER', 3: 'SW_START', 4: 'SW_LAP',
       5: 'SW_STOP', 6: 'SW_RESET'}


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


def fmt_ms(ms):
    m, rem = divmod(ms, 60000)
    s, mm = divmod(rem, 1000)
    return f'{m:02d}:{s:02d}.{mm:03d}'


def print_status(r):
    if not r or len(r[1]) < 16:
        print('SW_STATUS: нет ответа')
        return
    run, el, laps, sepoch = struct.unpack('<4I', r[1])
    print(f'  running={run} elapsed={fmt_ms(el)} laps={laps} start_epoch={sepoch}')


def mode_dump(s):
    start = 0
    total = 0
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
            ex = f' elapsed={fmt_ms(extra)}' if typ in (4, 5) else f' extra={extra}'
            print(f'  seq={seq:5d} {name:8s} {ts.strftime("%H:%M:%S")}.{sub:03d}{ex}')
        start += cnt
        total += cnt
        if cnt < 16:
            break
    print(f'всего: {total}')


def mode_demo(s):
    print_status(call(s, CMD_SW_START))
    time.sleep(1.0)
    print_status(call(s, CMD_SW_LAP))
    time.sleep(2.0)
    print_status(call(s, CMD_SW_LAP))
    time.sleep(1.0)
    print_status(call(s, CMD_SW_STOP))
    call(s, CMD_LOG_FLUSH)
    print('--- журнал ---')
    mode_dump(s)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-p', '--port', required=True)
    ap.add_argument('-b', '--baud', type=int, default=460800)
    ap.add_argument('mode', choices=['start', 'stop', 'lap', 'reset',
                                     'status', 'arm', 'disarm', 'demo', 'dump'])
    a = ap.parse_args()

    s = serial.Serial(a.port, a.baud, timeout=0.05)

    if a.mode == 'start':
        print_status(call(s, CMD_SW_START))
    elif a.mode == 'stop':
        print_status(call(s, CMD_SW_STOP))
    elif a.mode == 'lap':
        print_status(call(s, CMD_SW_LAP))
    elif a.mode == 'reset':
        print_status(call(s, CMD_SW_RESET))
    elif a.mode == 'status':
        print_status(wake_call(s, CMD_SW_STATUS))
    elif a.mode == 'arm':
        wake_call(s, CMD_SW_ARM)
        print('автономный режим: устройство спит, кнопки управляют секундомером')
    elif a.mode == 'disarm':
        wake_call(s, CMD_SW_DISARM)
        print_status(wake_call(s, CMD_SW_STATUS))
    elif a.mode == 'demo':
        mode_demo(s)
    else:
        mode_dump(s)

    s.close()


if __name__ == '__main__':
    main()