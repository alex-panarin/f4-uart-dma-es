#!/usr/bin/env python3
"""Стенд Дня 27: температура кристалла.

Режимы:
  read   - одно чтение в градусах
  stats  - параметры калибровки
  cal1   - одноточечная калибровка смещения (--ref в °C)
  cal2   - двухточечная калибровка наклона (--ref в °C)
  idle   - кривая температуры в покое
  heat   - кривая температуры под нагрузкой (STALL)
  log    - чтение + запись в журнал с меткой RTC

Примеры:
  python temp_bench.py -p COM5 read
  python temp_bench.py -p COM5 cal1 --ref 22.5
  python temp_bench.py -p COM5 heat --seconds 60
"""

import argparse
import struct
import time

import serial

SYNC = 0xA5
CMD_ECHO, CMD_STALL = 0x01, 0x05
CMD_TEMP_READ, CMD_TEMP_CAL1, CMD_TEMP_CAL2 = 0x57, 0x58, 0x59
CMD_TEMP_STATS, CMD_TEMP_LOG = 0x5A, 0x5B
CAL = {0: 'даташит', 1: 'одна точка', 2: 'две точки'}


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


def show_read(r):
    if not r or len(r[1]) < 16:
        print('TEMP_READ: нет ответа')
        return None
    cdeg, raw, mv, cal = struct.unpack('<iIII', r[1][:16])
    if cal == 0xFFFFFFFF:
        print('TEMP_READ: ошибка измерения')
        return None
    print(f'  T={cdeg / 100:6.2f} °C   raw={raw}  V={mv} мВ  cal={CAL.get(cal, cal)}')
    return cdeg


def mode_stats(s):
    r = call(s, CMD_TEMP_STATS)
    if not r or len(r[1]) < 24:
        print('STATS: нет ответа')
        return
    v25, slope, off, cal, reads, p1 = struct.unpack('<iiIiII', r[1][:24])
    print(f'V25={v25 / 1000:.1f} мВ  slope={slope} мкВ/°C  offset={off / 100:+.2f} °C')
    print(f'cal={CAL.get(cal, cal)}  reads={reads}  точка1={p1 / 100:.2f} °C')


def mode_cal(s, cmd, ref):
    r = call(s, cmd, struct.pack('<i', int(round(ref * 100))))
    if not r or len(r[1]) < 16:
        print('CAL: нет ответа')
        return
    rc, off, slope, cal = struct.unpack('<iiII', r[1][:16])
    if rc:
        print('CAL: отказ (проверьте диапазон и разнос >= 5 °C для cal2)')
        return
    print(f'эталон {ref:.2f} °C  offset={off / 100:+.2f} °C  '
          f'slope={slope} мкВ/°C  cal={CAL.get(cal, cal)}')
    show_read(call(s, CMD_TEMP_READ))


def mode_curve(s, seconds, load):
    print(f'{"load" if load else "idle"}: {seconds} с')
    t0 = time.time()
    first = None
    while True:
        el = time.time() - t0
        if el > seconds:
            break
        if load:
            call(s, CMD_STALL, struct.pack('<I', 500), timeout=3.0)
        else:
            time.sleep(0.5)
        r = call(s, CMD_TEMP_READ)
        if r and len(r[1]) >= 16:
            cdeg = struct.unpack('<i', r[1][:4])[0]
            if first is None:
                first = cdeg
            print(f'  t={el:5.1f} с  T={cdeg / 100:6.2f} °C  Δ={(cdeg - first) / 100:+.2f}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-p', '--port', required=True)
    ap.add_argument('-b', '--baud', type=int, default=460800)
    ap.add_argument('mode', choices=['read', 'stats', 'cal1', 'cal2',
                                     'idle', 'heat', 'log'])
    ap.add_argument('--ref', type=float, default=25.0)
    ap.add_argument('--seconds', type=int, default=60)
    a = ap.parse_args()

    s = serial.Serial(a.port, a.baud, timeout=0.05)
    if a.mode == 'read':
        show_read(call(s, CMD_TEMP_READ))
    elif a.mode == 'stats':
        mode_stats(s)
    elif a.mode == 'cal1':
        mode_cal(s, CMD_TEMP_CAL1, a.ref)
    elif a.mode == 'cal2':
        mode_cal(s, CMD_TEMP_CAL2, a.ref)
    elif a.mode == 'idle':
        mode_curve(s, a.seconds, False)
    elif a.mode == 'heat':
        mode_curve(s, a.seconds, True)
    else:
        show_read(call(s, CMD_TEMP_LOG))
    s.close()


if __name__ == '__main__':
    main()