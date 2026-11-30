#!/usr/bin/env python3
"""Стенд Дня 25: АЦП, VREFINT, калибровка.

Режимы:
  read   - чтение канала (код, мВ, VDDA)
  scan   - все внутренние каналы: TS(16), VREFINT(17), VBAT(18)
  cal    - калибровка по измеренному мультиметром VDDA
  stats  - счётчики и состояние калибровки
  noise  - сравнение разброса при n=1 и n=64

Примеры:
  python adc_bench.py -p COM5 scan
  python adc_bench.py -p COM5 read --ch 17 --n 16
  python adc_bench.py -p COM5 cal --vdda 3298
  python adc_bench.py -p COM5 noise
"""

import argparse
import struct

import serial

SYNC = 0xA5
CMD_ADC_READ, CMD_ADC_CAL, CMD_ADC_STATS = 0x50, 0x51, 0x52
CH_NAME = {16: 'TS', 17: 'VREFINT', 18: 'VBAT/2'}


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
    import time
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


def do_read(s, ch, n):
    r = call(s, CMD_ADC_READ, bytes([ch, n]))
    if not r or len(r[1]) < 16:
        return None
    raw = r[1][0] | (r[1][1] << 8)
    err = r[1][3]
    mv, vdda = struct.unpack('<II', r[1][4:12])
    cal = r[1][13]
    return dict(raw=raw, err=err, mv=mv, vdda=vdda, cal=cal)


def mode_read(s, ch, n):
    d = do_read(s, ch, n)
    if not d:
        print('ADC_READ: нет ответа')
        return
    name = CH_NAME.get(ch, f'CH{ch}')
    print(f'{name:8s} raw={d["raw"]:5d}  mv={d["mv"]:5d}  VDDA={d["vdda"]} мВ  '
          f'cal={"калибровано" if d["cal"] else "даташит"}  err={d["err"]}')


def mode_scan(s):
    print('внутренние каналы:')
    for ch in (17, 16, 18):
        mode_read(s, ch, 16)


def mode_cal(s, vdda):
    r = call(s, CMD_ADC_CAL, struct.pack('<I', vdda))
    if not r or len(r[1]) < 16:
        print('ADC_CAL: нет ответа')
        return
    vref, given, newvdda, rc = struct.unpack('<4I', r[1])
    if rc:
        print('ADC_CAL: отказ (проверьте диапазон 1800..3600 мВ)')
        return
    print(f'задано VDDA = {given} мВ')
    print(f'свой VREFINT = {vref} мВ  (даташит-типовое 1210, разброс 1180..1240)')
    print(f'проверка: VDDA теперь = {newvdda} мВ')


def mode_stats(s):
    r = call(s, CMD_ADC_STATS)
    if not r or len(r[1]) < 24:
        print('ADC_STATS: нет ответа')
        return
    conv, to, ovr, cal, vref, vdda = struct.unpack('<6I', r[1])
    print(f'ADC: conversions={conv} timeouts={to} overruns={ovr}')
    print(f'     cal={"калибровано" if cal else "даташит"} VREFINT={vref} мВ VDDA={vdda} мВ')


def mode_noise(s, ch):
    for n in (1, 8, 64):
        vals = []
        for _ in range(10):
            d = do_read(s, ch, n)
            if d:
                vals.append(d['raw'])
        if vals:
            spread = max(vals) - min(vals)
            avg = sum(vals) / len(vals)
            print(f'n={n:3d}: среднее={avg:8.2f} разброс={spread:3d} LSB  {vals}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-p', '--port', required=True)
    ap.add_argument('-b', '--baud', type=int, default=460800)
    ap.add_argument('mode', choices=['read', 'scan', 'cal', 'stats', 'noise'])
    ap.add_argument('--ch', type=int, default=17)
    ap.add_argument('--n', type=int, default=16)
    ap.add_argument('--vdda', type=int, default=3300)
    a = ap.parse_args()

    s = serial.Serial(a.port, a.baud, timeout=0.05)
    if a.mode == 'read':
        mode_read(s, a.ch, a.n)
    elif a.mode == 'scan':
        mode_scan(s)
    elif a.mode == 'cal':
        mode_cal(s, a.vdda)
    elif a.mode == 'stats':
        mode_stats(s)
    else:
        mode_noise(s, a.ch)
    s.close()


if __name__ == '__main__':
    main()