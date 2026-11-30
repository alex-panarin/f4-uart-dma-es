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
CMD_ADC_SAMPLE_START, CMD_ADC_SAMPLE_STOP, CMD_ADC_SAMPLE_GET = 0x53, 0x54, 0x55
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
    

def mode_sample(s, rate, seconds):
    import time
    r = call(s, CMD_ADC_SAMPLE_START, struct.pack('<I', rate))
    if not r or r[1][0] != 0:
        print('SAMPLE_START: отказ (диапазон 15..14000 Гц)')
        return
    time.sleep(0.2)

    # первый срез
    r0 = call(s, CMD_ADC_SAMPLE_GET)
    if not r0 or len(r0[1]) < 4:
        print('GET0: нет ответа')
        return
    c0 = struct.unpack('<I', r0[1][:4])[0]
    t0 = time.time()

    time.sleep(seconds)

    # второй срез
    r1 = call(s, CMD_ADC_SAMPLE_GET)
    t1 = time.time()
    if not r1 or len(r1[1]) < 32:
        print('GET1: нет ответа или короткий ответ')
        return
    (n, vdda, ts, vbat, ndtr, rt, sr, timcnt,
     tim_cr1, dma_cr, wraps, active) = struct.unpack('<12I', r1[1][:48])
    c1 = n
    dt = t1 - t0
    measured = (c1 - c0) / dt if dt > 0 else 0.0

    print(f'задано {rate} Гц, окно {seconds} с')
    print(f'измерено: {measured:.1f} Гц  (отсчётов {c0} -> {c1})')
    print(f'последний: VDDA={vdda} TS={ts} VBAT={vbat} мВ  NDTR={ndtr}')
    print(f'DEBUG: SR={sr:#010x} TIM_CNT={timcnt} wraps={wraps} active={active}')
    print(f'       TIM_CR1={tim_cr1:#010x} CEN={tim_cr1 & 1}  '
          f'DMA_CR={dma_cr:#010x} EN={dma_cr & 1} TCIE={(dma_cr >> 2) & 1}')

    call(s, CMD_ADC_SAMPLE_STOP)

CMD_ADC_SAMPLE_PROBE = 0x56

def mode_probe(s):
    call(s, CMD_ADC_SAMPLE_START, struct.pack('<I', 1000))
    import time; time.sleep(0.2)
    r = call(s, CMD_ADC_SAMPLE_PROBE)
    if not r or len(r[1]) < 64:
        print('probe: нет ответа')
        return
    (apb1, ahb1, tcr1, tcr2, psc, arr, cnt_a, ndtr_a,
     hisr, acr2, sqr1, asr, cnt_b, ndtr_b, wraps, active) = struct.unpack('<16I', r[1])
    print(f'RCC_APB1ENR={apb1:#010x} TIM2EN={apb1 & 1}')
    print(f'RCC_AHB1ENR={ahb1:#010x} DMA2EN={(ahb1 >> 22) & 1}')
    print(f'TIM2: CR1={tcr1:#x} CR2={tcr2:#x} PSC={psc} ARR={arr}')
    print(f'      CNT {cnt_a} -> {cnt_b} за 1 мс  (должно измениться)')
    print(f'DMA : NDTR {ndtr_a} -> {ndtr_b}  HISR={hisr:#010x}')
    print(f'      TEIF4={(hisr >> 3) & 1} FEIF4={hisr & 1} TCIF4={(hisr >> 5) & 1}')
    print(f'ADC : CR2={acr2:#010x} SQR1={sqr1:#x} SR={asr:#x}')
    print(f'      ADON={acr2 & 1} DMA={(acr2 >> 8) & 1} EXTEN={(acr2 >> 28) & 3} EXTSEL={(acr2 >> 24) & 15}')
    print(f'wraps={wraps} active={active}')
    call(s, CMD_ADC_SAMPLE_STOP)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-p', '--port', required=True)
    ap.add_argument('-b', '--baud', type=int, default=460800)
    ap.add_argument('mode', choices=['read', 'scan', 'cal', 'stats', 'noise', 'sample', 'sample-stop', 'probe'])
    ap.add_argument('--ch', type=int, default=17)
    ap.add_argument('--n', type=int, default=16)
    ap.add_argument('--vdda', type=int, default=3300)
    ap.add_argument('--rate', type=int, default=1000)
    ap.add_argument('--seconds', type=int, default=2)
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
    elif a.mode == 'sample':
        mode_sample(s, a.rate, a.seconds)
    elif a.mode == 'sample-stop':
        r = call(s, CMD_ADC_SAMPLE_STOP)
        print('stop:', struct.unpack('<II', r[1][:8]) if r else 'нет ответа')
    elif a.mode == 'probe':
        mode_probe(s)
    else:
        mode_noise(s, a.ch)
    s.close()


if __name__ == '__main__':
    main()