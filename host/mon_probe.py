#!/usr/bin/env python3
"""Зонд Дня 28: почему MON_START отказывает."""
import struct, sys, time
import serial

SYNC = 0xA5
MON_START, MON_STOP, MON_STATUS = 0x60, 0x61, 0x62
LOG_START, LOG_STOP, LOG_STATUS = 0x31, 0x32, 0x33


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


def call(s, cmd, payload=b'', timeout=4.0, wake=False):
    if wake:
        s.write(b'\x00' * 20)
        s.flush()
        time.sleep(0.06)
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


def show(tag, r):
    if r is None:
        print(f'{tag}: НЕТ ОТВЕТА')
        return
    cmd, pay = r
    print(f'{tag}: cmd={cmd:#04x} len={len(pay)} raw={pay.hex(" ")}')
    if len(pay) >= 16:
        print('   как 4 слова:', struct.unpack('<4I', pay[:16]))
    elif len(pay) >= 1:
        print('   первый байт:', pay[0])


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else 'COM5'
    s = serial.Serial(port, 460800, timeout=0.05)

    show('MON_STATUS до ', call(s, MON_STATUS, wake=True))
    show('MON_START     ', call(s, MON_START, struct.pack('<II', 5, 12), wake=True))
    time.sleep(0.3)
    show('MON_STATUS после', call(s, MON_STATUS, wake=True))
    call(s, MON_STOP, wake=True)

    print('--- для сравнения: старый логгер Дня 23 ---')
    show('LOG_START     ', call(s, LOG_START, struct.pack('<II', 5, 3), wake=True))
    time.sleep(0.3)
    show('LOG_STATUS    ', call(s, LOG_STATUS, wake=True))
    call(s, LOG_STOP, wake=True)

    s.close()


if __name__ == '__main__':
    main()