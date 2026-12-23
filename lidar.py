"""Leitura do LiDAR Benewake VLS-H5 por um adaptador USB-serial."""

import struct
import time

import numpy as np
import serial


def _crc_table():
    table = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = ((c << 1) ^ 0x4D) & 0xFF if c & 0x80 else (c << 1) & 0xFF
        table.append(c)
    return table


class VLSH5:
    # Frame (47 bytes): 54 2C | vel(2) | ang ini(2) | 12 x [dist(2) intens(1)] | ang fim(2) | tempo(2) | CRC
    HEADER = b"\x54\x2C"
    FRAME = 47
    CRC = _crc_table()

    def __init__(self, port):
        self.serial = serial.Serial(port, 230400, timeout=0)
        self.serial.reset_input_buffer()
        self.buffer = bytearray()
        self.points = 0      # pontos válidos recebidos
        self.errors = 0      # frames com CRC errado

    def start(self):
        self.serial.write(bytes([0xA5, 0x5A, 0x01, 0x00, 0x00]))

    def stop(self):
        try:
            for _ in range(3):
                self.serial.write(bytes([0xA5, 0x5A, 0x03, 0x00, 0x02]))
                time.sleep(0.05)
        finally:
            self.serial.close()

    def read(self):
        """Devolve arrays (ângulo em graus, distância em mm, intensidade) do que chegou."""
        if self.serial.in_waiting:
            self.buffer += self.serial.read(self.serial.in_waiting)

        buf, angles, dists, intens, pos = self.buffer, [], [], [], 0
        while True:
            i = buf.find(self.HEADER, pos)
            if i < 0:
                pos = max(pos, len(buf) - 1)
                break
            if len(buf) - i < self.FRAME:
                pos = i
                break

            frame = buf[i:i + self.FRAME]
            crc = 0
            for b in frame[:46]:
                crc = self.CRC[crc ^ b]
            if crc != frame[46]:
                self.errors += 1
                pos = i + 1
                continue

            start, = struct.unpack_from("<H", frame, 4)
            end, = struct.unpack_from("<H", frame, 42)
            step = ((end - start) % 36000) / 11          # trata a virada 359° -> 0°
            for k in range(12):
                d, it = struct.unpack_from("<HB", frame, 6 + 3 * k)
                angles.append(((start + step * k) % 36000) / 100)
                dists.append(d)
                intens.append(it)
            pos = i + self.FRAME

        del buf[:pos]
        self.points += len(angles)
        return np.array(angles, float), np.array(dists, float), np.array(intens, float)
