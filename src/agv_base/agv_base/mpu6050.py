#!/usr/bin/env python3
"""MPU6050 裸驱动（不依赖 ROS），供 chassis_node 直接调用。

I2C_RDWR 一次读 14 字节（0x3B~0x48），单次约 3.7 ms。
"""

import ctypes
import fcntl
import time

I2C_RDWR = 0x0707


class _I2CMsg(ctypes.Structure):
    _fields_ = [("addr", ctypes.c_uint16),
                ("flags", ctypes.c_uint16),
                ("len", ctypes.c_uint16),
                ("buf", ctypes.POINTER(ctypes.c_uint8))]


class _I2CRdwrData(ctypes.Structure):
    _fields_ = [("msgs", ctypes.POINTER(_I2CMsg)),
                ("nmsgs", ctypes.c_uint32)]


class MPU6050:
    REG_PWR = 0x6B
    REG_DATA = 0x3B
    REG_WHO = 0x75

    def __init__(self, bus=1, addr=0x68):
        self.addr = addr
        # 必须保存文件对象，否则 fd 被回收
        self._dev = open('/dev/i2c-%d' % bus, 'rb+', buffering=0)
        self.fd = self._dev.fileno()
        self._write(0x6B, 0x00)   # 唤醒
        time.sleep(0.05)
        self._write(0x1C, 0x00)   # ±2g
        self._write(0x1B, 0x00)   # ±250°/s
        self._write(0x1A, 0x03)   # DLPF 44Hz
        self._write(0x19, 0x09)   # 100Hz 采样

    def _write(self, reg, val):
        buf = (ctypes.c_uint8 * 2)(reg, val)
        msg = _I2CMsg(self.addr, 0, 2, ctypes.cast(buf, ctypes.POINTER(ctypes.c_uint8)))
        fcntl.ioctl(self.fd, I2C_RDWR, _I2CRdwrData(ctypes.pointer(msg), 1))

    def read_all(self):
        wbuf = (ctypes.c_uint8 * 1)(self.REG_DATA)
        rbuf = (ctypes.c_uint8 * 14)()
        msgs = (_I2CMsg * 2)()
        msgs[0] = _I2CMsg(self.addr, 0, 1, ctypes.cast(wbuf, ctypes.POINTER(ctypes.c_uint8)))
        msgs[1] = _I2CMsg(self.addr, 1, 14, ctypes.cast(rbuf, ctypes.POINTER(ctypes.c_uint8)))
        fcntl.ioctl(self.fd, I2C_RDWR, _I2CRdwrData(msgs, 2))
        b = bytes(rbuf)

        def s16(i):
            v = (b[i] << 8) | b[i + 1]
            return v - 65536 if v > 32767 else v

        return s16(0), s16(2), s16(4), s16(8), s16(10), s16(12)

    def gyro_bias(self, samples=100, delay=0.005, scale=131.0):
        """静止采样，返回 (bx, by, bz) 原始 LSB 均值。"""
        sx = sy = sz = 0.0
        n = 0
        for _ in range(samples):
            _, _, _, gx, gy, gz = self.read_all()
            sx += gx; sy += gy; sz += gz; n += 1
            time.sleep(delay)
        return sx / n, sy / n, sz / n
