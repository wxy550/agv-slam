"""幻尔（Hiwonder）四路编码电机驱动模块 I2C 驱动。

寄存器定义来自 PX4 的 HiwonderEMM 驱动与幻尔官方 Arduino 例程：
    I2C 地址        0x34（400 kHz）
    0x00 电池电压   2 字节，小端，单位 mV
    0x14 电机类型   1 = TT，2 = N20，3 = JGB37-520
    0x15 编码器极性 0/1
    0x1F 固定 PWM   4 字节（开环，-127~127）
    0x33 固定速度   4 字节（闭环，-127~127）  ← 本项目用这个
    0x3C 编码器总计 16 字节（4 个 int32 小端）

通信时序与 Arduino Wire 一致：
    写：S(addr+W) reg data... P
    读：S(addr+W) reg P，然后 S(addr+R) data... P
即“先写寄存器地址、再单独读”，不用重复起始位（repeat start）。
"""

from smbus2 import SMBus, i2c_msg
import time

DEFAULT_ADDR = 0x34

REG_BATTERY = 0x00
REG_MOTOR_TYPE = 0x14
REG_ENCODER_POLARITY = 0x15
REG_PWM = 0x1F
REG_SPEED = 0x33
REG_ENCODER_TOTAL = 0x3C

MOTOR_TYPE_TT = 1
MOTOR_TYPE_N20 = 2
MOTOR_TYPE_JGB37_520 = 3


class HiwonderEMM:
    """四路编码电机驱动板的最小封装。"""

    def __init__(self, bus_no=1, addr=DEFAULT_ADDR):
        self.bus = SMBus(bus_no)
        self.addr = addr

    # ---------------- 底层读写 ----------------
    def _read(self, reg, length):
        # 必须用重复起始位（write + read 合成一次传输）。
        # 拆成“写-停止-再读”会偶发读到 0 或错位字节（实测）。
        msg = i2c_msg.read(self.addr, length)
        self.bus.i2c_rdwr(i2c_msg.write(self.addr, [reg]), msg)
        return list(msg)

    def _write(self, reg, data):
        self.bus.i2c_rdwr(i2c_msg.write(self.addr, [reg] + list(data)))

    # ---------------- 状态读取 ----------------
    def voltage_mv(self):
        """电池电压（mV）。"""
        d = self._read(REG_BATTERY, 2)
        return d[0] | (d[1] << 8)

    def motor_type(self):
        return self._read(REG_MOTOR_TYPE, 1)[0]

    def encoder_polarity(self):
        return self._read(REG_ENCODER_POLARITY, 1)[0]

    def encoder_counts(self):
        """四路编码器累计脉冲 [M1, M2, M3, M4]（int32）。"""
        d = self._read(REG_ENCODER_TOTAL, 16)
        return [
            int.from_bytes(bytes(d[i * 4:(i + 1) * 4]), 'little', signed=True)
            for i in range(4)
        ]

    # ---------------- 配置与控制 ----------------
    def init_closed_loop(self, motor_type=MOTOR_TYPE_JGB37_520, polarity=1):
        """切到闭环速度模式并设置编码器极性。"""
        self._write(REG_MOTOR_TYPE, [motor_type])
        time.sleep(0.05)
        self._write(REG_ENCODER_POLARITY, [polarity])
        time.sleep(0.05)

    def set_speeds(self, s1, s2, s3, s4):
        """四路闭环速度，单位 -127~127（超出自动截断）。"""
        vals = []
        for v in (s1, s2, s3, s4):
            v = max(-127, min(127, int(round(v))))
            vals.append(v & 0xFF)
        self._write(REG_SPEED, vals)

    def stop(self):
        self.set_speeds(0, 0, 0, 0)

    def close(self):
        try:
            self.stop()
        except Exception:
            pass
        try:
            self.bus.close()
        except Exception:
            pass
