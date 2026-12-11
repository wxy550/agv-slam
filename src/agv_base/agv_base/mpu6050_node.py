#!/usr/bin/env python3
"""MPU6050 → sensor_msgs/Imu

- 通过 /dev/i2c-1 批量读 14 字节（0x3B~0x48），用 ctypes 调 I2C_RDWR，速度快
- 启动时静止自动标定陀螺仪零偏
- 发布 /imu：angular_velocity(rad/s)、linear_acceleration(m/s²)

参数:
    bus (1)          I2C 总线号
    addr (0x68)      设备地址
    rate (100.0)     发布频率 Hz
    calib_sec (0.8)  启动标定时长
    gyro_scale       角速度量程换算，默认 ±250°/s → 131 LSB/(°/s)
    accel_scale      加速度量程换算，默认 ±2g → 16384 LSB/g
"""

import ctypes
import fcntl
import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

I2C_RDWR = 0x0707


class I2CMsg(ctypes.Structure):
    _fields_ = [("addr", ctypes.c_uint16),
                ("flags", ctypes.c_uint16),
                ("len", ctypes.c_uint16),
                ("buf", ctypes.POINTER(ctypes.c_uint8))]


class I2CRdwrData(ctypes.Structure):
    _fields_ = [("msgs", ctypes.POINTER(I2CMsg)),
                ("nmsgs", ctypes.c_uint32)]


class MPU6050:
    REG_PWR = 0x6B
    REG_DATA = 0x3B
    REG_WHO = 0x75

    def __init__(self, bus=1, addr=0x68):
        self.addr = addr
        # 必须保留文件对象引用，否则 fd 会被回收
        self._dev = open('/dev/i2c-%d' % bus, 'rb+', buffering=0)
        self.fd = self._dev.fileno()
        self._write_byte(self.REG_PWR, 0x00)      # 唤醒
        time.sleep(0.05)
        self._write_byte(0x1C, 0x00)              # 加速度 ±2g
        self._write_byte(0x1B, 0x00)              # 陀螺仪 ±250°/s
        self._write_byte(0x1A, 0x03)              # DLPF 44Hz
        self._write_byte(0x19, 0x09)              # 采样率 1kHz/(1+9)=100Hz

    def _write_byte(self, reg, val):
        buf = (ctypes.c_uint8 * 2)(reg, val)
        msg = I2CMsg(self.addr, 0, 2, ctypes.cast(buf, ctypes.POINTER(ctypes.c_uint8)))
        data = I2CRdwrData(ctypes.pointer(msg), 1)
        fcntl.ioctl(self.fd, I2C_RDWR, data)

    def _read(self, reg, n):
        wbuf = (ctypes.c_uint8 * 1)(reg)
        rbuf = (ctypes.c_uint8 * n)()
        msgs = (I2CMsg * 2)()
        msgs[0] = I2CMsg(self.addr, 0, 1, ctypes.cast(wbuf, ctypes.POINTER(ctypes.c_uint8)))
        msgs[1] = I2CMsg(self.addr, 1, n, ctypes.cast(rbuf, ctypes.POINTER(ctypes.c_uint8)))
        data = I2CRdwrData(msgs, 2)
        fcntl.ioctl(self.fd, I2C_RDWR, data)
        return bytes(rbuf)

    def who_am_i(self):
        return self._read(self.REG_WHO, 1)[0]

    def read_all(self):
        b = self._read(self.REG_DATA, 14)

        def s16(i):
            v = (b[i] << 8) | b[i + 1]
            return v - 65536 if v > 32767 else v

        ax, ay, az = s16(0), s16(2), s16(4)
        gx, gy, gz = s16(8), s16(10), s16(12)
        return ax, ay, az, gx, gy, gz


class MpuNode(Node):
    def __init__(self):
        super().__init__('mpu6050')
        p = self.declare_parameter
        self.bus = int(p('bus', 1).value)
        self.addr = int(p('addr', 0x68).value)
        self.rate = float(p('rate', 30.0).value)
        self.calib_sec = float(p('calib_sec', 0.8).value)
        self.gyro_scale = float(p('gyro_scale', 131.0).value)
        self.accel_scale = float(p('accel_scale', 16384.0).value)
        self.g = 9.80665

        self.imu = MPU6050(self.bus, self.addr)
        wid = self.imu.who_am_i()
        if wid != 0x68:
            self.get_logger().warn('WHO_AM_I=0x%02x（预期 0x68），仍继续' % wid)
        self.get_logger().info('MPU6050 在线 (WHO_AM_I=0x%02x)' % wid)

        # 静止标定零偏
        self.bias = [0.0, 0.0, 0.0]
        n = 0
        sx = sy = sz = 0.0
        t_end = time.time() + self.calib_sec
        while time.time() < t_end:
            _, _, _, gx, gy, gz = self.imu.read_all()
            sx += gx; sy += gy; sz += gz; n += 1
            time.sleep(0.005)
        if n:
            self.bias = [sx / n, sy / n, sz / n]
            self.get_logger().info(
                '陀螺仪零偏标定 (%d 样本): X=%+.2f Y=%+.2f Z=%+.2f °/s' %
                (n, self.bias[0] / self.gyro_scale, self.bias[1] / self.gyro_scale,
                 self.bias[2] / self.gyro_scale))

        self.pub = self.create_publisher(Imu, 'imu', 20)
        self.timer = self.create_timer(1.0 / self.rate, self.on_timer)

    def on_timer(self):
        ax, ay, az, gx, gy, gz = self.imu.read_all()
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'imu_link'

        msg.linear_acceleration.x = ax / self.accel_scale * self.g
        msg.linear_acceleration.y = ay / self.accel_scale * self.g
        msg.linear_acceleration.z = az / self.accel_scale * self.g

        d2r = math.pi / 180.0
        msg.angular_velocity.x = (gx - self.bias[0]) / self.gyro_scale * d2r
        msg.angular_velocity.y = (gy - self.bias[1]) / self.gyro_scale * d2r
        msg.angular_velocity.z = (gz - self.bias[2]) / self.gyro_scale * d2r

        # 姿态未知，用协方差标记
        msg.orientation_covariance[0] = -1.0
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = MpuNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
