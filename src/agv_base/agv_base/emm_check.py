"""驱动板连通性与电机点动自检工具。

用法：
    ros2 run agv_base emm_check            # 自动扫 bus 0/1/2 找 0x34
    ros2 run agv_base emm_check 1          # 指定 /dev/i2c-1
    ros2 run agv_base emm_check 1 --jog    # 再逐个点动 M1~M4（离地！）
"""

import sys
import time

from agv_base.hiwonder_emm import HiwonderEMM


def scan_buses():
    """逐条总线试着读一次电压，能读到就说明 0x34 在这条总线上。"""
    found = []
    for b in (0, 1, 2):
        try:
            emm = HiwonderEMM(b)
            emm.voltage_mv()
            emm.close()
            found.append(b)
        except Exception:
            pass
    return found


def main():
    argv = sys.argv[1:]
    do_jog = '--jog' in argv
    buses = [int(a) for a in argv if a.isdigit()]
    if not buses:
        buses = scan_buses()
        if not buses:
            print('没找到 0x34，检查接线/供电，或手动指定 bus：emm_check 1')
            return 1
        print('自动扫描到 0x34 的总线：%s' % buses)

    bus_no = buses[0]
    emm = HiwonderEMM(bus_no)
    print('总线 /dev/i2c-%d' % bus_no)
    print('  电池电压 : %d mV' % emm.voltage_mv())

    # 驱动板每次上电后 type/polarity 都会复位，这里先初始化成闭环模式
    if emm.motor_type() != 3 or emm.encoder_polarity() != 1:
        print('  初始化: type=3(闭环) pol=1 ...', end='', flush=True)
        emm.init_closed_loop()
        print(' 完成')
    print('  电机类型 : %d' % emm.motor_type())
    print('  编码器极性: %d' % emm.encoder_polarity())
    print('  编码器计数: %s' % emm.encoder_counts())

    if not do_jog:
        emm.close()
        return 0

    print('\n逐个点动（每路 1.2 秒，速度 15）—— 车轮必须离地！')
    for ch in range(4):
        cmd = [0, 0, 0, 0]
        cmd[ch] = 15
        print('  M%d +15 ...' % (ch + 1), end='', flush=True)
        emm.set_speeds(*cmd)
        time.sleep(1.2)
        emm.set_speeds(0, 0, 0, 0)
        time.sleep(0.4)
        print(' 完成')

    print('\n最后读一次编码器：%s' % emm.encoder_counts())
    emm.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
