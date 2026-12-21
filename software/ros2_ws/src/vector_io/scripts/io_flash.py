#!/usr/bin/env python3
"""Flash the carrier's IO MCU from the CM5 through ST's ROM bootloader on its USART1.

  io_flash.py io-node.bin [--port /dev/ttyAMA2]

With io_bridge running, asks it (io/bootloader) to let go of the port, and to reset the MCU into
the bootloader if the application is talking. Then it probes for the bootloader, sends the
request itself if nothing answers, and vector_io.stm32boot erases, writes, verifies and starts
the image. The probe only ever runs on a free port: opening it at 115200 8E1 under the bridge
would change the bridge's settings too.
"""
import argparse
import sys
import time

import serial

from vector_io import link, stm32boot


def via_bridge(timeout=3.0):
    """None: no bridge; 'sent': it asked the MCU for the bootloader; 'released': port free only."""
    try:
        import rclpy
        from std_srvs.srv import Trigger
    except ImportError:
        return None
    rclpy.init()
    node = rclpy.create_node('io_flash')
    try:
        cli = node.create_client(Trigger, 'io/bootloader')
        if not cli.wait_for_service(timeout_sec=timeout):
            return None
        fut = cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
        res = fut.result()
        if res is None or not res.success:
            print('io_bridge:', res.message if res else 'no answer')
            return None
        print('io_bridge:', res.message)
        return 'sent' if 'requested' in res.message else 'released'
    finally:
        node.destroy_node()
        rclpy.shutdown()


def direct(port):
    with serial.Serial(port, 1000000, timeout=0.1) as s:
        s.write(link.encode(link.BOOTLOADER, link.BOOT_MAGIC.to_bytes(4, 'little')))
        s.flush()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('image')
    ap.add_argument('--port', default='/dev/ttyAMA2')
    ap.add_argument('--baud', type=int, default=115200, help='bootloader baud rate (autobaud, up to 115200)')
    a = ap.parse_args()
    with open(a.image, 'rb') as f:
        image = f.read()

    def rom():
        return serial.Serial(a.port, a.baud, parity=serial.PARITY_EVEN, timeout=0.5)

    # the bridge first, so the port is free for the probe
    if via_bridge() == 'sent':
        time.sleep(0.3)
    # a bootloader already running (asked for just now, or an earlier update cut short) answers
    # the probe; a 1 Mbaud message first would make a fresh one lock onto the wrong baud rate
    with rom() as s:
        try:
            stm32boot.Bootloader(s).sync(tries=1)
            synced = True
            print('ROM bootloader running')
        except stm32boot.BootError:
            synced = False
    if not synced:
        print(f'sending the bootloader request on {a.port}')
        direct(a.port)
        time.sleep(0.3)
    with rom() as s:
        try:
            stm32boot.flash(stm32boot.Bootloader(s), image, synced=synced)
        except stm32boot.BootError as e:
            sys.exit(f'io_flash: {e}')
    print('started')


if __name__ == '__main__':
    main()
