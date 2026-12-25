#!/usr/bin/env python3
"""Leg node tests on a real Nucleo and CAN bus, with the servos simulated on the chip.

  cmake -S firmware/leg-node/stm32 -B build/hil -DBOARD=nucleo -DLEG_ID=1 -DSIM_SERVOS=ON
  cmake --build build/hil && firmware/stm32c0/flash_swd.sh build/hil 1
  sudo ip link set can0 up type can bitrate 1000000
  python3 firmware/leg-node/test/hil.py build/hil            # all; or name some: wake estop faults

Plays the CM5 (SYNC and LEG_CMD at 200 Hz) and sets the faults of stm32/bench.h over SWD.
It overwrites the leg's saved config.
"""
import argparse
import math
import os
import re
import subprocess
import sys
import threading
import time

import can
import cantools

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..', '..', '..')
sys.path.insert(0, os.path.join(ROOT, 'software/ros2_ws/src/vector_hw/scripts'))
import leg_config as lc  # noqa: E402

DBC = cantools.database.load_file(os.path.join(ROOT, 'protocol/vector.dbc'))
CLI = os.environ.get('STM32_PROGRAMMER_CLI', 'STM32_Programmer_CLI')
OFF, WAKE, ACTIVE, CROUCH, CAL, FAULT, TEST = range(7)
FIELDS = {'load_ma': (0, 16), 'ntc_mv': (2, 16), 'pg_fail': (4, 8), 'estop': (5, 8), 'dead': (6, 8), 'open': (7, 8),
          'hang': (8, 32), 'tick_max_us': (12, 32)}
GPIOD_MODER = 0x50000C00
MID, SLOPE = (1580, 1540, 1610), (1.420, 1.450, 1.390)  # bench.c


class Swd:
    def __init__(self, build):
        syms = subprocess.run(['arm-none-eabi-nm', os.path.join(build, 'leg-node')], capture_output=True, text=True, check=True)
        self.base = int(re.search(r'^(\w+) \w bench$', syms.stdout, re.M)[1], 16)

    def cli(self, *args, mode='HOTPLUG'):
        for _ in range(3):  # a write now and then fails with the ST-LINK busy
            r = subprocess.run([CLI, '-c', 'port=SWD', f'mode={mode}', '-q', *args], capture_output=True, text=True)
            if not r.returncode:
                return r.stdout
        raise RuntimeError(r.stdout.strip().splitlines()[-1])

    def set(self, **kw):
        args = []
        for k, v in kw.items():
            off, bits = FIELDS[k]
            args += [f'-w{bits}', hex(self.base + off), hex(v)]
        self.cli(*args)

    def word(self, addr):
        return int(re.search(r'0x%08X : (\w+)' % addr, self.cli('-r32', hex(addr), '4'))[1], 16)

    def tick_max(self):
        return self.word(self.base + FIELDS['tick_max_us'][0])

    def reset(self):
        subprocess.run([CLI, '-c', 'port=SWD', '-q', '-hardRst'], capture_output=True, check=True)


class Leg:
    """The CM5's side: a 200 Hz SYNC and LEG_CMD thread and everything the leg sends back."""

    def __init__(self, channel, node):
        self.channel, self.node = channel, node
        self.tx = can.Bus(interface='socketcan', channel=channel, receive_own_messages=False)
        self.rx = can.Bus(interface='socketcan', channel=channel, receive_own_messages=True, ignore_rx_error_frames=True)
        name = list(lc.LEGS)[node - 1]
        self.m_sync = DBC.get_message_by_name('SYNC')
        self.m_cmd = DBC.get_message_by_name(f'LEG_{name}_CMD')
        self.m_state = DBC.get_message_by_name(f'LEG_{name}_STATE')
        self.m_status = DBC.get_message_by_name(f'LEG_{name}_STATUS')
        self.sync = self.cmd = False
        self.enable, self.estop, self.target, self.n = False, False, [0.0, 0.0, 0.0], 0
        self.state, self.status, self.log, self.latency, self.last_sync, self.missed = {}, {}, [], [], None, 0
        self.alive = True
        threading.Thread(target=self._send, daemon=True).start()
        threading.Thread(target=self._recv, daemon=True).start()

    def _send(self):
        t = time.monotonic()
        while self.alive:
            t += 0.005
            time.sleep(max(0, t - time.monotonic()))
            if time.monotonic() - t > 0.1:
                t = time.monotonic()
            try:
                if self.cmd:
                    a = callable(self.target) and self.target(time.monotonic()) or self.target
                    d = self.m_cmd.encode(dict(coxa_target=a[0], femur_target=a[1], tibia_target=a[2],
                                               servo_enable=int(self.enable), counter=self.n & 0xff))
                    self.tx.send(can.Message(arbitration_id=self.m_cmd.frame_id, data=d, is_extended_id=False))
                if self.sync:
                    d = self.m_sync.encode(dict(counter=self.n & 0xffff, mode=0, estop=int(self.estop)))
                    self.tx.send(can.Message(arbitration_id=0, data=d, is_extended_id=False))
            except can.CanError:
                pass
            self.n += 1

    def _recv(self):
        while self.alive:
            try:
                m = self.rx.recv(timeout=0.2)
            except can.CanError:
                time.sleep(0.05)
                continue
            if m is None or m.is_error_frame or m.is_extended_id:
                continue
            if m.arbitration_id == 0 and not m.is_rx:  # our own SYNC, stamped when it went out
                if self.last_sync is not None:
                    self.missed += 1
                self.last_sync = m.timestamp
            elif m.arbitration_id == self.m_state.frame_id:
                if self.last_sync is not None:
                    self.latency.append((m.timestamp - self.last_sync) * 1000)
                    self.last_sync = None
                self.state = self.m_state.decode(m.data, decode_choices=False)
            elif m.arbitration_id == self.m_status.frame_id:
                self.status = self.m_status.decode(m.data, decode_choices=False)
                self.log.append((time.monotonic(), self.status['state'], self.status['faults'], self.pos()))

    def pos(self):
        s = self.state
        return [s.get('coxa_pos', 0), s.get('femur_pos', 0), s.get('tibia_pos', 0)]

    def wait(self, state, timeout, fault=None):
        """Seconds until the leg reports the state (and the fault bit), None if it doesn't."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            for t, s, f, _ in self.log[-3:]:
                if t >= t0 and s == state and (fault is None or f & 1 << lc.FAULTS.index(fault)):
                    return t - t0
            time.sleep(0.002)
        return None

    def faults(self):
        return [f for i, f in enumerate(lc.FAULTS) if self.status.get('faults', 0) & 1 << i]

    def stop(self):
        self.enable = self.estop = False
        self.target = [0.0, 0.0, 0.0]
        self.sync = self.cmd = True
        time.sleep(0.1)

    def go(self, timeout=6):
        self.stop()
        self.enable = True
        return self.wait(ACTIVE, timeout)


class Tests:
    def __init__(self, args):
        self.swd, self.leg = Swd(args.build), Leg(args.channel, args.node)
        self.bus, self.node, self.args = lc.Bus(args.channel), args.node, args
        self.failed = []

    def check(self, what, ok, value=''):
        print(f'  {"ok  " if ok else "FAIL"} {what}{f": {value}" if value != "" else ""}', flush=True)
        if not ok:
            self.failed.append(what)

    def key(self, name):
        return self.bus.request(self.node, 0xff, lc.LEG_KEY[name])[1]

    def quiet(self):
        """Nothing sent, leg off, all bench faults cleared."""
        self.swd.set(load_ma=500, ntc_mv=1650, pg_fail=0, estop=0, dead=0, open=0)
        self.leg.stop()
        self.leg.wait(OFF, 3)
        self.leg.sync = self.leg.cmd = False
        time.sleep(0.15)

    # ---- the tests ----

    def idle(self):
        self.quiet()
        n0, t0 = len(self.leg.log), time.monotonic()
        time.sleep(2)
        rate = (len(self.leg.log) - n0) / (time.monotonic() - t0)
        self.check('reports by itself every 50 ms without SYNC', 18 < rate < 21, f'{rate:.1f}/s')
        self.check('off', self.leg.status['state'] == OFF)

    def calibrate(self):
        self.quiet()
        self.bus.request(self.node, 0xff, 0, op=lc.OP_DEFAULTS)
        self.leg.stop()
        self.leg.enable = True
        self.check('uncalibrated leg stays off when enabled', self.leg.wait(WAKE, 0.5) is None, self.leg.faults())
        self.quiet()
        st, _ = self.bus.request(self.node, 0xff, 0, op=lc.OP_CALIBRATE)
        self.check('calibration starts', st == lc.ST_OK)
        done = None
        for _, _, v, _, st in self.bus.replies(self.node, 45):
            if st == lc.ST_CAL_DONE:
                done = v
                break
        self.check('three joints calibrated', done == 1)
        for j in range(3):
            mid = self.bus.request(self.node, j, lc.KEY['mid_mv'])[1] / 10
            slope = self.bus.request(self.node, j, lc.KEY['slope'])[1] / 1e4
            self.check(f'{lc.JOINTS[j]} fit', abs(mid - MID[j]) < 6 and abs(slope - SLOPE[j]) < 0.01,
                       f'{mid:.1f} mV, {slope:.4f} mV/us (servo: {MID[j]}, {SLOPE[j]})')
        self.check('wakes from where the calibration left it', self.leg.go() is not None, self.leg.faults())

    def config(self):
        self.quiet()
        for _ in range(2):  # one save per slot
            self.bus.request(self.node, 0xff, 0, op=lc.OP_SAVE, timeout=0.5)
        magic = [self.swd.word(a) for a in (0x0803F000, 0x0803F800)]
        self.check('both flash slots written', magic == [0x56454733] * 2, ' '.join(f'{m:08x}' for m in magic))
        before = [self.bus.request(self.node, j, k) for j in range(3) for k in range(1, 10)]
        self.swd.reset()
        time.sleep(1)
        after = [self.bus.request(self.node, j, k) for j in range(3) for k in range(1, 10)]
        self.check('all 27 settings survive a reset', before == after)
        cause = self.key('reset_cause')
        self.check("reset cause: the debugger's reset", cause and not cause & 4, [r for i, r in enumerate(lc.RESETS) if cause & 1 << i])
        self.check('bad value refused', self.bus.request(self.node, 0, lc.KEY['slope'], 99999, lc.OP_WRITE)[0] == 2)
        self.check('bad key refused', self.bus.request(self.node, 0, 77)[0] == 1)

    def wake(self):
        self.quiet()
        t = self.leg.go()
        self.check('wakes', t is not None, f'{t:.2f} s' if t else self.leg.faults())
        self.leg.latency, self.leg.missed = [], 0
        self.swd.set(tick_max_us=0)
        err, lag = [], 0.035
        wave = lambda t: [25 * math.sin(2 * math.pi * 0.8 * t + p) for p in (0, 2, 4)]  # noqa: E731
        self.leg.target = wave
        time.sleep(0.5)
        t0 = time.monotonic()
        while time.monotonic() - t0 < 8:
            err.append(max(abs(a - b) for a, b in zip(self.leg.pos(), wave(time.monotonic() - lag))))
            time.sleep(0.01)
        lat = sorted(self.leg.latency)
        err.sort()
        self.check('follows a 25 deg, 0.8 Hz sine', err[int(len(err) * .99)] < 5, f'99 % within {err[int(len(err) * .99)]:.1f} deg')
        self.check('answers every SYNC', self.leg.missed == 0 and len(lat) > 1500, f'{len(lat)} answers, {self.leg.missed} missed')
        self.check('answer time', lat[int(len(lat) * .99)] < 2.0,
                   f'median {lat[len(lat) // 2]:.2f}, 99 % {lat[int(len(lat) * .99)]:.2f}, max {lat[-1]:.2f} ms')
        us = self.swd.tick_max()
        self.check('1 ms loop has room (simulated servos included)', us < 800, f'longest tick {us} us')
        self.leg.target = [170.0, -170.0, 170.0]
        time.sleep(1.0)
        self.check('targets clamped to the joint limits', all(abs(abs(p) - 80) < 2 for p in self.leg.pos()), self.leg.pos())
        self.leg.target = [0.0, 0.0, 0.0]
        t0, first = time.monotonic(), self.leg.pos()[0]
        while abs(self.leg.pos()[0]) > 5 and time.monotonic() - t0 < 2:
            time.sleep(0.002)
        speed = (abs(first) - 5) / (time.monotonic() - t0)
        self.check('slewed at no more than 400 deg/s', 200 < speed < 440, f'{speed:.0f} deg/s')

    def synclost(self):
        self.quiet()
        self.leg.go()
        self.leg.target = [30.0, 0.0, 0.0]
        time.sleep(0.5)
        self.leg.sync = self.leg.cmd = False
        t = self.leg.wait(CROUCH, 1)
        self.check('SYNC lost: crouches', t is not None and t < 0.2, f'after {t * 1000:.0f} ms' if t else '')
        time.sleep(0.5)
        self.leg.sync = self.leg.cmd = True
        t = self.leg.wait(ACTIVE, 1)
        self.check('SYNC back: active again', t is not None and not self.leg.faults(), self.leg.faults())
        self.leg.sync = self.leg.cmd = False
        self.leg.wait(CROUCH, 1)
        t = self.leg.wait(OFF, 3)
        self.check('no SYNC for 2 s: off', t is not None and 1.8 < t < 2.2, f'{t:.2f} s' if t else '')
        self.leg.sync = True  # a CM5 that restarted: SYNC runs, nothing has commanded the legs yet
        t = self.leg.wait(WAKE, 1)
        self.check('SYNC alone does not wake it again', t is None)

    def estop(self):
        self.quiet()
        self.leg.go()
        self.leg.estop = True
        t = self.leg.wait(OFF, 1, 'estop')
        self.check('SYNC e-stop: off', t is not None and t < 0.05, f'{t * 1000:.0f} ms' if t else self.leg.faults())
        self.check('no wake while the flag is set', self.leg.wait(WAKE, 0.5) is None)
        self.check('calibration refused', self.bus.request(self.node, 0xff, 0, op=lc.OP_CALIBRATE)[0] == 3)
        self.leg.estop = False
        self.check('stays off after release while still enabled', self.leg.wait(WAKE, 0.5) is None)
        t = self.leg.go()
        self.check('wakes on a new enable', t is not None)
        self.swd.set(estop=1)
        self.check('e-stop line: off', self.leg.wait(OFF, 1, 'estop') is not None or self.leg.status['state'] == OFF, self.leg.faults())
        self.swd.set(estop=0)

    def faults(self):
        self.quiet()
        self.leg.go()
        self.swd.set(load_ma=7500)
        t = self.leg.wait(FAULT, 2, 'overload')
        self.check('7.5 A stall: fault', t is not None or self.leg.status['state'] == FAULT, self.leg.faults())
        self.swd.set(load_ma=500)
        self.check('stays off until a new enable', self.leg.wait(WAKE, 0.5) is None)
        self.check('wakes again', self.leg.go() is not None)
        self.swd.set(load_ma=4500)
        self.check('4.5 A is allowed', self.leg.wait(FAULT, 1.5) is None)
        self.swd.set(load_ma=500, pg_fail=1)
        self.leg.wait(FAULT, 1, 'buck')
        self.check('power-good lost: fault', self.leg.status['state'] == FAULT and 'buck' in self.leg.faults(), self.leg.faults())
        self.check('no wake without power-good', self.leg.go(2) is None, self.leg.faults())
        self.swd.set(pg_fail=0)
        self.leg.go()
        self.swd.set(ntc_mv=400)  # ~98 C
        self.leg.wait(FAULT, 1, 'overload')
        self.check('hot board: fault', self.leg.status['state'] == FAULT, f'{self.leg.status["temperature"]} C')
        self.swd.set(ntc_mv=580)  # ~72 C
        self.check('no wake at 72 C', self.leg.go(2) is None, f'{self.leg.status["temperature"]} C')
        self.swd.set(ntc_mv=0)
        self.check('no wake with the NTC shorted', self.leg.go(2) is None, f'{self.leg.status["temperature"]} C')
        self.swd.set(ntc_mv=1650)
        self.check('wakes once cool', self.leg.go() is not None)

    def servos(self):
        self.quiet()
        self.swd.set(dead=2)
        t = self.leg.go(5)
        self.check('dead femur servo: wake fails', t is None and 'wake' in self.leg.faults(), self.leg.faults())
        self.swd.set(dead=0, open=4)
        t = self.leg.go(5)
        self.check('broken tibia wiper: wake fails', t is None and 'wake' in self.leg.faults(), self.leg.faults())
        self.swd.set(open=0)
        self.check('wakes with both fixed', self.leg.go() is not None)

    def selftest(self):
        self.quiet()
        self.bus.request(self.node, 0xff, 0, op=lc.OP_SELFTEST)
        got = {}
        for _, k, v, _, st in self.bus.replies(self.node, 2):
            if st in (lc.ST_TEST_PASS, lc.ST_TEST_FAIL):
                got[k] = st == lc.ST_TEST_PASS
            if st == lc.ST_TEST_DONE:
                break
        bad = [lc.TESTS[k][0] for k, ok in got.items() if not ok]
        self.check('all 11 items answered, only the ToF missing', len(got) == 11 and bad in ([], ['ToF']), bad)

    def bus_abuse(self):
        self.quiet()
        self.leg.go()
        self.check('bootloader refused while active', self.bus.boot(self.node, b'\x01boot')[0] == lc.B_BUSY)
        self.check('save refused while active', self.bus.request(self.node, 0xff, 0, op=lc.OP_SAVE)[0] == 3)
        tx = can.Bus(interface='socketcan', channel=self.args.channel)
        bad = 0
        for i in range(1500):  # wrong lengths, remote and extended frames on the leg's own IDs
            fid = (0x000, 0x010 | self.node, 0x050 | self.node, 0x070 | self.node, self.node)[i % 5]
            kind = i % 4
            m = can.Message(arbitration_id=fid if kind != 3 else 0x18FF0000 | fid, is_extended_id=kind == 3, is_remote_frame=kind == 2,
                            data=b'' if kind == 2 else bytes([0xff] * (i % 3)))
            try:
                tx.send(m)
            except can.CanError:
                bad += 1
            time.sleep(0.0005)
        self.check('malformed frames change nothing', self.leg.status['state'] == ACTIVE and not self.leg.faults(), self.leg.faults())
        self.leg.latency, self.leg.missed = [], 0
        end = time.monotonic() + 5
        others = [n for n in range(1, 7) if n != self.node]
        sent = 0
        while time.monotonic() < end:  # the other five legs' commands and answers, plus some
            for n in others:
                for f in (0x010, 0x020, 0x030):
                    try:
                        tx.send(can.Message(arbitration_id=f | n, data=bytes(8), is_extended_id=False))
                        sent += 1
                    except can.CanError:
                        pass
            time.sleep(0.0035)
        lat = sorted(self.leg.latency)
        self.check('answers under full traffic', self.leg.missed <= 2 and self.leg.status['state'] == ACTIVE,
                   f'{sent / 5:.0f} extra frames/s, {len(lat)} answers, {self.leg.missed} missed, 99 % {lat[int(len(lat) * .99)]:.2f} ms')
        tx.shutdown()

    def busoff(self):
        """The CAN transmit pin (PD1) taken off the controller: it never reads back the bits it
        sends, as with CANH shorted to CANL."""
        self.quiet()
        before, up = self.key('can_errors'), self.key('uptime_s')
        self.leg.go()
        moder = self.swd.word(GPIOD_MODER)
        self.swd.cli('-w32', hex(GPIOD_MODER), hex(moder | 0xC))
        time.sleep(1)
        self.swd.cli('-w32', hex(GPIOD_MODER), hex(moder))
        t0 = time.monotonic()
        n0 = len(self.leg.log)
        while len(self.leg.log) == n0 and time.monotonic() - t0 < 3:
            time.sleep(0.005)
        self.check('back on the bus', len(self.leg.log) > n0, f'{(time.monotonic() - t0) * 1000:.0f} ms after the pin')
        t = self.leg.wait(ACTIVE, 3)
        self.check('active again', t is not None, self.leg.faults())
        n = (self.key('can_errors') >> 16) - (before >> 16)
        self.check('bus-off counted, no reset', n > 0 and self.key('uptime_s') >= up, f'{n} times')

    def watchdog(self):
        self.quiet()
        self.leg.go()
        self.swd.set(hang=1)
        self.leg.stop()
        time.sleep(1.2)
        cause = self.key('reset_cause')
        self.check('hung loop: the watchdog resets it', cause & 4, [r for i, r in enumerate(lc.RESETS) if cause & 1 << i])
        self.check('comes back off', self.leg.wait(OFF, 1) is not None)
        self.check('and wakes', self.leg.go() is not None)


ORDER = ['idle', 'calibrate', 'config', 'wake', 'synclost', 'estop', 'faults', 'servos', 'selftest', 'bus_abuse', 'watchdog', 'busoff']


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('build', help='the SIM_SERVOS build directory')
    p.add_argument('tests', nargs='*', metavar='test', help=' '.join(ORDER))
    p.add_argument('--channel', default='can0')
    p.add_argument('--node', type=int, default=1)
    args = p.parse_args()
    if set(args.tests) - set(ORDER):
        p.error(f'tests are: {" ".join(ORDER)}')
    t = Tests(args)
    for name in args.tests or ORDER:
        print(name, flush=True)
        try:
            getattr(t, name)()
        except (TimeoutError, RuntimeError, KeyError) as e:
            t.check(f'{name} finished', False, e)
    t.quiet()
    t.leg.alive = False
    time.sleep(0.3)
    for b in (t.leg.tx, t.leg.rx, t.bus.bus):
        b.shutdown()
    print(f'{len(t.failed)} failed' + ''.join(f'\n  {f}' for f in t.failed))
    return bool(t.failed)


if __name__ == '__main__':
    sys.exit(main())
