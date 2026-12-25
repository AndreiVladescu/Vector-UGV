#!/usr/bin/env python3
"""Gets the A7670E plug-in board on J801 (UART4, /dev/ttyAMA4) ready for pppd: power, UART speed,
SIM, APN, registration. Runs before every dial (vector-lte.service); exits 0 when the modem is
registered, non-zero otherwise, so systemd tries again.

- Wakes the modem: SLEEP (GPIO27, the module's DTR) low. If nothing answers, it may still be in
  data mode (the CM5 was reset mid-call) or at another speed: +++ and AT at every common speed.
  Then a PWRKEY pulse (GPIO17 through 1k, 1.2 s, then released) and up to 20 s for it to boot;
  then a 3 s one, which switches a stuck module off, and on again.
- Sets the UART: the board has no RTS/CTS, so no flow control; AT+IPR to --baud when it still
  answers at its factory 115200.
- Checks the SIM, sets the APN on context 1 and waits up to --register-s for the network.
- Writes {state, dbm, operator, act, error, t} to --status for link_manager: pppd holds the only
  AT port while the link is up, so this is the last signal reading until the next dial.

Stdlib only. GPIOs through `pinctrl` (Pi 5 / CM5); --pwrkey none skips the pulse.
"""
import argparse
import json
import os
import select
import subprocess
import sys
import termios
import time
import tty

FACTORY_BAUD = 115200
SCAN = (921600, 460800, 230400, 115200, 57600, 9600)


class Modem:
    def __init__(self, path, baud):
        self.path = path
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self.set_baud(baud)

    def set_baud(self, baud):
        speed = getattr(termios, f'B{baud}')
        tty.setraw(self.fd)
        a = termios.tcgetattr(self.fd)
        a[2] = (a[2] & ~termios.CRTSCTS) | termios.CLOCAL | termios.CREAD
        a[4] = a[5] = speed
        termios.tcsetattr(self.fd, termios.TCSANOW, a)
        self.baud = baud
        self.drain()

    def close(self):
        os.close(self.fd)

    def drain(self):
        termios.tcflush(self.fd, termios.TCIFLUSH)
        while select.select([self.fd], [], [], 0.05)[0]:
            try:
                if not os.read(self.fd, 4096):
                    break
            except BlockingIOError:
                break

    def read_until(self, ends, timeout):
        """Lines until one starts with any of `ends` -> (all text, that line or None)."""
        buf, end = b'', time.monotonic() + timeout
        while True:
            lines = buf.replace(b'\r', b'\n').split(b'\n')
            for line in lines[:-1]:
                s = line.strip().decode(errors='replace')
                if any(s.startswith(e) for e in ends):
                    return buf.decode(errors='replace'), s
            left = end - time.monotonic()
            if left <= 0 or not select.select([self.fd], [], [], left)[0]:
                return buf.decode(errors='replace'), None
            try:
                buf += os.read(self.fd, 4096)
            except BlockingIOError:
                pass

    def at(self, cmd, timeout=2.0):
        """-> (ok, reply text)."""
        self.drain()
        os.write(self.fd, cmd.encode() + b'\r')
        text, last = self.read_until(('OK', 'ERROR', '+CME ERROR'), timeout)
        return last == 'OK', text


def field(text, prefix):
    """The value after '+CSQ: ' etc. in a reply, or None."""
    for line in text.replace('\r', '\n').split('\n'):
        line = line.strip()
        if line.startswith(prefix):
            return line[len(prefix):].strip()
    return None


def csq_dbm(text):
    v = field(text, '+CSQ:')
    try:
        rssi = int(v.split(',')[0])
    except (AttributeError, ValueError):
        return None
    return None if rssi == 99 else -113 + 2 * rssi


def registered(text, prefix):
    """+CEREG: n,stat[,...] -> stat in (1 home, 5 roaming)."""
    v = field(text, prefix)
    try:
        return int(v.split(',')[1]) in (1, 5)
    except (AttributeError, ValueError, IndexError):
        return False


class Gpio:
    def __init__(self, tool='pinctrl', dry=False):
        self.tool, self.dry = tool, dry

    def set(self, pin, *args):
        if pin is None:
            return
        cmd = [self.tool, 'set', str(pin), *args]
        if self.dry:
            print(' '.join(cmd))
            return
        subprocess.run(cmd, check=False)


def write_status(path, **kw):
    if not path:
        return
    kw['t'] = time.time()
    tmp = path + '.tmp'
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    with open(tmp, 'w') as f:
        json.dump(kw, f)
    os.replace(tmp, path)


def answers(m, baud, tries=3):
    m.set_baud(baud)
    for _ in range(tries):
        if m.at('AT', 0.5)[0]:
            return True
    return False


def find(m, bauds, wait_s):
    """The speed the modem answers at, trying each in turn until wait_s runs out; None if silent."""
    end = time.monotonic() + wait_s
    while True:
        for b in bauds:
            if answers(m, b, 1):
                return b
        if time.monotonic() > end:
            return None


def escape(m, bauds, guard_s):
    """Out of PPP data mode: +++ with silence around it, at each speed. -> the speed, or None."""
    for b in bauds:
        m.set_baud(b)
        time.sleep(guard_s)
        os.write(m.fd, b'+++')
        time.sleep(guard_s)
        os.write(m.fd, b'\r')  # in command mode +++ was the start of a line: end it
        time.sleep(0.1)
        if m.at('ATH', 0.5)[0] or answers(m, b, 1):
            return b
    return None


def run(a, log=print):
    gpio = Gpio(a.pinctrl, a.dry_gpio)
    status = dict(state='starting', dbm=None, operator=None, act=None, error=None)
    write_status(a.status, **status)

    def fail(msg):
        log(msg)
        status.update(state='error', error=msg)
        write_status(a.status, **status)
        return 1

    gpio.set(a.sleep_gpio, 'op', 'dl')  # DTR low: the module stays awake
    bauds = [a.baud] + ([FACTORY_BAUD] if a.baud != FACTORY_BAUD else [])
    try:
        m = Modem(a.port, a.baud)
    except OSError as e:
        return fail(f'{a.port}: {e}')
    try:
        def pulse(s):
            gpio.set(a.pwrkey, 'op', 'dl' if a.pwrkey_active == 'low' else 'dh')
            time.sleep(s)
            gpio.set(a.pwrkey, 'ip', 'pn')  # released: the board's own pull holds it

        found = find(m, bauds, 0)
        if found is None:
            log('modem silent: trying to leave data mode, and other speeds')
            found = escape(m, bauds + [b for b in SCAN if b not in bauds], a.guard_s)
        if found is None and a.pwrkey is not None:
            log('modem silent: PWRKEY pulse')
            pulse(a.pulse_s)
            found = find(m, bauds, a.boot_s)
        if found is None and a.pwrkey is not None:
            log('modem still silent: switching it off and on')
            pulse(a.off_s)
            time.sleep(a.off_s)
            pulse(a.pulse_s)
            found = find(m, bauds, a.boot_s)
        if found is None:
            return fail(f'no answer on {a.port} at {", ".join(map(str, bauds))} baud')
        if found != a.baud:
            log(f'modem at {found} baud: switching it to {a.baud}')
            m.at(f'AT+IPR={a.baud}')
            time.sleep(0.1)
            if not answers(m, a.baud):
                return fail(f'no answer at {a.baud} baud after AT+IPR')
        for cmd in ('ATE0', 'AT+IFC=0,0', 'AT+CSCLK=0', 'AT+CMEE=2'):
            m.at(cmd)

        ok, text = m.at('AT+CPIN?', 5)
        pin = field(text, '+CPIN:') or field(text, '+CME ERROR:') or 'no reply'
        if pin != 'READY':
            return fail(f'SIM: {pin}')
        if a.apn is not None:
            ok, text = m.at(f'AT+CGDCONT=1,"IP","{a.apn}"')
            if not ok:
                return fail(f'APN not set: {text.strip()}')

        end = time.monotonic() + a.register_s
        while True:
            status['dbm'] = csq_dbm(m.at('AT+CSQ')[1])
            reg = registered(m.at('AT+CEREG?')[1], '+CEREG:') or registered(m.at('AT+CREG?')[1], '+CREG:')
            if reg:
                break
            status['state'] = 'searching'
            write_status(a.status, **status)
            if time.monotonic() > end:
                return fail(f'not registered after {a.register_s:.0f} s (signal {status["dbm"]} dBm)')
            time.sleep(a.poll_s)
        cops = field(m.at('AT+COPS?', 5)[1], '+COPS:')
        if cops:
            parts = cops.split(',')
            status['operator'] = parts[2].strip('"') if len(parts) > 2 else None
            status['act'] = {'7': 'LTE', '0': 'GSM', '2': 'UMTS'}.get(parts[3].strip(), parts[3]) if len(parts) > 3 else None
        status['state'] = 'registered'
        write_status(a.status, **status)
        log(f'registered: {status["operator"]} {status["act"]}, {status["dbm"]} dBm')
        return 0
    finally:
        m.close()


def args(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('--port', default='/dev/ttyAMA4')
    p.add_argument('--baud', type=int, default=921600)
    p.add_argument('--apn', default=None, help='APN for context 1; leave out to keep what the modem has')
    p.add_argument('--pwrkey', default='17', help="GPIO of PWRKEY, 'none' to skip the pulse")
    p.add_argument('--pwrkey-active', choices=('low', 'high', 'none'), default='low',
                   help='low: the pin goes to the module PWRKEY; high: the board inverts it; none: no pulse')
    p.add_argument('--sleep-gpio', default='27', help="GPIO of SLEEP (DTR), 'none' to leave it")
    p.add_argument('--status', default='/run/vector/lte.json')
    p.add_argument('--register-s', type=float, default=90)
    p.add_argument('--boot-s', type=float, default=20)
    p.add_argument('--pulse-s', type=float, default=1.2)
    p.add_argument('--off-s', type=float, default=3.0, help='PWRKEY pulse that switches the module off (at least 2.5 s)')
    p.add_argument('--guard-s', type=float, default=1.1, help='silence before and after +++')
    p.add_argument('--poll-s', type=float, default=2)
    p.add_argument('--pinctrl', default='pinctrl')
    p.add_argument('--dry-gpio', action='store_true', help='print the GPIO commands instead')
    a = p.parse_args(argv)
    a.pwrkey = None if a.pwrkey == 'none' or a.pwrkey_active == 'none' else int(a.pwrkey)
    a.sleep_gpio = None if a.sleep_gpio == 'none' else int(a.sleep_gpio)
    if a.apn == '':
        a.apn = None
    return a


if __name__ == '__main__':
    sys.exit(run(args(), log=lambda s: print(s, flush=True)))
