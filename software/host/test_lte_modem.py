"""lte_modem.py against a simulated A7670E on a pseudo-terminal: python3 -m pytest software/host"""
import json
import os
import pty
import select
import sys
import termios
import threading
import time

sys.path.insert(0, os.path.dirname(__file__))
import lte_modem  # noqa: E402


class FakeModem:
    """Answers AT commands like an A7670E. It only understands the client at its own UART speed
    (read from the pty's settings), powers up on a PWRKEY pulse, echoes until ATE0."""

    def __init__(self, powered=True, baud=115200, sim='READY', register_after=1, data_mode=False, stuck=False):
        self.master, slave = pty.openpty()
        self.path = os.ttyname(slave)
        self.slave = slave  # kept open: the client's speed is read from it
        self.powered, self.baud, self.sim = powered, baud, sim
        self.register_after, self.reg_polls = register_after, 0
        self.echo, self.apn, self.log = True, None, []
        self.pwrkey_low_at = None
        self.data_mode, self.stuck = data_mode, stuck
        self.stop = False
        threading.Thread(target=self.loop, daemon=True).start()

    def gpio(self, pin, *args):
        self.log.append(('gpio', pin) + args)
        if pin == 17 and args[:2] == ('op', 'dl'):
            self.pwrkey_low_at = time.monotonic()
        elif pin == 17 and args[0] == 'ip' and self.pwrkey_low_at is not None:
            held = time.monotonic() - self.pwrkey_low_at
            if self.powered:  # only a long pulse switches it off
                if held >= 0.25:
                    self.powered = self.stuck = self.data_mode = False
            elif held >= 0.05:
                self.boot_at = time.monotonic() + 0.3
                threading.Timer(0.3, self.boot).start()

    def boot(self):
        self.powered = True
        self.send('\r\nRDY\r\n')

    def client_baud(self):
        speed = termios.tcgetattr(self.slave)[4]
        return {getattr(termios, f'B{b}'): b for b in (9600, 115200, 460800, 921600)}.get(speed)

    def send(self, s):
        os.write(self.master, s.encode() if isinstance(s, str) else s)

    def loop(self):
        buf, last = b'', 0.0
        while not self.stop:
            if not select.select([self.master], [], [], 0.05)[0]:
                continue
            try:
                got = os.read(self.master, 1024)
            except OSError:
                return
            quiet, last = time.monotonic() - last, time.monotonic()
            if self.data_mode:  # PPP: only +++ after a silence is for the modem
                if got == b'+++' and quiet >= 0.15 and self.powered and self.client_baud() == self.baud:
                    self.data_mode = False
                    self.send('\r\nOK\r\n')
                continue
            buf += got
            while b'\r' in buf:
                line, buf = buf.split(b'\r', 1)
                self.command(line.decode(errors='replace').strip())

    def command(self, cmd):
        if not self.powered or self.stuck or not cmd:
            return
        if self.client_baud() != self.baud:
            self.send(b'\xf0\x0f\xff')  # what a wrong speed looks like
            return
        self.log.append(cmd)
        if self.echo:
            self.send(cmd + '\r')
        out, ok = '', True
        if cmd == 'ATE0':
            self.echo = False
        elif cmd.startswith('AT+IPR='):
            self.send('\r\nOK\r\n')
            self.baud = int(cmd.split('=')[1])
            return
        elif cmd == 'AT+CPIN?':
            if self.sim == 'READY':
                out = '+CPIN: READY'
            else:
                out, ok = f'+CME ERROR: {self.sim}', None
        elif cmd.startswith('AT+CGDCONT='):
            self.apn = cmd.split(',')[2].strip('"')
        elif cmd == 'AT+CSQ':
            out = '+CSQ: 20,99'
        elif cmd in ('AT+CEREG?', 'AT+CREG?'):
            if cmd == 'AT+CEREG?':
                self.reg_polls += 1
            stat = 1 if self.reg_polls > self.register_after else 2
            out = f'{cmd[2:-1]}: 0,{stat}'
        elif cmd == 'AT+COPS?':
            out = '+COPS: 0,0,"Orange RO",7'
        if ok is None:
            self.send(f'\r\n{out}\r\n')
        else:
            self.send((f'\r\n{out}\r\n' if out else '') + '\r\nOK\r\n')


def run(fake, tmp_path, monkeypatch, *extra):
    monkeypatch.setattr(lte_modem, 'SCAN', (921600, 460800, 115200))
    monkeypatch.setattr(lte_modem.Gpio, 'set', lambda self, pin, *a: pin is not None and fake.gpio(pin, *a))
    status = str(tmp_path / 'lte.json')
    a = lte_modem.args(['--port', fake.path, '--status', status, '--poll-s', '0.05', '--register-s', '2',
                        '--boot-s', '1.5', '--pulse-s', '0.1', '--off-s', '0.3', '--guard-s', '0.2', *extra])
    rc = lte_modem.run(a, log=lambda s: None)
    fake.stop = True
    return rc, json.load(open(status))


def test_switches_baud_sets_apn_registers(tmp_path, monkeypatch):
    fake = FakeModem(baud=115200, register_after=2)
    rc, st = run(fake, tmp_path, monkeypatch, '--apn', 'net')
    assert rc == 0
    assert fake.baud == 921600 and 'AT+IPR=921600' in fake.log
    assert fake.apn == 'net' and not fake.echo
    assert 'AT+IFC=0,0' in fake.log and 'AT+CSCLK=0' in fake.log
    assert ('gpio', 27, 'op', 'dl') in fake.log
    assert not any(e[:2] == ('gpio', 17) for e in fake.log if isinstance(e, tuple))  # it was on: no pulse
    assert st['state'] == 'registered' and st['dbm'] == -73
    assert st['operator'] == 'Orange RO' and st['act'] == 'LTE'


def test_already_at_speed(tmp_path, monkeypatch):
    fake = FakeModem(baud=921600)
    rc, _ = run(fake, tmp_path, monkeypatch)
    assert rc == 0 and not any(c.startswith('AT+IPR') for c in fake.log if isinstance(c, str))
    assert fake.apn is None  # no --apn: left as the modem has it


def test_powers_up_with_pwrkey(tmp_path, monkeypatch):
    fake = FakeModem(powered=False)
    rc, st = run(fake, tmp_path, monkeypatch)
    assert rc == 0 and fake.powered
    assert ('gpio', 17, 'op', 'dl') in fake.log and ('gpio', 17, 'ip', 'pn') in fake.log


def test_leaves_data_mode(tmp_path, monkeypatch):
    fake = FakeModem(baud=921600, data_mode=True)  # the CM5 was reset with PPP up
    rc, _ = run(fake, tmp_path, monkeypatch)
    assert rc == 0 and not fake.data_mode
    assert not any(e[:2] == ('gpio', 17) for e in fake.log if isinstance(e, tuple))


def test_finds_another_speed(tmp_path, monkeypatch):
    fake = FakeModem(baud=921600)
    rc, _ = run(fake, tmp_path, monkeypatch, '--baud', '460800')  # LTE_BAUD lowered since the last run
    assert rc == 0 and fake.baud == 460800


def test_power_cycles_a_stuck_modem(tmp_path, monkeypatch):
    fake = FakeModem(stuck=True)
    rc, _ = run(fake, tmp_path, monkeypatch)
    assert rc == 0 and fake.powered and not fake.stuck


def test_silent_modem(tmp_path, monkeypatch):
    fake = FakeModem(powered=False)
    rc, st = run(fake, tmp_path, monkeypatch, '--pwrkey', 'none', '--boot-s', '0.5')
    assert rc == 1 and st['state'] == 'error' and 'no answer' in st['error']


def test_no_sim(tmp_path, monkeypatch):
    fake = FakeModem(sim='SIM not inserted')
    rc, st = run(fake, tmp_path, monkeypatch)
    assert rc == 1 and st['error'] == 'SIM: SIM not inserted'


def test_no_network(tmp_path, monkeypatch):
    fake = FakeModem(register_after=10 ** 6)
    rc, st = run(fake, tmp_path, monkeypatch)
    assert rc == 1 and st['error'].startswith('not registered') and st['dbm'] == -73


def test_replies():
    assert lte_modem.csq_dbm('\r\n+CSQ: 31,99\r\n\r\nOK\r\n') == -51
    assert lte_modem.csq_dbm('+CSQ: 99,99') is None
    assert lte_modem.registered('+CEREG: 0,5', '+CEREG:')
    assert not lte_modem.registered('+CEREG: 0,2', '+CEREG:')
    assert not lte_modem.registered('ERROR', '+CEREG:')
