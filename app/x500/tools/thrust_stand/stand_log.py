#!/usr/bin/env python3
"""Thrust stand console: logs the Arduino's serial stream to a file, driven by single keys.

    python3 stand_log.py --port /dev/ttyUSB0 --out ~/.../data/x500/2026-12-15/05_thrust/sweep_16v8_t1.csv
    [--shunt-mohm 15]   (v3.4 with an INA228: shows amps on the status line; 15 = the board's own shunt)

Keys (no Enter needed):
    SPACE  ESC  ENTER  x    stop now (1000 us)
    UP / w    DOWN / s      throttle +10 / -10 us      (manual mode)
    PGUP / W  PGDN / S      throttle +50 / -50 us
    z                       marker "tare" (motor stopped, nothing on the stand)
    m                       marker with your text, e.g. "500 g"
    l                       set the throttle limit (us)
    g / t                   start the sweep / the step test (asks y to confirm)
    r                       clear a kill (after releasing the kill button)
    :                       type a command: E (ESC calibration high, asks y), e (low), M1150, ...
    h  ?                    this help
    q                       stop and quit          Ctrl-C also stops and quits
While a test runs, ANY key stops it.

Every line sent carries a CRC-8 (thrust_stand/protocol.h); the stand treats a corrupted line as
a stop. A keep-alive goes out every 0.2 s: if it stops for 1 s (PC or cable gone), the stand stops
the motor by itself (#WATCHDOG). Needs thrust_stand.ino v2 or v3 (500000 baud); v3.4 adds the
INA228 columns (shunt and bus voltage), shown live on the status line. The bus voltage is the
ESC-input voltage (VBUS sense wire to the ESC's + input, SJ1 open; 0.1 % low through its 1 kOhm,
corrected in analyse_sweep.py). Set-up B (above 1800 us, the INA228 out of the current path): run
without --shunt-mohm and enter each Fluke reading with key m, e.g. "fluke 14.2 A @1900".

Opening the port resets the Arduino, which stops the ESC signal for ~2 s: open it before
the battery is connected. Without a terminal (stdin not a tty) it falls back to line mode:
one command per line, a bare Enter sends x.
"""
import argparse
import datetime
import os
import queue
import select
import sys
import threading
import time

try:
    import serial  # pyserial
except ImportError:
    sys.exit('pyserial missing: python3 -m pip install --user pyserial')

US_MIN, US_MAX = 1000, 2000
VSH_V_PER_COUNT = 312.5e-9      # INA228, ADCRANGE 0 (thrust_stand.ino v3.4)
VBUS_V_PER_COUNT = 195.3125e-6
FINE, COARSE = 10, 50
KEEPALIVE_S = 0.2


MARK_MAX = 29   # protocol.h: a marker payload "Z <text>" is at most 31 characters


def crc8(data: bytes) -> int:
    """CRC-8, poly 0x07, init 0: the same as crc8() in thrust_stand/protocol.h."""
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


def frame(payload: str) -> bytes:
    p = payload.encode('ascii')
    return p + b'*%02X\n' % crc8(p)


class StandState:
    """What the console knows about the stand, from the Arduino's lines and the keys sent."""

    def __init__(self):
        self.target_us = US_MIN   # manual throttle the console last asked for
        self.fw_us = US_MIN       # throttle the Arduino reports (D rows)
        self.limit_us = 1600      # the sketch's default
        self.test = None          # name of a running test
        self.killed = False
        self.hx = None
        self.hx_rate = 0.0
        self.rpm = 0
        self.a0 = self.a1 = None
        self.vsh = self.vbus = None   # INA228 raw counts (v3.4), None when absent
        self.shunt_mohm = None        # set from --shunt-mohm, for amps on the status line
        self._rate_ref = None     # (t_us, hx_seq) one second back

    def on_line(self, ln):
        """Updates the state from one line; returns the text to show for an event, else None."""
        if ln.startswith('D,'):
            p = ln.split(',')
            # v2: no pulses column; v3: D,t,cmd,seq,hx,rpm,pulses,a0,a1; v3.4: ...,a1,ina_vsh,ina_vbus
            if len(p) not in (8, 9, 11):
                return None
            ina = p[9:] if len(p) == 11 else []
            try:
                v = [int(x) for x in p[1:9 if ina else None]]
                ina = [int(x) if x else None for x in ina]
            except ValueError:
                return None
            t_us, cmd, seq, hx, rpm = v[:5]
            a0, a1 = v[-2:]
            self.fw_us, self.hx, self.rpm, self.a0, self.a1 = cmd, hx, rpm, a0, a1
            if ina:
                self.vsh, self.vbus = ina
            if self._rate_ref is None or t_us < self._rate_ref[0]:
                self._rate_ref = (t_us, seq)
            elif t_us - self._rate_ref[0] >= 1_000_000:
                self.hx_rate = (seq - self._rate_ref[1]) * 1e6 / (t_us - self._rate_ref[0])
                self._rate_ref = (t_us, seq)
            return None
        if not ln.startswith('#'):
            return None
        words = ln[1:].split()
        tag = words[0] if words else ''
        num = int(words[1]) if len(words) > 1 and words[1].isdigit() else None
        if tag == 'MANUAL' and num is not None:
            self.target_us = num
        elif tag == 'LIMIT' and num is not None:
            self.limit_us = num
            self.target_us = min(self.target_us, num)
        elif tag == 'BEGIN':
            self.test = words[1] if len(words) > 1 else 'test'
        elif tag in ('END', 'ABORT', 'STOP', 'RESET', 'REJECT', 'WATCHDOG'):
            self.test = None
            self.target_us = US_MIN
            if tag == 'RESET':
                self.killed = False
        elif tag == 'KILL':
            self.killed, self.test, self.target_us = True, None, US_MIN
        elif tag == 'ESCCAL':
            self.target_us = US_MAX if 'HIGH' in words else US_MIN
        return ln

    def status(self):
        mode = f'TEST {self.test}' if self.test else ('KILLED (r to clear)' if self.killed else 'manual')
        pct = (self.fw_us - US_MIN) / 10.0
        hx = '-' if self.hx is None else str(self.hx)
        s = (f'{mode:<20} cmd {self.fw_us} us ({pct:5.1f} %)  limit {self.limit_us}  '
             f'hx {hx:>9} ({self.hx_rate:4.1f}/s)  rpm {self.rpm:>6}')
        if self.vbus is not None and self.vsh is not None:
            mv = self.vsh * VSH_V_PER_COUNT * 1e3
            s += f'  Vesc {self.vbus * VBUS_V_PER_COUNT:6.3f} V'   # sense wire to the ESC + (2026-12-21)
            s += f'  {mv / self.shunt_mohm:6.2f} A' if self.shunt_mohm else f'  shunt {mv:7.3f} mV'
        else:
            s += f'  a0 {self.a0}  a1 {self.a1}'
        return s


def nudge(state, delta):
    """The manual command for a throttle nudge, clamped to [1000, limit]."""
    target = max(US_MIN, min(state.limit_us, state.target_us + delta))
    state.target_us = target   # optimistic: fast key repeats accumulate before the echo returns
    return f'M{target}'


def decode_keys(buf):
    """Splits raw terminal bytes into key names. Returns (keys, leftover bytes)."""
    seqs = {b'\x1b[A': 'UP', b'\x1b[B': 'DOWN', b'\x1b[C': 'RIGHT', b'\x1b[D': 'LEFT',
            b'\x1b[5~': 'PGUP', b'\x1b[6~': 'PGDN', b'\x1bOA': 'UP', b'\x1bOB': 'DOWN'}
    keys = []
    i = 0
    while i < len(buf):
        if buf[i:i + 1] == b'\x1b':
            tail = buf[i:]
            hit = next((s for s in seqs if tail.startswith(s)), None)
            if hit:
                keys.append(seqs[hit])
                i += len(hit)
            elif len(tail) > 1 and any(s.startswith(tail) for s in seqs):
                return keys, tail          # an escape sequence cut in two: finish it on the next read
            elif tail[1:2] in (b'[', b'O'):
                j = i + 2                  # unknown sequence (F-keys, ...): skip to its final byte
                while j < len(buf) and not (0x40 <= buf[j] <= 0x7e):
                    j += 1
                i = j + 1
                keys.append('UNKNOWN')
            else:
                keys.append('ESC')         # a lone Esc press
                i += 1
        else:
            ch = buf[i:i + 1].decode('latin-1')
            keys.append({' ': 'SPACE', '\r': 'ENTER', '\n': 'ENTER', '\x03': 'CTRL-C'}.get(ch, ch))
            i += 1
    return keys, b''


class Console:
    def __init__(self, ser, logf, out_path):
        self.ser, self.logf, self.out_path = ser, logf, out_path
        self.state = StandState()
        self.events = queue.Queue()
        self.lock = threading.Lock()      # state and the log file
        self.wlock = threading.Lock()     # serial writes (keys and keep-alive)
        self.stop = threading.Event()
        self.confirm = None               # 'S' or 'T' while waiting for y

    # ---- serial side
    def reader(self):
        while not self.stop.is_set():
            try:
                raw = self.ser.readline()
            except serial.SerialException as e:
                self.events.put(f'!! serial error: {e}')
                self.stop.set()
                return
            if not raw:
                continue
            ln = raw.decode('ascii', errors='replace').strip()
            with self.lock:
                self.logf.write(ln + '\n')
                ev = self.state.on_line(ln)
            if ev:
                self.events.put(ev)

    def send(self, cmd, log=True):
        if log:
            with self.lock:
                self.logf.write(f'# host_cmd {time.time():.3f} {cmd}\n')
        with self.wlock:
            self.ser.write(frame(cmd))

    def keepalive(self):
        while not self.stop.wait(KEEPALIVE_S):
            try:
                self.send('K', log=False)
            except (serial.SerialException, OSError) as e:
                self.events.put(f'!! serial error: {e}')
                self.stop.set()

    # ---- screen
    def show(self, text):
        sys.stdout.write('\r\033[K' + text + '\n')

    def redraw(self):
        with self.lock:
            st = self.state.status()
        sys.stdout.write('\r\033[K' + st)
        sys.stdout.flush()

    def flush_events(self):
        while True:
            try:
                self.show(self.events.get_nowait())
            except queue.Empty:
                return

    # ---- keys
    def handle(self, key, prompt):
        st = self.state
        if self.confirm:
            which, self.confirm = self.confirm, None
            if key in ('y', 'Y'):
                self.send(which)
            else:
                self.show('cancelled')
            return True
        if st.test:   # any key stops a running test
            self.send('x')
            self.show('-> stop (key during test)')
            return True
        if key in ('SPACE', 'ESC', 'ENTER', 'x', 'X'):
            self.send('x')
        elif key in ('UP', 'w'):
            self.send(nudge(st, +FINE))
        elif key in ('DOWN', 's'):
            self.send(nudge(st, -FINE))
        elif key in ('PGUP', 'W'):
            self.send(nudge(st, +COARSE))
        elif key in ('PGDN', 'S'):
            self.send(nudge(st, -COARSE))
        elif key == 'z':
            self.send('Z tare')
        elif key == 'm':
            text = prompt(f'marker text, at most {MARK_MAX} characters (e.g. fluke 2.05 A psu 2.05 A @1400): ')
            if len(text) > MARK_MAX:
                # the stand rejects a longer marker as a bad line, and a bad line stops the motor
                # (cal_ina_04: "fluke 0.133 A psu 0.133 A @1100", 31 characters, #REJECT 4 -> stop)
                self.show(f'marker NOT sent: {len(text)} characters, at most {MARK_MAX}. Shorten it (2 decimals).')
            elif text:
                self.send('Z ' + text)
        elif key == 'l':
            text = prompt(f'limit in us (now {st.limit_us}, 1000-2000): ')
            if text.isdigit():
                self.send('L' + text)
        elif key in ('g', 't'):
            which = 'S' if key == 'g' else 'T'
            name = 'sweep (3 s per level up to the limit, 3 s stopped between levels)' if key == 'g' else 'step test 30 % <-> 60 %'
            self.show(f'start the {name}, limit {st.limit_us} us? y = start, any other key = cancel')
            self.confirm = which
        elif key == 'r':
            self.send('R')
        elif key == ':':
            text = prompt('command: ')
            if text in ('E', 'ESCCAL_HIGH'):
                self.show('ESC calibration HIGH = 2000 us, above any limit. PROPS OFF? y = send, any other key = cancel')
                self.confirm = 'ESCCAL_HIGH'
            elif text in ('e', 'ESCCAL_LOW'):
                self.send('ESCCAL_LOW')
            elif text:
                self.send(text)
        elif key in ('h', '?'):
            for ln in __doc__.split('Keys (no Enter needed):')[1].split('Opening the port')[0].rstrip().splitlines():
                self.show(ln)
        elif key in ('q', 'Q', 'CTRL-C'):
            return False
        return True


def run_keys(con):
    import termios
    import tty
    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)

    def prompt(text):
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        try:
            sys.stdout.write('\r\033[K')
            return input(text).strip()
        except EOFError:
            return ''
        finally:
            tty.setcbreak(fd)

    tty.setcbreak(fd)
    pending = b''
    try:
        con.show('keys: arrows/w/s throttle, SPACE stop, g sweep, t steps, z tare, m marker, '
                 'l limit, : command, h help, q quit')
        last_draw = 0.0
        while not con.stop.is_set():
            r, _, _ = select.select([fd], [], [], 0.05)
            if r:
                pending += os.read(fd, 64)
                if pending.endswith(b'\x1b') or pending[-2:] in (b'\x1b[', b'\x1bO'):
                    r2, _, _ = select.select([fd], [], [], 0.03)   # rest of an escape sequence
                    if r2:
                        pending += os.read(fd, 64)
                keys, pending = decode_keys(pending)
                for k in keys:
                    if not con.handle(k, prompt):
                        return
            con.flush_events()
            if time.monotonic() - last_draw > 0.1:
                con.redraw()
                last_draw = time.monotonic()
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)


def run_lines(con):
    while not con.stop.is_set():
        line = sys.stdin.readline()
        if not line:
            return
        text = line.strip() or 'x'
        con.send({'E': 'ESCCAL_HIGH', 'e': 'ESCCAL_LOW'}.get(text, text))
        time.sleep(0.05)
        con.flush_events()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default='/dev/ttyUSB0')
    ap.add_argument('--baud', type=int, default=500000)
    ap.add_argument('--out', required=True, help='output file (raw lines: D,... rows and # events)')
    ap.add_argument('--shunt-mohm', type=float, help='INA228 shunt in milliohm, for amps on the status line only '
                    '(the log keeps raw counts)')
    a = ap.parse_args()
    out = os.path.expanduser(a.out)
    if os.path.exists(out):
        sys.exit(f'{out} exists; choose a new name (trials are never overwritten)')
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)

    ser = serial.Serial(a.port, a.baud, timeout=0.2)
    with open(out, 'w') as f:
        f.write(f'# host_start {datetime.datetime.now().isoformat(timespec="seconds")} port {a.port}\n')
        con = Console(ser, f, out)
        con.state.shunt_mohm = a.shunt_mohm
        if a.shunt_mohm:
            f.write(f'# host_shunt_mohm {a.shunt_mohm}\n')
        t = threading.Thread(target=con.reader, daemon=True)
        t.start()
        threading.Thread(target=con.keepalive, daemon=True).start()
        try:
            if sys.stdin.isatty():
                run_keys(con)
            else:
                run_lines(con)
        except KeyboardInterrupt:
            pass
        finally:
            try:
                con.send('x')
                time.sleep(0.3)
            finally:
                con.stop.set()
                t.join(timeout=1.0)
                ser.close()
                con.flush_events()
                sys.stdout.write(f'\r\033[K\nstopped; log in {out}\n')


if __name__ == '__main__':
    main()
