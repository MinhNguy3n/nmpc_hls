"""End-to-end test of stand_log.py: keys typed on a pty, a fake stand on another pty that parses with
the firmware's own protocol.h (compiled to a shared library). Needs pyserial and g++.
    python3 test_stand_log.py
"""
import ctypes, os, pty, re, select, subprocess, sys, tempfile, threading, time, tty
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import stand_log as S

tmp = tempfile.mkdtemp()
lib = os.path.join(tmp, 'protocol.so')
subprocess.check_call(['g++', '-O2', '-shared', '-fPIC', '-o', lib, os.path.join(HERE, 'protocol_shim.cpp')])
P = ctypes.CDLL(lib)
TYPES = ['STOP', 'SWEEP', 'STEPS', 'RESET', 'KEEPALIVE', 'ESCCAL_HIGH', 'ESCCAL_LOW', 'MANUAL', 'LIMIT', 'MARK']

def parse(line):
    t, v = ctypes.c_int(), ctypes.c_int()
    e = P.parse_line(line.encode('latin-1'), ctypes.byref(t), ctypes.byref(v))
    return (e, TYPES[t.value] if e == 0 else None, v.value)

# ---- pure parts
assert S.frame('M1200') == b'M1200*DD\n'
for txt in ('x', 'K', 'M1200', 'L2000', 'ESCCAL_HIGH', 'Z 500 g'):
    assert parse(S.frame(txt).decode().strip())[0] == 0, txt
assert parse('E*' + '%02X' % S.crc8(b'E'))[0] != 0
assert S.decode_keys(b'\x1b[A\x1b[Bw \x1b')[0] == ['UP', 'DOWN', 'w', 'SPACE', 'ESC']
assert S.decode_keys(b'x\x1b[') == (['x'], b'\x1b[')
st = S.StandState(); assert S.nudge(st, 10) == 'M1010'
st.on_line('D,1000000,1100,5,-137000,4500,77,10,20'); assert (st.fw_us, st.hx, st.rpm, st.a0, st.a1) == (1100, -137000, 4500, 10, 20)
st.on_line('D,2000000,1200,6,-136000,5000,11,21'); assert (st.fw_us, st.rpm, st.a1) == (1200, 5000, 21)   # v2 rows
st.on_line('D,3000000,1500,7,-130000,6000,99,21,22,48000,81920')                                         # v3.4 rows
assert (st.fw_us, st.rpm, st.a1, st.vsh, st.vbus) == (1500, 6000, 22, 48000, 81920)
assert 'Vesc 16.000 V' in st.status() and 'shunt  15.000 mV' in st.status()
st.shunt_mohm = 15; assert '1.00 A' in st.status()
st.on_line('D,3005000,1500,7,-130000,6000,99,21,22,,'); assert (st.vsh, st.vbus) == (None, None)        # failed INA read
assert 'a0 21' in st.status()
st.on_line('#REJECT 3 -> stop'); assert st.target_us == 1000
st.on_line('#REJECT 2 -> stop len=7 hex=4D313132302A44'); assert st.target_us == 1000
st.on_line('#BEGIN sweep limit_us=1600'); st.on_line('#WATCHDOG no valid line'); assert st.test is None
print('pure parts ok')

# ---- fake stand
m_ser, s_ser = pty.openpty(); tty.setraw(m_ser); tty.setraw(s_ser)
port = os.ttyname(s_ser)
got = []          # (type, value) of accepted non-keepalive lines
nkeep = [0]; nrej = [0]
fw = {'us': 1000, 'lim': 1600, 'test': False}
def fake():
    buf = b''; t0 = time.monotonic(); nxt = 0
    while True:
        r, _, _ = select.select([m_ser], [], [], 0.02)
        out = []
        if r:
            try: buf += os.read(m_ser, 512)
            except OSError: return
            while b'\n' in buf:
                ln, buf = buf.split(b'\n', 1)
                e, typ, val = parse(ln.decode('latin-1'))
                if e:
                    nrej[0] += 1; fw['us'] = 1000; fw['test'] = False; out.append(f'#REJECT {e} -> stop'); continue
                if typ == 'KEEPALIVE':
                    nkeep[0] += 1; continue
                got.append((typ, val))
                if fw['test']:
                    fw['test'] = False; fw['us'] = 1000; out.append('#ABORT sweep command'); continue
                if typ == 'MANUAL':
                    fw['us'] = min(fw['lim'], val); out.append(f"#MANUAL {fw['us']}")
                elif typ == 'LIMIT':
                    fw['lim'] = val; fw['us'] = min(fw['us'], val); out.append(f"#LIMIT {val}")
                elif typ == 'SWEEP':
                    fw['test'] = True; out += [f"#BEGIN sweep limit_us={fw['lim']}", '#STEP 1000']
                elif typ == 'MARK':
                    out.append('#MARK ' + str(val))
                elif typ == 'ESCCAL_HIGH':
                    fw['us'] = 2000; out.append('#ESCCAL HIGH 2000 us')
                elif typ == 'ESCCAL_LOW':
                    fw['us'] = 1000; out.append('#ESCCAL LOW 1000 us')
                else:
                    fw['us'] = 1000; out.append('#STOP')
        now = time.monotonic()
        if now - t0 > nxt:
            nxt += 0.02
            out.append(f"D,{int((now - t0) * 1e6)},{fw['us']},{int((now - t0) * 10)},12345,0,{int((now - t0) * 150)},1,2")
        if out:
            try: os.write(m_ser, ('\n'.join(out) + '\n').encode())
            except OSError: return
threading.Thread(target=fake, daemon=True).start()

log = os.path.join(tmp, 'run.csv')
pid, mfd = pty.fork()
if pid == 0:
    os.execv(sys.executable, [sys.executable, os.path.join(os.path.dirname(HERE), 'stand_log.py'), '--port', port, '--out', log])
screen = b''
def pump(t):
    global screen
    end = time.monotonic() + t
    while time.monotonic() < end:
        r, _, _ = select.select([mfd], [], [], 0.05)
        if r:
            try: screen += os.read(mfd, 4096)
            except OSError: return
def key(b, wait=0.25): os.write(mfd, b); pump(wait)

t_start = time.monotonic()
pump(1.0)
key(b'\x1b[A'); key(b'\x1b[5~'); key(b'\x1b[B')          # 1010, 1060, 1050
key(b' ')                                                  # stop
key(b':', 0.3); key(b'E\n', 0.3); key(b'n')                # calibration high: cancelled
key(b':', 0.3); key(b'E\n', 0.3); key(b'y', 0.3)           # calibration high: sent
key(b':', 0.3); key(b'e\n', 0.3)                           # calibration low
key(b'l', 0.3); key(b'1700\n', 0.3)
key(b'g'); key(b'y', 0.4); key(b'k', 0.4)                  # sweep, then a key stops it
key(b'z'); key(b'm', 0.3); key(b'500 g\n', 0.3)
key(b'q', 1.5)
os.waitpid(pid, 0)
dur = time.monotonic() - t_start
print('accepted:', got)
assert got == [('MANUAL', 1010), ('MANUAL', 1060), ('MANUAL', 1050), ('STOP', 0), ('ESCCAL_HIGH', 0),
               ('ESCCAL_LOW', 0), ('LIMIT', 1700), ('SWEEP', 0), ('STOP', 0), ('MARK', 0), ('MARK', 0), ('STOP', 0)], got
assert nrej[0] == 0, nrej
assert nkeep[0] >= 0.7 * dur / S.KEEPALIVE_S, (nkeep[0], dur)
txt = open(log).read()
assert '#ABORT sweep' in txt and '# host_cmd' in txt and 'host_cmd' in txt and ' K\n' not in txt
plain = re.sub(rb'\x1b\[[0-9;]*[A-Za-z]', b'', screen).decode(errors='replace')
assert 'cancelled' in plain and 'PROPS OFF?' in plain and 'stopped; log in' in plain
print(f'end to end ok: {len(got)} commands, {nkeep[0]} keep-alives in {dur:.1f} s, 0 rejected')
