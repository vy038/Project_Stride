#!/usr/bin/env python3
"""Stride v1 motor bench run. Prompts you through each test, saves logs here, prints the numbers.

    cd ~/Projects/Project_Stride/firmware && python3 bench_logs/run_bench.py [steps]

steps (default: all, in this order): base grav after timeout sda
Before starting: supply current limit 0.5 A, leg supported by hand, can0 up at 500k.
"""
import os, re, struct, subprocess, sys, threading, time
import can, serial

D = os.path.dirname(os.path.abspath(__file__))
OCD = os.path.expanduser('~/.platformio/packages/tool-openocd')
SUMMARY = os.path.join(D, 'summary.txt')


class Ser:  # background reader: every line timestamped to a file and kept in memory
    def __init__(s):
        s.p = serial.Serial('/dev/ttyACM0', 115200, timeout=0.2)
        s.lines, s.f = [], open(os.path.join(D, 'run_serial.log'), 'a')
        threading.Thread(target=s._run, daemon=True).start()

    def _run(s):
        while True:
            l = s.p.readline().decode(errors='replace').rstrip()
            if l:
                s.lines.append(l)
                s.f.write(f'{time.time():.3f} {l}\n'); s.f.flush()

    def mark(s): return len(s.lines)
    def since(s, i): return s.lines[i:]

    def wait(s, pat, i, timeout, show=None):
        end, last = time.time() + timeout, 0
        while time.time() < end:
            for l in s.lines[i:]:
                if re.search(pat, l): return l
            if show and time.time() - last > 1:  # live angle so you know where to hold the leg
                a = [l for l in s.lines[i:] if l.startswith('angle')]
                if a: print('   ', a[-1]); last = time.time()
            time.sleep(0.05)
        return None


def flash(flags=''):
    print(f'  flashing {flags or "default build"} ...')
    r = subprocess.run(['pio', 'run', '-e', 'nucleo_f401re', '-t', 'upload'], cwd=os.path.dirname(D),
                       env={**os.environ, 'PLATFORMIO_BUILD_FLAGS': flags}, capture_output=True, text=True)
    if r.returncode: sys.exit(r.stdout[-2000:] + r.stderr[-2000:])


def reset():
    subprocess.run([OCD + '/bin/openocd', '-s', OCD + '/openocd/scripts', '-f', 'board/st_nucleo_f4.cfg',
                    '-c', 'init; reset run; shutdown'], capture_output=True)


def ask(msg):
    if input(f'\n>>> {msg}\n    Enter to go, q to skip: ').strip().lower() == 'q': raise KeyboardInterrupt


def note(line):
    print('  ==', line)
    with open(SUMMARY, 'a') as f: f.write(line + '\n')


def cycles(lines, tag):
    isr = [int(x) for l in lines for x in re.findall(r'isr cycles: \d+-(\d+)', l)]
    pv = [int(x) for l in lines for x in re.findall(r'pendsv: .* max (\d+) cyc', l)]
    if isr: note(f'{tag}: tick worst {max(isr)} of 16800 cyc, PendSV worst {max(pv)} of 168000 cyc')


def hunting(lines, tag):
    # 10 Hz prints: 'angle A mrad  target T ...'. p2p of angle over the last 1 s of every 2 s hold
    pts = [(int(a), int(t), int(s)) for l in lines
           for a, t, s in re.findall(r'^angle (-?\d+) mrad\s+target (-?\d+) .* state (\d+)', l)]
    holds, cur = [], []
    for a, t, s in pts:
        if s != 2: cur = []; continue
        if cur and t != cur[-1][1]: holds.append(cur); cur = []
        cur.append((a, t))
    p2p = sorted(max(a for a, _ in h[-10:]) - min(a for a, _ in h[-10:]) for h in holds if len(h) >= 15)
    err = sorted(abs(sum(a - t for a, t in h[-10:]) / 10) for h in holds if len(h) >= 15)
    if p2p:
        note(f'{tag}: hold p2p over {len(p2p)} holds: median {p2p[len(p2p)//2]} mrad, worst {p2p[-1]} mrad '
             f'(10 Hz samples, so a lower bound); settled |error| median {err[len(err)//2]:.0f} mrad')
    # 500 Hz recorder: target = angle + vel_sp / 20 (the angle P gain), unclamped for 0.15 rad steps
    i = next((k for k, l in enumerate(lines) if l.startswith('rec: t_ms')), None)
    if i is None: return
    rows = []
    for l in lines[i + 1:]:
        if l.startswith('rec: end'): break
        v = l.split(',')
        if len(v) == 5: rows.append((int(v[0]), int(v[1]), round((int(v[1]) + int(v[2]) / 20) / 50) * 50))
    segs, cur = [], []
    for r in rows:
        if cur and r[2] != cur[-1][2]: segs.append(cur); cur = []
        cur.append(r)
    segs.append(cur)
    for s in segs:
        if s[-1][0] - s[0][0] >= 1500:
            last = [a for t, a, _ in s if t >= s[-1][0] - 1000]
            note(f'{tag}: 500 Hz recorder, hold at {s[0][2]} mrad: p2p {max(last) - min(last)} mrad over the last 1 s')


def joint_run(ser, tag, flags):
    ask(f'[{tag}] JOINT_TEST=2: enables ~3 s after boot, calibrates (knee moves up to ~40 deg), then steps '
        '+-0.15 rad every 2 s for 60 s, then disables (catch it). Hold the leg near zero until it takes over, '
        'then keep a hand under it. CAN load runs alongside.')
    i = ser.mark()
    load = subprocess.Popen(['cangen', 'can0', '-I', '7FF', '-L', '8', '-g', '2'])
    try:
        flash(f'-DJOINT_TEST=2 {flags}')
        end = ser.wait(r'60 s up, disabled|FAULT', i, 120, show=True)
    finally:
        load.terminate()
    lines = ser.since(i)
    if not end or 'FAULT' in end: note(f'{tag}: did not finish cleanly: {end}')
    cycles(lines, tag)
    hunting(lines, tag)


def step_grav(ser):
    ask('[grav] JOINT_TEST=3: holds -0.4..0.4..-0.4 rad, 3 s each (~1 min), then disables (catch it). '
        'Hold the leg near zero until it takes over, then hands off but ready.')
    i = ser.mark()
    flash('-DJOINT_TEST=3')
    if not ser.wait(r'grav: done|FAULT', i, 150, show=True):
        note('gravity sweep never finished')
        return
    log = os.path.join(D, 'grav_sweep.txt')
    # drop holds where the PI was pinned at its 2 V clamp: the leg didn't reach the angle (a stop)
    open(log, 'w').write('\n'.join(l for l in ser.since(i) if not re.match(r'grav: -?\d+,-?(19[5-9]\d|2000)$', l)))
    out = subprocess.run([sys.executable, os.path.join(D, '../../pc/fit_gravity.py'), log],
                         capture_output=True, text=True).stdout
    print(out)
    vals = re.findall(r'GRAV_(?:K|PHI)\s+(-?[\d.]+)f', out)
    if len(vals) != 2:
        note(f'gravity fit failed ({len(re.findall("grav:", open(log).read()))} points), skipping after-fit run')
        return
    k, phi = (float(x) for x in vals)
    if abs(k) > 2.0:
        note(f'GRAV_K {k} V looks wrong (> 2 V), not using it')
        return
    open(os.path.join(D, 'grav.txt'), 'w').write(f'{k} {phi}\n')
    note(f'gravity fit: GRAV_K {k:.3f} V, GRAV_PHI {phi:.3f} rad; {out.strip().splitlines()[-1]}')


def step_timeout(ser, trials=3):
    flash()
    bus = can.Bus(interface='socketcan', channel='can0')
    send = lambda i, d=b'': bus.send(can.Message(arbitration_id=i, data=d, is_extended_id=False))
    try:
        for n in range(1, trials + 1):
            ask(f'[timeout {n}/{trials}] Hold the leg near zero. It enables over CAN and holds, then the PC goes '
                'quiet and it should let go after ~0.5 s. Catch it.')
            st, nxt_hb, nxt_en, t_closed = None, 0, 0, None
            while t_closed is None or time.time() - t_closed < 2:  # heartbeat until 2 s of holding
                now = time.time()
                if now >= nxt_hb: send(0x020); nxt_hb = now + 0.1
                # resend ENABLE only from IDLE/FAULT: mid-calibration it would restart the calibration
                if now >= nxt_en and (st is None or st[0] in (0, 6)): send(0x022); nxt_en = now + 1
                m = bus.recv(0.02)
                if m and m.arbitration_id == 0x030 and m.dlc == 8:
                    st = m.data
                    if st[0] == 2 and t_closed is None: t_closed = now
                    if st[0] == 0 and st[3]: print(f'    refused (err {struct.unpack("b", st[3:4])[0]}): move it nearer zero')
            t0, before, after = time.time(), None, None
            while time.time() - t0 < 3 and after is None:  # silence: watch STATUS
                m = bus.recv(0.05)
                if m and m.arbitration_id == 0x030 and m.dlc == 8:
                    age = struct.unpack_from('<H', m.data, 6)[0]
                    if m.data[0] == 2: before = age
                    elif m.data[1] & 0x04: after = (age, time.time() - t0)
            if after:
                note(f'host timeout {n}: still driving at {before} ms of silence, off with HOST_TIMEOUT by {after[0]} ms '
                     f'(PC saw it {after[1]*1000:.0f} ms after its last frame)')
            else:
                note(f'host timeout {n}: no HOST_TIMEOUT within 3 s (last driving STATUS at {before} ms)')
    finally:
        bus.shutdown()


def step_sda(ser, total=20):
    flash('-DJOINT_TEST=1')
    ok = 0
    for n in range(1, total + 1):
        print(f'\n[sda {n}/{total}] resetting. Hold the leg near zero until it holds...')
        i = ser.mark(); reset()
        if not ser.wait(r'^angle .* state 2 ', i, 30, show=True):
            note(f'sda {n}: never reached closed loop'); continue
        ask('Holding. Within a minute: unplug SDA (the leg drops, catch it), plug it back in, then press Enter.')
        time.sleep(3)
        lines = ser.since(i)
        fault = next((l for l in lines if 'FAULT 0x' in l), None)
        fails = [int(x) for l in lines[-60:] for x in re.findall(r'fails (\d+)', l)]
        recovered = len(fails) >= 2 and fails[-1] == fails[-2]  # reads succeed again once SDA is back
        rebooted = sum('hello' in l for l in lines) > 1          # a watchdog reset would print hello again
        good = fault is not None and '0x01' in fault and recovered and not rebooted
        ok += good
        note(f'sda {n}: {"PASS" if good else "FAIL"}  fault={fault}  encoder recovered={recovered}  rebooted={rebooted}')
    note(f'SDA unplug: {ok} of {total} passed (fault 0x01, driver off, bus recovered, no hang/reset)')


def main():
    steps = sys.argv[1:] or ['base', 'grav', 'after', 'timeout', 'sda']
    ser = Ser()
    with open(SUMMARY, 'a') as f: f.write(f'\n# run {time.strftime("%Y-%m-%d %H:%M")}: {" ".join(steps)}\n')
    try:
        for s in steps:
            try:
                if s == 'base': joint_run(ser, 'before gravity ff', '')
                elif s == 'grav': step_grav(ser)
                elif s == 'after':
                    if not os.path.exists(os.path.join(D, 'grav.txt')): continue
                    k, phi = open(os.path.join(D, 'grav.txt')).read().split()
                    joint_run(ser, 'after gravity ff', f'-DGRAV_K={k}f -DGRAV_PHI={phi}f')
                elif s == 'timeout': step_timeout(ser)
                elif s == 'sda': step_sda(ser)
            except KeyboardInterrupt:
                print(f'\n  skipped {s}')
    finally:
        flash()  # back to the default build: the joint tests re-enable themselves after a reset
        print(f'\nAll numbers: {SUMMARY}')


if __name__ == '__main__':
    main()
