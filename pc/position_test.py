#!/usr/bin/env python3
"""Position-accuracy test over CAN: enable, hold a list of targets out to +-0.45 rad (travel limit is 0.5), approaching
each from both sides so stiction shows, then finish with two triangle sweeps (slow, then fast). Saves a plot + CSV.

    python3 pc/position_test.py [--tag old] [--hold 3] [--channel can0]

Flash a normal (non-test) build first. The leg calibrates on ENABLE (swings up to ~40 deg), so support it near 0.
Keep a hand near it: a fault drops the leg. Feedback is the leg's 50 Hz FEEDBACK frame, so times are good to ~20 ms and
angle to the encoder's 1.5 mrad. Results: stdout + bench_logs/tune/position_<tag>.png/.csv
"""
import argparse, os, struct, sys, threading, time
import can
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from can_host import CMD, MSG_STATUS, MSG_FEEDBACK, NODES, make_id, FAULTS

HOLDS = [0.3, 0.45, 0.3, 0.0, -0.15, -0.27, -0.15, 0.0]  # rad, each reached from both sides. the leg stops at about -0.29
HI, LO = 0.4, -0.27                                    # sweep limits, rad
SWEEPS = [("slow", 0.08), ("fast", 0.4)]               # triangle 0 -> HI -> LO -> 0 at this speed, rad/s
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "firmware", "bench_logs", "tune")


class Abort(Exception): pass


def triangle(t, v):
    """target at time t for 0 -> HI -> LO -> 0 at speed v. returns None when done."""
    t1 = HI / v; t2 = t1 + (HI - LO) / v; t3 = t2 - LO / v
    if t < t1: return v * t
    if t < t2: return HI - v * (t - t1)
    if t < t3: return LO + v * (t - t2)
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default="run"); ap.add_argument("--hold", type=float, default=3.0)
    ap.add_argument("--holds", type=float, nargs="+", default=HOLDS, help="targets in rad, instead of the staircase")
    ap.add_argument("--no-sweep", action="store_true")
    ap.add_argument("--channel", default="can0"); ap.add_argument("--node", default="knee", choices=NODES)
    a = ap.parse_args(); node = NODES[a.node]
    bus = can.Bus(interface="socketcan", channel=a.channel)
    fb, state, faults, tgt, stat = [], [0], [0], [0.0], []
    run = [True]

    def send(cmd, payload=b""):
        bus.send(can.Message(arbitration_id=make_id(node, cmd), data=payload, is_extended_id=False))

    def fault_names(): return [n for i, n in enumerate(FAULTS) if faults[0] >> i & 1]

    def rx():
        while run[0]:
            m = bus.recv(0.1)
            if m is None or m.is_extended_id or m.arbitration_id >> 5 != node: continue
            c = m.arbitration_id & 0x1F
            if c == MSG_FEEDBACK and len(m.data) == 8:
                ang, vel = struct.unpack("<ff", bytes(m.data)); fb.append((time.time(), ang, vel, tgt[0]))
            elif c == MSG_STATUS and len(m.data) == 8:
                state[0], faults[0] = m.data[0], m.data[1]
                stat.append((round(time.time() % 1000, 2), m.data[0], m.data[1], m.data[3] - 256 * (m.data[3] > 127),
                             struct.unpack_from("<HH", m.data, 4)))

    last_hb = [0.0]

    def tick(T):
        """set the target and keep the heartbeat alive (the leg times out at 500 ms). call at least every 100 ms."""
        tgt[0] = T
        if state[0] != 2: raise Abort(f"left closed loop at target {T:+.3f}: state {state[0]} faults {fault_names()}")
        send(CMD["set_target"], struct.pack("<f", T))  # resent every pass: CAN can drop a frame
        if time.time() - last_hb[0] > 0.08: send(CMD["heartbeat"]); last_hb[0] = time.time()

    threading.Thread(target=rx, daemon=True).start()
    holds, sweeps, aborted = [], [], None  # (target, t0, t1) / (name, t0, t1)
    try:
        send(CMD["heartbeat"]); time.sleep(0.3)
        send(CMD["enable"]); print("enabling (calibrates first)...", flush=True)
        t_end = time.time() + 20
        while state[0] != 2:  # CLOSED_PID
            send(CMD["heartbeat"])
            if state[0] == 6 or time.time() > t_end:
                sys.exit(f"never reached closed loop: state {state[0]}, faults {fault_names()}")
            time.sleep(0.1)
        for _ in range(5): send(CMD["heartbeat"]); time.sleep(0.1)
        for T in a.holds:
            t0 = time.time(); holds.append([T, t0, 0])
            while time.time() - t0 < a.hold: tick(T); time.sleep(0.02)
            holds[-1][2] = time.time()
            print(f"  hold {T:+.2f} done", flush=True)
        for name, v in [] if a.no_sweep else SWEEPS:
            t0 = time.time(); sweeps.append([name, t0, 0])
            while (T := triangle(time.time() - t0, v)) is not None: tick(T); time.sleep(0.02)
            sweeps[-1][2] = time.time()
            print(f"  {name} sweep done", flush=True)
            for _ in range(75): tick(0.0); time.sleep(0.02)  # 1.5 s back at 0 between sweeps
    except Abort as e:  # keep the data: it is still worth scoring
        aborted = str(e); print("ABORTED:", aborted)
    finally:
        run[0] = False
        for _ in range(3):
            try: send(CMD["disable"])
            except Exception: pass
            time.sleep(0.05)
        bus.shutdown()

    now = time.time()
    for seg in holds + sweeps:
        if seg[2] == 0: seg[2] = now
    d = np.array(fb); os.makedirs(OUT, exist_ok=True)
    junk = ~np.isfinite(d[:, 1]) | (np.abs(d[:, 1]) > 1.0)  # a corrupted FEEDBACK frame decodes to a huge float
    print(f"corrupt feedback frames dropped from the stats: {junk.sum()} of {len(d)}")
    d = d[~junk]
    # a bit flip can also give a plausible angle (sign bit: -228 -> +228). single-frame spikes are dropped the same way
    spike = np.zeros(len(d), bool)
    spike[1:-1] = (np.abs(d[1:-1, 1] - d[:-2, 1]) > 0.1) & (np.abs(d[1:-1, 1] - d[2:, 1]) > 0.1) & (np.abs(d[:-2, 1] - d[2:, 1]) < 0.05)
    print(f"single-frame spikes dropped: {spike.sum()}")
    d = d[~spike]
    np.savetxt(os.path.join(OUT, f"position_{a.tag}_status.csv"), [(x[0], x[1], x[2], x[4][0]) for x in stat], delimiter=",",
               header="t(mod 1000),state,faults,i2c_err_total", fmt="%.2f")
    np.savetxt(os.path.join(OUT, f"position_{a.tag}.csv"), d, delimiter=",", header="t,angle,vel,target", fmt="%.5f")
    print(f"\n{a.tag}: {len(d)} feedback frames\n target   settled err   p2p(last 1s)   settle to +-5 mrad   overshoot  (mrad)")
    errs, prev = [], 0.0
    for T, t0, t1 in holds:
        w = d[(d[:, 0] >= t0) & (d[:, 0] < t1)]
        last = w[w[:, 0] >= t1 - 1.0, 1] * 1000
        e = (np.mean(last) - T * 1000) if len(last) else float("nan")
        out = np.where(np.abs(w[:, 1] * 1000 - T * 1000) > 5)[0]
        settle = (w[out[-1] + 1, 0] - t0) * 1000 if len(out) and out[-1] + 1 < len(w) else (0 if not len(out) else float("nan"))
        over = max(np.sign(T - prev) * (w[:, 1] * 1000 - T * 1000)) if len(w) and T != prev else 0.0
        print(f" {T * 1000:+6.0f}   {e:+8.1f}   {np.ptp(last) if len(last) else float('nan'):10.1f}   {settle:14.0f} ms   {max(over, 0):8.1f}")
        errs.append(e); prev = T
    print(f"\n holds: mean |settled error| {np.nanmean(np.abs(errs)):.1f} mrad, worst {np.nanmax(np.abs(errs)):.1f} mrad")
    for name, t0, t1 in sweeps:
        w = d[(d[:, 0] >= t0) & (d[:, 0] < t1)]
        err = (w[:, 1] - w[:, 3]) * 1000
        print(f" {name} sweep: tracking error rms {np.sqrt(np.mean(err ** 2)):.1f} mrad, worst {np.max(np.abs(err)):.1f} mrad")

    try:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2, 1, figsize=(13, 7), sharex=True)
        z = holds[0][1]; t = d[:, 0] - z
        ax[0].plot(t, d[:, 1] * 1000, label="angle"); ax[0].plot(t, d[:, 3] * 1000, "r--", lw=1, label="target")
        for n, t0, t1 in sweeps:
            ax[0].axvspan(t0 - z, t1 - z, color="0.92", zorder=0); ax[0].text(t0 - z + 1, 470, n + " sweep")
        ax[0].set_ylabel("mrad"); ax[0].legend(loc="lower left"); ax[0].set_title(f"knee position test: {a.tag}")
        ax[1].plot(t, (d[:, 1] - d[:, 3]) * 1000); ax[1].axhline(0, c="k", lw=.5); ax[1].set_ylim(-40, 40)
        ax[1].set_ylabel("error, mrad"); ax[1].set_xlabel("s")
        fig.tight_layout(); fig.savefig(os.path.join(OUT, f"position_{a.tag}.png"), dpi=110)
        print(f" plot: {os.path.abspath(os.path.join(OUT, f'position_{a.tag}.png'))}")
    except ImportError:
        pass


if __name__ == "__main__":
    main()
