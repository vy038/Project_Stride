#!/usr/bin/env python3
"""Hardware-in-the-loop PID tuner for the knee. Flashes JOINT_TEST=2 builds with -D gain overrides, reads the
500 Hz recorder (steps of 0.2 rad every 1.3 s), scores each run, and does a coordinate search.

    cd firmware && python3 ../pc/autotune.py --once            # baseline only, no search
    cd firmware && python3 ../pc/autotune.py --rounds 2        # search PID_ANGLE_P, PID_VEL_P, PID_VEL_I

Needs: the leg on the bench, supply current limit set, a hand under the leg. Every run calibrates (the knee swings up
to ~40 deg) then steps +-0.15 rad. Aborts on any fault. Logs every run to firmware/bench_logs/tune/.
Disables the joint over CAN between runs (best effort) and flashes the default (idle) build at the end.
"""
import argparse, json, os, re, subprocess, sys, threading, time
import numpy as np, serial

FW = os.getcwd()
OUT = os.path.join(FW, "bench_logs", "tune")
BASE = dict(PID_ANGLE_P=20.0, PID_VEL_P=0.2, PID_VEL_I=2.0)
LIMITS = dict(PID_ANGLE_P=(5, 60), PID_VEL_P=(0.03, 1.0), PID_VEL_I=(0.2, 12.0))  # search bounds


def disable_over_can():
    try:
        import can
        b = can.Bus(interface="socketcan", channel="can0")
        for _ in range(3):
            b.send(can.Message(arbitration_id=(1 << 5) | 0x01, data=b"", is_extended_id=False)); time.sleep(0.05)
        b.shutdown()
    except Exception as e:
        print("   (CAN disable failed:", e, ")")


def flash(gains, extra=""):
    flags = "-DJOINT_TEST=2 -DTEST_AMP=0.2f -DTEST_STEP_MS=1300 -DTEST_RAMP_MRAD_S=50 -DREC_SEC=8 " + " ".join(f"-D{k}={v:.4f}f" for k, v in gains.items()) + " " + extra
    r = subprocess.run(["pio", "run", "-e", "nucleo_f401re", "-t", "upload"], cwd=FW, capture_output=True, text=True,
                       env={**os.environ, "PLATFORMIO_BUILD_FLAGS": flags})
    if r.returncode: sys.exit("build/flash failed:\n" + r.stdout[-1500:] + r.stderr[-1500:])


class Ser:
    def __init__(s):
        s.p = serial.Serial("/dev/ttyACM0", 115200, timeout=0.2); s.lines = []
        threading.Thread(target=s._run, daemon=True).start()
    def _run(s):
        while True:
            l = s.p.readline().decode(errors="replace").strip()
            if l: s.lines.append(l)


def capture(ser, i, timeout=70):
    end = time.time() + timeout
    while time.time() < end:
        for l in ser.lines[i:]:
            if "FAULT" in l: return None, l
            if "enable refused (err -19)" in l: return None, "encoder boot check failed: " + l
            if l.startswith("rec: end"):
                j = next(k for k in range(i, len(ser.lines)) if ser.lines[k].startswith("rec: t_ms"))
                rows = [r.split(",") for r in ser.lines[j + 1:] if r.count(",") == 4 and not r.startswith("rec")]
                return np.array(rows, float)[: 8 * 500], None
        time.sleep(0.1)
    return None, "timeout waiting for recorder"


def metrics(a, kp):
    """a: rows t_ms, angle, vel_sp, vel, uq (milli units), 2 ms apart. 0..2.6 s: step to +0.2 then back to 0 (1.3 s each);
    2.6 s on: slow ramp of the target down at 50 mrad/s, where stiction makes the leg stick and slip."""
    t, ang, vsp, uq = a[:, 0], a[:, 1], a[:, 2], a[:, 4]
    m = dict(iae=0.0, over=0.0, settle=0.0, p2p=0.0, chat=0.0)
    for s0, s1, T in ((10, 650, 200.0), (650, 1300, 0.0)):
        x = ang[s0:s1]
        sgn = np.sign(T - ang[s0 - 1]) or 1.0
        m["iae"] += float(np.sum(np.abs(x - T)) * 2e-3)  # mrad*s
        m["over"] = max(m["over"], float(np.max(sgn * (x - T))))
        out = np.where(np.abs(x - T) > 8)[0]
        m["settle"] = max(m["settle"], (out[-1] + 1) * 2.0 if len(out) else 0.0)  # ms
        tail = slice(s1 - 150, s1)                       # last 0.3 s of the hold
        m["p2p"] = max(m["p2p"], float(np.ptp(ang[tail])))
        m["chat"] = max(m["chat"], float(np.std(np.diff(uq[tail]))))
    r = slice(1500, len(t))                              # ramp, from 3 s: err = vel_sp / kp
    err = vsp[r] / kp
    m["ramp_rms"], m["ramp_max"] = float(np.sqrt(np.mean(err ** 2))), float(np.max(np.abs(err)))
    m["score"] = (m["iae"] + 2.0 * max(m["over"] - 5, 0) + 15.0 * max(m["p2p"] - 2, 0) + 0.05 * m["chat"]
                  + 4.0 * m["ramp_rms"] + 1.0 * m["ramp_max"])
    return m


def run(ser, gains, tag):
    i = len(ser.lines)
    flash(gains)
    a, err = capture(ser, i)
    time.sleep(3)                                        # firmware returns the leg to 0 after the dump
    disable_over_can()
    open(os.path.join(OUT, f"log_{tag}.txt"), "w").write("\n".join(ser.lines[i:]))
    if a is None or len(a) < 3900:
        sys.exit(f"run {tag} {gains} aborted: {err or 'short recorder'} (see {OUT}/log_{tag}.txt)")
    np.savetxt(os.path.join(OUT, f"rec_{tag}.csv"), a, fmt="%d", delimiter=",", header="t_ms,angle,vel_sp,vel,uq")
    m = metrics(a, gains["PID_ANGLE_P"])
    print(f"  {tag:>10} {json.dumps({k: round(v, 3) for k, v in gains.items()})}  score {m['score']:6.1f}  "
          f"IAE {m['iae']:5.1f}  over {m['over']:5.1f}  settle {m['settle']:5.0f} ms  p2p {m['p2p']:4.1f}  ramp rms {m['ramp_rms']:5.1f} max {m['ramp_max']:5.1f}",
          flush=True)
    return m


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--once", action="store_true"); ap.add_argument("--rounds", type=int, default=2)
    ap.add_argument("--try", dest="try_", nargs=3, type=float, metavar=("ANGLE_P", "VEL_P", "VEL_I"), help="repeat one gain set, no search")
    ap.add_argument("--reps", type=int, default=3)
    a = ap.parse_args(); os.makedirs(OUT, exist_ok=True)
    ser = Ser(); time.sleep(0.5)
    if a.try_:
        g = dict(zip(BASE, a.try_))
        for k in range(a.reps): run(ser, g, f"try{k}")
        return subprocess.run(["pio", "run", "-e", "nucleo_f401re", "-t", "upload"], cwd=FW, capture_output=True,
                              env={**os.environ, "PLATFORMIO_BUILD_FLAGS": ""})
    best, bm, n = dict(BASE), run(ser, BASE, "base"), 0
    if not a.once:
        for r in range(a.rounds):
            for k in BASE:
                for f in (0.6, 1.6):
                    c = dict(best); c[k] = float(np.clip(best[k] * f, *LIMITS[k])); n += 1
                    if c[k] == best[k]: continue
                    m = run(ser, c, f"r{r}_{k[4:]}_{f}")
                    if m["score"] < bm["score"] * 0.97:       # needs a clear (3%) win, runs are noisy
                        best, bm = c, m; print("    -> new best"); break
    print("\nbest:", json.dumps(best), "score", round(bm["score"], 1), "(baseline in log_base)")
    json.dump(dict(best=best, metrics=bm), open(os.path.join(OUT, "best.json"), "w"), indent=1)
    subprocess.run(["pio", "run", "-e", "nucleo_f401re", "-t", "upload"], cwd=FW, capture_output=True,
                   env={**os.environ, "PLATFORMIO_BUILD_FLAGS": ""})  # default build: motor idle


if __name__ == "__main__":
    main()
