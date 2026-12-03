#!/usr/bin/env python3
# Hand-written mutation check: one realistic bug per unit test. Each bug is injected into a temp copy
# of the firmware, `pio test -e native -v` runs, and the test it targets must fail.
#   python3 test/mutate.py        (from firmware/; never touches the real sources)
import re, shutil, subprocess, tempfile
from pathlib import Path

ROOT = Path(tempfile.mkdtemp()) / "fw"
shutil.copytree(Path(__file__).resolve().parent.parent, ROOT, ignore=shutil.ignore_patterns(".pio", "bench_logs", ".git"))
M = [  # (target test, file, old, new, what the bug is)
 ("test_pid_step", "src/bldc/pid.c", "0.5f * (err + p->prev_err)", "err", "rectangle instead of trapezoid integral"),
 ("test_pid_clamp", "src/bldc/pid.c", "p->integral = clampf(p->integral + p->ki * dt * 0.5f * (err + p->prev_err), p->i_limit);",
  "p->integral = p->integral + p->ki * dt * 0.5f * (err + p->prev_err);", "no anti-windup clamp"),
 ("test_pid_ramp", "src/bldc/pid.c", "if (p->ramp > 0.0f)", "if (0)", "output ramp limit removed"),
 ("test_foc_zero_uq", "src/bldc/foc.c", "float k = vbus > 0.0f ? 1.0f / vbus : 0.0f;", "float k = 1.0f / vbus;", "no guard for vbus = 0"),
 ("test_foc_range_and_vector", "src/bldc/foc.c", "float alpha = -uq * sinf(theta_e);", "float alpha = uq * sinf(theta_e);", "inverse Park sign slip"),
 ("test_ring_full_empty", "src/ring.h", "if (h - t > r->mask) return false;", "if (h - t > r->mask + 1) return false;", "full check off by one"),
 ("test_ring_wraparound", "src/ring.h", "if (h - t > r->mask) return false;", "if (h >= t + r->mask + 1) return false;", "full check breaks on counter overflow"),
 ("test_seqlock_roundtrip", "src/seqlock.h", "atomic_thread_fence(memory_order_release);\n    memcpy(dst, src, n);",
  "atomic_thread_fence(memory_order_release);", "writer never copies"),
 ("test_seqlock_no_torn_reads", "src/seqlock.h", "while ((v & 1u) || atomic_load_explicit(&s->seq, memory_order_relaxed) != v);",
  "while (v & 1u);", "reader doesn't recheck the counter"),
 ("test_vel_tracks_quantised_sine", "src/bldc/vel.c", "/ (VEL_WINDOW_N * VEL_DT)", "/ VEL_DT", "divides by one sample, not the window"),
 ("test_calib_fake_plant", "src/bldc/calib.c", "return c->dir > 0 ? th : th + PI;", "return th;", "no +pi flip for reversed wiring"),
 ("test_calib_stuck_rotor_fails", "src/bldc/calib.c",
  "if (!(fabsf(fabsf(moved) * POLE_PAIRS - CALIB_STEP_E) < 0.5f * CALIB_STEP_E)) return -EIO;", "", "movement check removed"),
 ("test_joint_enable_guards", "src/bldc/joint.c", "if (!j->enc_ok) return -ENODEV;", "", "enable ignores failed encoder boot check"),
 ("test_joint_bumpless_enable", "src/bldc/joint.c", "clampf(j->uq - grav_ff(j->angle), j->pid_vel.i_limit)",
  "clampf(j->uq, j->pid_vel.i_limit)", "integral seeded without removing feedforward"),
 ("test_joint_target_and_vlimit_clamp", "src/bldc/joint.c", "j->target = clampf(rad, TRAVEL_RAD);", "j->target = rad;", "target not clamped to travel"),
 ("test_joint_pi_limit", "src/bldc/joint.c", ".i_limit = PID_VEL_LIMIT, .out_limit = PID_VEL_LIMIT",
  ".i_limit = CLOSEDLOOP_V, .out_limit = CLOSEDLOOP_V", "PI clamped at 3 V instead of the bring-up's 2 V"),
 ("test_joint_fault_zeroes_uq", "src/bldc/joint.c", "j->state = JOINT_FAULT;\n    j->uq = 0.0f;", "j->state = JOINT_FAULT;", "fault leaves uq driving"),
 ("test_joint_cfc_fallback_bumpless", "src/bldc/joint.c", "j->cfc_fallbacks++;\n        enter_pid(j);",
  "j->cfc_fallbacks++;\n        j->state = JOINT_CLOSED_PID;", "fallback without seeding the PID"),
 ("test_can_dispatch_commands", "src/can/can_dispatch.c", "a.clear_faults = true;", "", "ENABLE doesn't clear faults"),
 ("test_can_dispatch_bad_frames", "src/can/can_dispatch.c", "f->dlc == 4 ? can_get_f32(f->data) : NAN", "can_get_f32(f->data)", "length not checked"),
 ("test_can_dispatch_estop", "src/can/can_dispatch.c", "a.set_faults = FAULT_ESTOP;",
  "a.set_faults = FAULT_ESTOP;\n        a.from_host = true;", "E-stop counts as host activity"),
]

def run():
    p = subprocess.run(["timeout", "180", "pio", "test", "-e", "native", "-v"], cwd=ROOT, capture_output=True, text=True)
    out = p.stdout + p.stderr
    if p.returncode == 124: return "HANG", []
    if "error:" in out and "FAILED" not in out and "test_" not in out: return "BUILD", []
    return "ok", sorted(set(re.findall(r":(test_\w+):FAIL", out)))

status, failed = run()
print("baseline:", status, failed or "all pass")
assert not failed
caught = 0
for test, f, old, new, why in M:
    path = ROOT / f
    src = path.read_text()
    assert src.count(old) == 1, (test, "pattern not unique/found")
    path.write_text(src.replace(old, new))
    try:
        status, failed = run()
    finally:
        path.write_text(src)
    ok = test in failed
    caught += ok
    print(f"{'CAUGHT' if ok else 'MISSED'}  {test:36s} {why:48s} {status} failed={failed}", flush=True)
print(f"{caught}/{len(M)} caught by their target test")
