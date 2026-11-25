#!/usr/bin/env python3
"""stance_balance_probe -- where does each toe actually meet the floor, against where the stand pose puts it?

The stand pose and the servo map were never measured to balance (operator, 2026-11-24).  A four-legged stance is a table:
if one diagonal is longer than the other, the body rests on the long diagonal and rocks, the short legs carry little, and
lifting a leg of the long diagonal tips the body while lifting one of the short diagonal does not.  The single-leg lift
probe saw exactly that split (phys RR and FL stable after a 6 mm shift, RL and FR still tipping after 18 mm), and a twist
sweep judged by lift tilt found no optimum.  This probe measures the table directly.

Per leg, from the stand pose: that ONE toe moves straight up and down in the body frame (the other three held, numerical
IK of touch_session's FK, servo.set rounds within benchd's 30/s budget), through `--sweep` (mm, + = toe DOWN, pressing).
At each point: settle, then the mean fused tilt (nose-up, left-up), the bus current and the four pads.
  - A toe that bears load moves its corner with it from the first millimetre: the tilt follows the toe on both sides of 0.
  - A toe that floats does nothing while it is raised and nothing while it is pressed until it touches; the tilt starts to
    follow only past its contact point.  The press at which it starts is how far that toe stood above the floor.
From four contact offsets, the twist (FL + RR) - (FR + RL) is the wobble mode; the rest is a plane (a harmless tilt).

Guards: a lean over `--lean-guard` deg from the leg's baseline, or a bus current `--i-guard` A over it, returns that leg to
stand and skips the rest of its sweep.  Speaks benchd's CALIBRATION channel only (stow any mission first); on exit it stops
pinging and the deadman folds the robot to rescue (~1 s).

    .venv/bin/python pi_host/tools/stance_balance_probe.py --label stand1 [--legs FL,FR,RL,RR] [--sweep 0,2,4,6,8,0,-2,-4,-6,-8,0] [--dry]
"""
from __future__ import annotations
import argparse, json, math, os, sys, time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import touch_session as T                                      # noqa: E402
from palpate import Bench, current_us, i_a                     # noqa: E402
from lift_tilt_probe import tilt_deg, shifted_pose             # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="picrawler.local"); ap.add_argument("--label", required=True)
    ap.add_argument("--legs", default="FL,FR,RL,RR"); ap.add_argument("--reps", type=int, default=1)
    ap.add_argument("--sweep", default="0,2,4,6,8,0,-2,-4,-6,-8,0", help="toe moves, mm, + = down (pressing)")
    ap.add_argument("--mm-step", type=float, default=1.0, help="mm per servo.set round between points")
    ap.add_argument("--settle", type=float, default=0.7); ap.add_argument("--avg", type=float, default=0.8)
    ap.add_argument("--lean-guard", type=float, default=8.0); ap.add_argument("--i-guard", type=float, default=1.0)
    ap.add_argument("--pose", default="stand"); ap.add_argument("--body", default="measured_fsr")
    ap.add_argument("--dry", action="store_true")
    a = ap.parse_args()

    b = Bench(a.host)
    p = T.body_params(a.body)
    smap = b.call(verb="cal.load")["map"]
    by_ch, by_pj = T.servo_map(smap)
    lims = {int(s["ch"]): (int(s["min_us"]), int(s["max_us"])) for s in smap["servos"]}
    pose_us = [int(x) for x in b.call(verb="pose.get", name=a.pose)["us"]]
    fr = b.wait_frame()
    if str(fr.get("mode", "?")) != "bench": sys.exit(f"daemon mode is '{fr.get('mode')}', not bench: stow the mission first")
    if bool(fr.get("stopped", False)): sys.exit("the robot is STOPPED")
    if not ((fr.get("imu") or {}).get("up_fused")): sys.exit("no imu.up_fused in benchd's telemetry")

    legs = [x.strip().upper() for x in a.legs.split(",") if x.strip()]
    sweep = [float(x) for x in a.sweep.split(",") if x.strip()]
    poses = {}
    for ph in legs:
        for d in sorted(set(sweep)):
            us, res, cl = shifted_pose(p, by_ch, by_pj, lims, pose_us, (0.0, 0.0), {ph: -d / 1000.0})
            poses[(ph, d)] = us
            moved = {c: us[c] - pose_us[c] for c in range(12) if us[c] != pose_us[c]}
            print(f"  {ph} toe {d:+4.0f} mm: IK residual {res * 1000:.2f} mm, pulses {moved}{'  CLAMPED' if cl else ''}")
            if cl: sys.exit(f"{ph} {d:+.0f} mm clamps a channel: narrow --sweep")
    if a.dry:
        return

    stamp = time.strftime("%Y%m%d_%H%M%S")
    out_dir = os.path.expanduser("~/xaq_robot_runs/stance_balance"); os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, f"stance_balance_{stamp}_{a.label}.jsonl"); out = open(out_path, "w")
    state = {"leg": "-", "d": 0.0, "phase": "init", "rep": 0}

    def log(f):
        npu, lfu = tilt_deg(f)
        out.write(json.dumps(dict(t=time.monotonic(), leg=state["leg"], d=state["d"], rep=state["rep"], phase=state["phase"],
                                  nose_up=npu, left_up=lfu, i_a=i_a(f), adc=(f.get("adc") or [])[:4], cu=current_us(f))) + "\n")

    def sample(s):
        xs = []; t0 = time.monotonic(); last = None
        while time.monotonic() - t0 < s:
            b.ping(); f = b.poll()
            if f is not None and f is not last:
                log(f); last = f; n, l = tilt_deg(f); xs.append((n, l, i_a(f), [float(v) for v in (f.get("adc") or [0, 0, 0, 0])[:4]]))
            time.sleep(0.03)
        k = max(1, len(xs))
        return (sum(x[0] for x in xs) / k, sum(x[1] for x in xs) / k, sum(x[2] for x in xs) / k,
                [sum(x[3][j] for x in xs) / k for j in range(4)])

    def move(u_from, u_to, n_steps, base=None):
        """All 12 pulses interpolated over n_steps rounds, changed channels only; -> (pulses reached, guard tripped?)."""
        cur = list(u_from)
        for k in range(1, n_steps + 1):
            nxt = [int(round(u_from[c] + (u_to[c] - u_from[c]) * k / n_steps)) for c in range(12)]
            f = None
            for c in range(12):
                if nxt[c] != cur[c]:
                    b.call(verb="servo.set", ch=c, us=nxt[c]); cur[c] = nxt[c]
                    t0 = time.monotonic()
                    while time.monotonic() - t0 < 0.036:
                        b.ping(); g = b.poll()
                        if g is not None: log(g); f = g
                        time.sleep(0.005)
            if base is not None and f is not None:
                n, l = tilt_deg(f)
                if math.hypot(n - base[0], l - base[1]) > a.lean_guard or i_a(f) - base[2] > a.i_guard:
                    return cur, True
        return cur, False

    rows = []
    try:
        b.call(verb="adc.rate", ms=20)
        cu = current_us(b.wait_frame())
        if any(abs(cu.get(c, 0) - pose_us[c]) > 15 for c in range(12)):
            print(f"  recalling '{a.pose}' (slewed) ...")
            b.call(verb="pose.set", us=pose_us); t0 = time.monotonic()
            while time.monotonic() - t0 < 15:
                f = b.wait_frame()
                if not bool(f.get("pose_move_active", False)) and time.monotonic() - t0 > 1.0: break
                b.ping(); time.sleep(0.1)
        b.call(verb="mark", text=f"stance_balance start label={a.label} legs={a.legs} sweep={a.sweep}")
        sample(1.5)
        for rep in range(1, a.reps + 1):
            for ph in legs:
                state.update(leg=ph, rep=rep, d=0.0, phase="base")
                base = sample(1.0); here = list(pose_us); dcur = 0.0; tripped = False
                b.call(verb="mark", text=f"stance_balance {ph} rep {rep}")
                for d in sweep:
                    state.update(d=d, phase="move")
                    n = max(1, int(math.ceil(abs(d - dcur) / a.mm_step)))
                    here, tripped = move(here, poses[(ph, d)], n, base)
                    if tripped:
                        print(f"  {ph} toe {d:+.0f} mm: GUARD TRIPPED, back to stand", flush=True); break
                    dcur = d; state["phase"] = "settle"; sample(a.settle)
                    state["phase"] = "hold"; m = sample(a.avg)
                    r = dict(leg=ph, rep=rep, d_mm=d, nose=m[0] - base[0], left=m[1] - base[1], i_a=m[2], di_a=m[2] - base[2],
                             pads=m[3], base_nose=base[0], base_left=base[1])
                    rows.append(r); out.write(json.dumps(dict(summary=r)) + "\n")
                    print(f"  {ph} toe {d:+4.0f} mm: nose-up {r['nose']:+5.2f}  left-up {r['left']:+5.2f} deg  I {m[2]:.2f} A ({r['di_a']:+.2f})  "
                          f"pads FL {m[3][0]:5.0f} FR {m[3][1]:5.0f} RL {m[3][2]:5.0f} RR {m[3][3]:5.0f}", flush=True)
                state["phase"] = "return"; move(here, pose_us, max(1, int(math.ceil(abs(dcur) / a.mm_step)))); sample(1.0)
        b.call(verb="mark", text=f"stance_balance end label={a.label}")
    except KeyboardInterrupt:
        print("\ninterrupted: back to the stand pulses")
        try: b.call(verb="pose.set", us=pose_us)
        except Exception as e: print(f"pose.set: {e}")
    finally:
        out.close()
        print(f"record: {out_path}  (and the Pi's benchd_*.jsonl)")


if __name__ == "__main__":
    main()
