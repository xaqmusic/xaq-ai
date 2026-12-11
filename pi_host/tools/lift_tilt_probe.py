#!/usr/bin/env python3
"""lift_tilt_probe -- where does the body go when ONE leg leaves the ground, with no brain and no body shift?

The stepper's rear lifts tip the body toward the lifted corner (missions 2026-11-24: rr / physical RL tips > 4 deg in
53-58 % of lifts, even with 9 mm of model margin).  From the robot's own `stand`, with nothing shifted, the two
diagonals split the support: lifting a leg can only tip the body if the centre of mass lies on that leg's side of the
OTHER diagonal.  So four single-leg lifts name the quadrant the centre of mass sits in (front / back / left / right),
the size of each tip says how far past the diagonal it is, and the tilt's growth over the hold separates an immediate
fall from a slow sag (servo give under the extra load).

Per lift: settle, baseline tilt (fused gravity-up from benchd's IMU), raise that leg's hip2 slowly until the planar FK
puts the toe `--rise` mm higher, hold `--hold` s, lower back, settle.  Only hip2 of one leg moves.  Guards: a lean of
more than `--lean-guard` deg from the baseline, or a bus current `--i-guard` A over it, lowers the leg at once.

Speaks benchd's CALIBRATION channel only (servo.set, pose.get/pose.set, mark, ping), like palpate.py; the daemon refuses
it in a brain mode, so stow any mission first.  On exit it stops pinging: the deadman folds the robot to rescue (~1 s).

    .venv/bin/python pi_host/tools/lift_tilt_probe.py --label lead_on [--legs RL,RR,FL,FR] [--reps 2] [--rise 25] [--dry]

THE SHIFTED BODY (--shifts 0,6,12,18): before each lift the body moves that many mm AWAY from the corner about to lift
(along that leg's own diagonal), all four toes held where they are on the floor -- the joint angles from a numerical
inverse of touch_session's FK, sent as servo.set rounds within benchd's 30/s budget (pose.set staggers its channels
100 ms apart, which would shove the body).  At 0 the diagonals pass through the centre (no margin); at s the commanded
margin is about s.  The tilt at each s is the robot's own curve of tip against commanded margin, per corner -- what the
stepper's margin_min should be judged against, and where a toe that slips (the shift not realised) shows as a curve
that falls more slowly than its neighbours'.
"""
from __future__ import annotations
import argparse, json, math, os, sys, time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import touch_session as T                      # noqa: E402
from palpate import Bench, current_us, i_a     # noqa: E402


def tilt_deg(fr):
    """(nose_up_deg, left_up_deg) from the fused gravity-up in the body frame (x left, y up, z forward)."""
    ux, uy, uz = T.up_of(fr)
    return math.degrees(math.asin(max(-1.0, min(1.0, uz)))), math.degrees(math.asin(max(-1.0, min(1.0, ux))))


def leg_angles(by_ch, by_pj, ph, us):
    return tuple(T.angle(us[by_pj[(ph, j)]], by_ch[by_pj[(ph, j)]]) for j in ("hip1", "hip2", "knee"))


def ik(p, ph, target, a0):
    """Joint angles (hip1, hip2, knee) that put the toe at `target` (body frame, m), from a0; -> (angles, residual m)."""
    from scipy.optimize import least_squares
    f = lambda a: [u - v for u, v in zip(T.toe_body(p, ph, *a), target)]
    r = least_squares(f, a0, xtol=1e-10, ftol=1e-12)
    return tuple(float(x) for x in r.x), float(max(abs(x) for x in r.fun))


def us_of_angle(e, ang):
    return int(round(e["origin"] + e["sign"] * ang * T.US_PER_RAD))


def shifted_pose(p, by_ch, by_pj, lims, base_us, shift_xz, dy=None):
    """All 12 pulses for the body moved by shift_xz = (dx, dz) m with every toe held: each toe moves by -shift in the body
    frame.  -> (us list, worst IK residual m, clamped?)"""
    out = list(base_us); worst = 0.0; clamped = False
    for ph in T.PHYS:
        a0 = leg_angles(by_ch, by_pj, ph, base_us)
        x, y, z = T.toe_body(p, ph, *a0)
        a, res = ik(p, ph, (x - shift_xz[0], y + ((dy or {}).get(ph, 0.0)), z - shift_xz[1]), a0); worst = max(worst, res)
        for j, ang in zip(("hip1", "hip2", "knee"), a):
            ch = by_pj[(ph, j)]; u = us_of_angle(by_ch[ch], ang); lo, hi = lims[ch]
            if not lo + 10 <= u <= hi - 10: clamped = True
            out[ch] = max(lo + 10, min(hi - 10, u))
    return out, worst, clamped


def corner_dir(p, by_ch, by_pj, base_us, ph):
    x, _, z = T.toe_body(p, ph, *leg_angles(by_ch, by_pj, ph, base_us)); n = math.hypot(x, z)
    return x / n, z / n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="picrawler.local"); ap.add_argument("--label", required=True)
    ap.add_argument("--legs", default="RL,RR,FL,FR"); ap.add_argument("--reps", type=int, default=2)
    ap.add_argument("--rise", type=float, default=25.0, help="toe rise, mm (planar FK)")
    ap.add_argument("--step", type=int, default=6); ap.add_argument("--dt", type=float, default=0.04)
    ap.add_argument("--hold", type=float, default=2.5); ap.add_argument("--settle", type=float, default=2.0)
    ap.add_argument("--lean-guard", type=float, default=12.0); ap.add_argument("--i-guard", type=float, default=1.2)
    ap.add_argument("--pose", default="stand"); ap.add_argument("--body", default="measured_fsr")
    ap.add_argument("--shifts", default="", help="comma list of body shifts away from the lifting corner, mm (empty = none)")
    ap.add_argument("--shift-step", type=float, default=1.5, help="mm per servo.set round while shifting")
    ap.add_argument("--twists", default="", help="comma list of diagonal twists, mm: RL and FR toes raised by t/2, FL and RR lowered by t/2 (overrides --shifts)")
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
    plan = {}
    for ph in legs:
        c1, c2, c3 = by_pj[(ph, "hip1")], by_pj[(ph, "hip2")], by_pj[(ph, "knee")]
        ang = lambda c, us: T.angle(us, by_ch[c])
        y0 = T.toe_body(p, ph, ang(c1, pose_us[c1]), ang(c2, pose_us[c2]), ang(c3, pose_us[c3]))[1]
        lo, hi = lims[c2]; best = None
        for d in (+1, -1):                      # the direction in which the toe RISES, and how far for --rise mm
            for k in range(1, 400):
                us = pose_us[c2] + d * k
                if not lo + 10 <= us <= hi - 10: break
                y = T.toe_body(p, ph, ang(c1, pose_us[c1]), ang(c2, us), ang(c3, pose_us[c3]))[1]
                if y - y0 >= a.rise / 1000.0:
                    if best is None or k < abs(best - pose_us[c2]): best = us
                    break
        if best is None: sys.exit(f"{ph}: no hip2 pulse raises the toe {a.rise} mm within the channel's limits")
        plan[ph] = (c2, pose_us[c2], best)
        print(f"  {ph}: hip2 P{c2} {pose_us[c2]} -> {best} us ({best - pose_us[c2]:+d}) raises the toe {a.rise:.0f} mm (stand toe y {1000 * y0:.0f} mm)")
    shifts = [float(x) for x in a.shifts.split(",") if x.strip()] if a.shifts else [None]
    twists = [float(x) for x in a.twists.split(",") if x.strip()] if a.twists else []
    poses = {}
    if twists: shifts = [None]
    for tw in twists:
        dy = {"RL": tw / 2000.0, "FR": tw / 2000.0, "FL": -tw / 2000.0, "RR": -tw / 2000.0}
        us, res, cl = shifted_pose(p, by_ch, by_pj, lims, pose_us, (0.0, 0.0), dy)
        for ph in legs:
            c1, c2, c3 = by_pj[(ph, "hip1")], by_pj[(ph, "hip2")], by_pj[(ph, "knee")]
            ang = lambda c, u: T.angle(u, by_ch[c])
            y0 = T.toe_body(p, ph, ang(c1, us[c1]), ang(c2, us[c2]), ang(c3, us[c3]))[1]; lo, hi = lims[c2]; up = None
            d = 1 if plan[ph][2] > plan[ph][1] else -1
            for k in range(1, 400):
                u = us[c2] + d * k
                if not lo + 10 <= u <= hi - 10: break
                if T.toe_body(p, ph, ang(c1, us[c1]), ang(c2, u), ang(c3, us[c3]))[1] - y0 >= a.rise / 1000.0: up = u; break
            poses[(ph, ("tw", tw))] = (us, up, res, cl)
        print(f"    twist {tw:+.0f} mm: IK residual {res * 1000:.2f} mm, largest pulse change {max(abs(us[c] - pose_us[c]) for c in range(12))} us{'  CLAMPED' if cl else ''}")
    for ph in legs:
        ux, uz = corner_dir(p, by_ch, by_pj, pose_us, ph)
        for sh in shifts:
            if sh is None: continue
            us, res, cl = shifted_pose(p, by_ch, by_pj, lims, pose_us, (-ux * sh / 1000.0, -uz * sh / 1000.0))
            c2 = by_pj[(ph, "hip2")]; c1, c3 = by_pj[(ph, "hip1")], by_pj[(ph, "knee")]
            ang = lambda c, u: T.angle(u, by_ch[c])
            y0 = T.toe_body(p, ph, ang(c1, us[c1]), ang(c2, us[c2]), ang(c3, us[c3]))[1]; lo, hi = lims[c2]; up = None
            d = 1 if plan[ph][2] > plan[ph][1] else -1
            for k in range(1, 400):
                u = us[c2] + d * k
                if not lo + 10 <= u <= hi - 10: break
                if T.toe_body(p, ph, ang(c1, us[c1]), ang(c2, u), ang(c3, us[c3]))[1] - y0 >= a.rise / 1000.0: up = u; break
            poses[(ph, sh)] = (us, up, res, cl)
            dmax = max(abs(us[c] - pose_us[c]) for c in range(12))
            print(f"    {ph} shift {sh:4.0f} mm away (body by {-ux * sh:+.1f} x, {-uz * sh:+.1f} z mm): IK residual {res * 1000:.2f} mm, "
                  f"largest pulse change {dmax} us{'  CLAMPED' if cl else ''}; lift hip2 -> {up}")
    if a.dry:
        return

    stamp = time.strftime("%Y%m%d_%H%M%S")
    out_dir = os.path.expanduser("~/xaq_robot_runs/lift_tilt"); os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, f"lift_tilt_{stamp}_{a.label}.jsonl"); out = open(out_path, "w")
    state = {"leg": "-", "phase": "init", "rep": 0}

    def log(fr):
        npu, lfu = tilt_deg(fr)
        out.write(json.dumps(dict(t=time.monotonic(), leg=state["leg"], rep=state["rep"], phase=state["phase"], nose_up=npu,
                                  left_up=lfu, i_a=i_a(fr), adc=(fr.get("adc") or [])[:4], cu=current_us(fr))) + "\n")

    def wait(s):
        t0 = time.monotonic(); last = None
        while time.monotonic() - t0 < s:
            b.ping(); f = b.poll()
            if f is not None and f is not last: log(f); last = f
            time.sleep(0.03)

    def mean_tilt(s):
        xs = []; t0 = time.monotonic(); last = None
        while time.monotonic() - t0 < s:
            b.ping(); f = b.poll()
            if f is not None and f is not last: log(f); xs.append((tilt_deg(f), i_a(f))); last = f
            time.sleep(0.03)
        n = max(1, len(xs))
        return sum(x[0][0] for x in xs) / n, sum(x[0][1] for x in xs) / n, sum(x[1] for x in xs) / n

    def ramp(ch, u_from, u_to, base, guard=True):
        d = 1 if u_to > u_from else -1; us = u_from
        while us != u_to:
            us += d * min(a.step, abs(u_to - us)); b.call(verb="servo.set", ch=ch, us=int(us))
            t0 = time.monotonic()
            while time.monotonic() - t0 < a.dt:
                b.ping(); f = b.poll()
                if f is not None: log(f)
                time.sleep(0.01)
            if guard and f is not None:
                n, l = tilt_deg(f)
                if math.hypot(n - base[0], l - base[1]) > a.lean_guard or i_a(f) - base[2] > a.i_guard:
                    return us, True
        return us, False

    def move_all(u_from, u_to, n_steps):
        """Interpolate all 12 pulses in n_steps rounds; only changed channels are sent (<= 30 servo.set/s)."""
        cur = list(u_from)
        for k in range(1, n_steps + 1):
            nxt = [int(round(u_from[c] + (u_to[c] - u_from[c]) * k / n_steps)) for c in range(12)]
            for c in range(12):
                if nxt[c] != cur[c]:
                    b.call(verb="servo.set", ch=c, us=nxt[c]); cur[c] = nxt[c]
                    t0 = time.monotonic()
                    while time.monotonic() - t0 < 0.036:
                        b.ping(); f = b.poll()
                        if f is not None: log(f)
                        time.sleep(0.005)
        return cur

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
        b.call(verb="mark", text=f"lift_tilt start label={a.label} legs={a.legs} reps={a.reps} rise={a.rise}mm hold={a.hold}s")
        wait(a.settle)
        tw_list = [("tw", t) for t in twists] or [None]
        for rep in range(1, a.reps + 1):
         for twk in tw_list:
          if twk is not None:
              tw_pose = poses[(legs[0], twk)][0]; state.update(phase=f"twist{twk[1]:g}")
              b.call(verb="mark", text=f"lift_tilt twist {twk[1]:g} mm"); move_all(pose_us, tw_pose, max(1, int(math.ceil(abs(twk[1]) / a.shift_step)))); wait(1.5)
          for sh in shifts:
            for ph in legs:
                ch, u0, u1 = plan[ph]; here = pose_us
                if twk is not None:
                    here, u1, _, cl = poses[(ph, twk)]; u0 = here[ch]
                    if cl or u1 is None: print(f"  {ph} twist {twk[1]}: skipped (clamped or no lift)"); continue
                if sh is not None:
                    here, u1, _, cl = poses[(ph, sh)]; u0 = here[ch]
                    if cl or u1 is None: print(f"  {ph} shift {sh}: skipped (clamped or no lift)"); continue
                    state.update(leg=ph, rep=rep, phase=f"shift{sh:g}")
                    n = max(1, int(math.ceil(sh / a.shift_step)))
                    b.call(verb="mark", text=f"lift_tilt {ph} shift {sh:g} mm"); move_all(pose_us, here, n); wait(1.0)
                state.update(leg=ph, rep=rep, phase="base")
                base = mean_tilt(1.0)
                b.call(verb="mark", text=f"lift_tilt {ph} rep {rep} up")
                state["phase"] = "raise"; us, tripped = ramp(ch, u0, u1, base)
                hold_tilts = []
                if not tripped:
                    state["phase"] = "hold"; t0 = time.monotonic(); last = None
                    while time.monotonic() - t0 < a.hold:
                        b.ping(); f = b.poll()
                        if f is not None and f is not last:
                            log(f); last = f; n, l = tilt_deg(f); hold_tilts.append((time.monotonic() - t0, n - base[0], l - base[1], i_a(f)))
                            if math.hypot(n - base[0], l - base[1]) > a.lean_guard: tripped = True; break
                        time.sleep(0.03)
                state["phase"] = "lower"; ramp(ch, us, u0, base, guard=False)
                b.call(verb="mark", text=f"lift_tilt {ph} rep {rep} down")
                state["phase"] = "settle"; after = mean_tilt(a.settle)
                if sh is not None and sh > 0:
                    state["phase"] = "unshift"; move_all(here, pose_us, max(1, int(math.ceil(sh / a.shift_step)))); wait(1.0)
                early = [h for h in hold_tilts if h[0] < 0.5]; late = [h for h in hold_tilts if h[0] > a.hold - 0.5]
                av = lambda hs, k: sum(h[k] for h in hs) / len(hs) if hs else float("nan")
                r = dict(leg=ph, rep=rep, shift_mm=sh, twist_mm=(twk[1] if twk else None), tripped=tripped, base_nose=base[0], base_left=base[1],
                         nose_early=av(early, 1), left_early=av(early, 2), nose_late=av(late, 1), left_late=av(late, 2),
                         i_hold=av(hold_tilts, 3), resid_nose=after[0] - base[0], resid_left=after[1] - base[1])
                rows.append(r); out.write(json.dumps(dict(summary=r)) + "\n")
                print(f"  {ph} rep {rep} shift {sh} twist {twk[1] if twk else None}: nose-up {r['nose_early']:+5.1f} -> {r['nose_late']:+5.1f} deg, left-up {r['left_early']:+5.1f} -> "
                      f"{r['left_late']:+5.1f} deg over the hold, I {r['i_hold']:.2f} A, residual after lowering {r['resid_nose']:+.1f}/{r['resid_left']:+.1f}"
                      f"{'  GUARD TRIPPED' if tripped else ''}", flush=True)
          if twk is not None:
              state["phase"] = "untwist"; move_all(poses[(legs[0], twk)][0], pose_us, max(1, int(math.ceil(abs(twk[1]) / a.shift_step)))); wait(1.0)
        b.call(verb="mark", text=f"lift_tilt end label={a.label}")
    except KeyboardInterrupt:
        print("\ninterrupted: back to the stand pulses")
        try: b.call(verb="pose.set", us=pose_us)
        except Exception as e: print(f"pose.set: {e}")
    finally:
        out.close()
        print(f"record: {out_path}  (and the Pi's benchd_*.jsonl)")


if __name__ == "__main__":
    main()
