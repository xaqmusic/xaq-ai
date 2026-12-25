#!/usr/bin/env python3
# Needs numpy: run with the repo's .venv/bin/python.
"""The situation map read as a predictor (plan section 13.7; an instrument, it changes nothing in the brain).

Input: the per-tick traces written by `pendulum_cart2_d2 --trace_dir DIR` (one file per seed; a record per acting
tick: tick, age of the stretch in ticks, the memory's situation, the rig's true state, the command sent).

Question: from the situation the brain is in now, how well does what followed that situation earlier in the same life
predict what follows it now, H ticks on?  Three things are predicted, each against the plain alternatives:

  ended   has the stretch ended within H ticks (Brier skill against the base rate)
  lean    the two leans at +H where the stretch goes on (mean absolute miss, degrees; against "as now" and "the mean")
  left    ticks left in the stretch, capped (share of variance explained; against the mean)

The first two thirds of each life teach the map; the last third is graded.  A dwell is one observation: only the tick
on which a situation is entered counts, in teaching and in grading.
"""
import sys, glob, numpy as np

REC = np.dtype([("t", "<i4"), ("age", "<i4"), ("node", "<i4"), ("th1", "<f4"), ("th2", "<f4"), ("w1", "<f4"),
                ("w2", "<f4"), ("x", "<f4"), ("v", "<f4"), ("u", "<f4")])
HS = [5, 10, 15, 25, 50, 100, 150]
CAP = 250          # ticks left are capped here (5 s)
MIN_N = 5          # a situation entered fewer times in teaching predicts with the mean of all


def one(path):
    r = np.fromfile(path, dtype=REC)
    n = len(r)
    start = np.r_[True, (r["age"][1:] <= r["age"][:-1]) | (r["t"][1:] != r["t"][:-1] + 1)]
    sid = np.cumsum(start) - 1
    last = np.r_[np.nonzero(start)[0][1:], n] - 1          # index of each stretch's last tick
    left = last[sid] - np.arange(n)                         # ticks left in the stretch
    entry = np.r_[True, r["node"][1:] != r["node"][:-1]] | start
    entry &= r["node"] >= 0
    entry &= sid < sid[-1]                                  # the life's last stretch is cut off by the run's end
    cut = int(n * 2 / 3)
    tr = entry & (np.arange(n) < cut) & (last[sid] < cut)  # teaching sees only stretches that ended before the cut
    te = entry & (np.arange(n) >= cut)
    lean = np.stack([r["th1"], r["th2"]], 1).astype(np.float64) * 180 / np.pi
    nodes = r["node"]
    K = int(nodes.max()) + 1
    big = np.abs(lean).max(1)
    qbin = np.clip(np.searchsorted(np.quantile(big[tr], np.linspace(0, 1, 21)[1:-1]), big), 0, 19)
    rows = {}
    for H in HS:
        ended = left < H
        fut = np.minimum(np.arange(n) + H, n - 1)
        # teaching
        cnt = np.bincount(nodes[tr], minlength=K).astype(float)
        p_end = np.bincount(nodes[tr], weights=ended[tr], minlength=K)
        base = ended[tr].mean()
        p_end = np.where(cnt >= MIN_N, p_end / np.maximum(cnt, 1), base)
        go = tr & ~ended
        cg = np.bincount(nodes[go], minlength=K).astype(float)
        m = np.zeros((K, 2)); gm = lean[fut[go]].mean(0)
        for j in range(2):
            s = np.bincount(nodes[go], weights=lean[fut[go], j], minlength=K)
            m[:, j] = np.where(cg >= MIN_N, s / np.maximum(cg, 1), gm[j])
        # grading
        y = ended[te].astype(float)
        brier = ((p_end[nodes[te]] - y) ** 2).mean(); brier0 = ((base - y) ** 2).mean()
        # the plain alternative to the map: twenty equal-count bins of the larger lean now, nothing else
        pb = np.bincount(qbin[tr], weights=ended[tr], minlength=20) / np.maximum(np.bincount(qbin[tr], minlength=20), 1)
        brier_q = ((pb[qbin[te]] - y) ** 2).mean()
        g = te & ~ended
        miss_map = np.abs(lean[fut[g]] - m[nodes[g]]).mean(0)
        miss_now = np.abs(lean[fut[g]] - lean[g]).mean(0)
        miss_mean = np.abs(lean[fut[g]] - gm).mean(0)
        rows[H] = (y.mean(), 1 - brier / max(brier0, 1e-12), miss_map, miss_now, miss_mean, int(g.sum()), 1 - brier_q / max(brier0, 1e-12))
    lc = np.minimum(left, CAP).astype(float)
    cnt = np.bincount(nodes[tr], minlength=K).astype(float)
    ml = np.where(cnt >= MIN_N, np.bincount(nodes[tr], weights=lc[tr], minlength=K) / np.maximum(cnt, 1), lc[tr].mean())
    ev = 1 - ((lc[te] - ml[nodes[te]]) ** 2).mean() / ((lc[te] - lc[tr].mean()) ** 2).mean()
    return rows, ev, int(len(np.unique(nodes[nodes >= 0]))), int(tr.sum()), int(te.sum()), float(np.median(cnt[cnt > 0]))


def main():
    files = sorted(glob.glob(sys.argv[1] + "/trace_*.bin"))
    res = [one(f) for f in files]
    print(f"MAP PROBE {sys.argv[1]}: {len(res)} lives; situations {np.mean([r[2] for r in res]):.0f}; entries taught "
          f"{np.mean([r[3] for r in res]):.0f}, graded {np.mean([r[4] for r in res]):.0f}; median entries a situation "
          f"{np.mean([r[5] for r in res]):.0f}")
    print("  ahead  ended_share  ended_skill  ended_skill_lean_bins  lean1_map  lean1_as_now  lean1_mean  lean2_map  lean2_as_now  lean2_mean  graded")
    for H in HS:
        a = [r[0][H] for r in res]
        f = lambda k: np.mean([x[k] for x in a])
        v = lambda k, j: np.mean([x[k][j] for x in a])
        print(f"  {H:5d}  {f(0):.3f}  {f(1):+.3f}  {f(6):+.3f}  {v(2,0):6.2f}  {v(3,0):6.2f}  {v(4,0):6.2f}  {v(2,1):6.2f}  {v(3,1):6.2f}  {v(4,1):6.2f}  {f(5):.0f}")
    evs = [r[1] for r in res]
    print(f"  ticks left in the stretch (capped at {CAP}): share of variance the situation explains, by life: "
          + " ".join(f"{e:+.3f}" for e in evs) + f"   mean {np.mean(evs):+.3f}")


if __name__ == "__main__":
    main()
