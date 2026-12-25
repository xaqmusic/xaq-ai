#!/usr/bin/env python3
# Needs numpy: run with the repo's .venv/bin/python.
"""The path through the situation map as a predictor (plan section 13.7; an instrument, it changes nothing in the brain).

Input: the traces of `pendulum_cart2_d2 --trace_dir DIR`, as pendulum_cart2_map_probe.py reads them.

Question (operator, 2026-12-24): a situation is a node of the EPM, and the way the body came to it is part of what it
is.  Does the route improve the forecast, and does following the map's own links forward give the same forecast as
counting what followed?  The forecast graded is "the stretch has ended within H ticks", as a Brier skill against the
base rate.  Four forecasters, taught on the first two thirds of a life and graded at entries in the last third:

  node    the share of earlier entries into this situation that ended within H           (the map probe's number)
  pair    the same, for entries into this situation FROM the situation before it          (the route, one step back)
  chain   the links followed forward: a chain over situations with "ended" as a last state, one step a tick,
          its links counted from every teaching tick; the chance of having reached "ended" after H steps
  chain2  the same chain over (situation before, situation) pairs
"""
import sys, glob, numpy as np

REC = np.dtype([("t", "<i4"), ("age", "<i4"), ("node", "<i4"), ("th1", "<f4"), ("th2", "<f4"), ("w1", "<f4"),
                ("w2", "<f4"), ("x", "<f4"), ("v", "<f4"), ("u", "<f4")])
HS = [5, 10, 25, 50, 100, 150]
MIN_N = 5


def chain_forecast(state, nxt, teach, K, hs):
    """state[i] at tick i, nxt[i] the state a tick later (K = ended).  Returns {H: chance of ended within H, per state}."""
    T = np.zeros((K + 1, K + 1))
    np.add.at(T, (state[teach], nxt[teach]), 1.0)
    T[K, :] = 0; T[K, K] = 1.0
    row = T.sum(1, keepdims=True)
    seen = row[:, 0] > 0
    T = np.where(row > 0, T / np.maximum(row, 1), 0.0)
    out = {}; v = np.zeros(K + 1); v[K] = 1.0; h = 0
    for H in sorted(hs):
        while h < H: v = T @ v; h += 1
        out[H] = v.copy()
    return out, seen


def one(path):
    r = np.fromfile(path, dtype=REC)
    n = len(r)
    start = np.r_[True, (r["age"][1:] <= r["age"][:-1]) | (r["t"][1:] != r["t"][:-1] + 1)]
    sid = np.cumsum(start) - 1
    last = np.r_[np.nonzero(start)[0][1:], n] - 1
    left = last[sid] - np.arange(n)
    ids, node = np.unique(r["node"], return_inverse=True)
    K = len(ids)
    change = np.r_[True, node[1:] != node[:-1]] | start
    # the situation before the present one, within the stretch (K: none, the stretch began here)
    prev = np.full(n, K)
    idx = np.nonzero(change)[0]
    before = np.r_[K, node[idx[:-1]]]
    before[start[idx]] = K
    prev_at_entry = before
    run = np.cumsum(change) - 1
    prev = prev_at_entry[run]
    ok = (r["node"] >= 0) & (sid < sid[-1])
    cut = int(n * 2 / 3)
    tr_t = ok & (np.arange(n) < cut) & (last[sid] < cut)            # teaching ticks
    tr = tr_t & change; te = ok & change & (np.arange(n) >= cut)
    pair = prev.astype(np.int64) * (K + 1) + node
    pids, pair_c = np.unique(pair, return_inverse=True)
    P = len(pids)
    is_last = np.arange(n) == last[sid]
    nxt1 = np.where(is_last, K, np.r_[node[1:], 0])
    nxt2 = np.where(is_last, P, np.r_[pair_c[1:], 0])
    c1, seen1 = chain_forecast(node, nxt1, tr_t, K, HS)
    c2, seen2 = chain_forecast(pair_c, nxt2, tr_t, P, HS)
    u = r["u"].astype(np.float64); cs = np.r_[0.0, np.cumsum(u)]
    u5 = (cs[np.minimum(np.arange(n) + 5, n)] - cs[np.arange(n)]) / 5.0
    med = np.zeros(K)
    for k in range(K):
        m = tr & (node == k)
        if m.any(): med[k] = np.median(u5[m])
    uhi = (u5 > med[node]).astype(np.int64)
    rows = {}
    for H in HS:
        ended = (left < H).astype(float)
        base = ended[tr].mean()
        cn = np.bincount(node[tr], minlength=K).astype(float)
        pn = np.where(cn >= MIN_N, np.bincount(node[tr], weights=ended[tr], minlength=K) / np.maximum(cn, 1), base)
        cp = np.bincount(pair_c[tr], minlength=P).astype(float)
        pp = np.bincount(pair_c[tr], weights=ended[tr], minlength=P) / np.maximum(cp, 1)
        f_node = pn[node[te]]
        f_pair = np.where(cp[pair_c[te]] >= MIN_N, pp[pair_c[te]], f_node)
        f_c1 = np.where(seen1[node[te]], c1[H][node[te]], base)
        f_c2 = np.where(seen2[pair_c[te]], c2[H][pair_c[te]], f_c1)
        # by command: the situation, and whether the commands of the next 5 ticks were above the situation's usual
        ck = node * 2 + uhi
        cc = np.bincount(ck[tr], minlength=2 * K).astype(float)
        pc = np.bincount(ck[tr], weights=ended[tr], minlength=2 * K) / np.maximum(cc, 1)
        f_cmd = np.where(cc[ck[te]] >= MIN_N, pc[ck[te]], f_node)
        both = (cc[0::2] >= 20) & (cc[1::2] >= 20)
        gap = np.abs(pc[0::2] - pc[1::2])[both]; spread = pn[both].std() if both.any() else 0.0
        y = ended[te]; b0 = np.mean((base - y) ** 2)
        sk = lambda f: 1.0 - np.mean((f - y) ** 2) / b0
        rows[H] = (y.mean(), sk(f_node), sk(f_pair), sk(f_c1), sk(f_c2), np.mean(cp[pair_c[te]] >= MIN_N), sk(f_cmd), np.median(gap) if len(gap) else 0.0, spread)
    return rows, K, P, int(te.sum())


def main():
    files = sorted(glob.glob(sys.argv[1] + "/trace_*.bin"))
    res = [one(f) for f in files]
    print(f"{len(files)} lives; situations {np.mean([x[1] for x in res]):.0f}, routes (situation before, situation) "
          f"{np.mean([x[2] for x in res]):.0f}, graded entries {np.mean([x[3] for x in res]):.0f} per life")
    print("  H_ticks  ended  skill_node  skill_pair  skill_chain  skill_chain2  graded_entries_with_a_known_route")
    for H in HS:
        m = np.mean([x[0][H] for x in res], 0)
        print(f"  {H:7d}  {m[0]:.3f}  {m[1]:10.3f}  {m[2]:10.3f}  {m[3]:11.3f}  {m[4]:12.3f}  {m[5]:.2f}")
    print("  by command (the situation, split by whether the next 5 commands were above its usual):")
    print("  H_ticks  skill_node  skill_node_and_command  median_gap_between_halves  spread_across_situations")
    for H in HS:
        m = np.mean([x[0][H] for x in res], 0)
        print(f"  {H:7d}  {m[1]:10.3f}  {m[6]:22.3f}  {m[7]:25.3f}  {m[8]:.3f}")


if __name__ == "__main__":
    main()
