#!/usr/bin/env python3
"""Numerical verification of Wang et al. (2023) conflict charts.

The closed-form sets in cav_v2x.conflict are checked against DIRECT
simulation of model (1)-(2) and the set definitions (7)-(12), not against the
paper's algebra:

  1. Extreme inputs. For random states x(0): simulate (u1, u2) held at their
     bounds and evaluate propositions P and Q on the trajectories.
         Pg  <=> P  under (a_max,1, a_max,2)     not Pr <=> P under (a_min,1, a_max,2)
         Qg  <=> Q  under (a_min,1, a_min,2)     not Qr <=> Q under (a_max,1, a_min,2)
  2. Random inputs (falsification of the quantifiers). Piecewise-constant
     random u1(t), u2(t) within bounds:
         x in Pg:  P under (random u1, a_max,2) for every sample   ("for all u1")
         x in Pr:  never P under (random u1, random u2)             ("for all u1, u2")
         x in Qg:  Q under (random u1, a_min,2) for every sample
         x in Qr:  never Q under (random u1, random u2)
  3. Theorem 1: the smallest r1 such that Pg u Qg covers all (v1, v2, r2),
     found by search, vs the closed form (20)-(22) and the paper's 124 m.
  4. Theorem 2 / Corollary 2: yellow area with and without the Fig. 6 intent.
  5. Reproduction of Fig. 3(c)(f) and Fig. 6(c)(f) as an image.

    ./dev.sh python3 tools/verify_wang.py [--states 4000] [--figure docs/figures/wang_charts.png]
"""
import argparse
import math
import sys
import time

import numpy as np

from cav_v2x.conflict import GREEN, RED, YELLOW, TABLE_I, Intent, boundaries, classify, comm_range

SCN = TABLE_I
S, REM, EGO = SCN.s, SCN.remote, SCN.ego
FIG6_INTENT = Intent(v_lo=25, v_hi=30, a_lo=-2, a_hi=1)


# ---------------------------------------------------------------------------
# Vectorised simulation of (1)-(2)
# ---------------------------------------------------------------------------

def piecewise_inputs(rng, n, t_end, lo, hi, seg_min=0.2, seg_max=2.0, dt=0.01):
    """n random piecewise-constant input profiles sampled on a dt grid."""
    steps = int(math.ceil(t_end / dt)) + 1
    out = np.empty((steps, n))
    for j in range(n):
        k = 0
        while k < steps:
            m = int(rng.uniform(seg_min, seg_max) / dt) + 1
            out[k:k + m, j] = rng.uniform(lo, hi)
            k += m
    return out


def simulate(r1, v1, r2, v2, u1, u2, dt=0.01, t_end=30.0):
    """Integrate (1)-(2) for arrays of initial states.

    u1, u2: scalars (constant inputs) or arrays [steps, n] (time-varying).
    Returns (P, Q) booleans per trajectory, evaluated at the remote's crossings
    of r1 = 0 and r1 = -s with linear interpolation inside the step.
    """
    r1, v1, r2, v2 = (np.array(x, dtype=float) for x in (r1, v1, r2, v2))
    n = r1.size
    P = np.zeros(n, bool)
    Q = np.zeros(n, bool)
    doneP = r1 <= 0          # remote already at / in the zone: P only if the ego is already through
    P[doneP] = r2[doneP] < -S
    doneQ = np.zeros(n, bool)
    steps = int(math.ceil(t_end / dt))
    for k in range(steps):
        a1 = u1[k] if np.ndim(u1) else u1
        a2 = u2[k] if np.ndim(u2) else u2
        # saturation (2): no braking at v_min, no throttle at v_max
        a1 = np.where((v1 <= REM.v_min) & (a1 < 0) | (v1 >= REM.v_max) & (a1 > 0), 0.0, a1)
        a2 = np.where((v2 <= EGO.v_min) & (a2 < 0) | (v2 >= EGO.v_max) & (a2 > 0), 0.0, a2)
        v1n = np.clip(v1 + a1 * dt, REM.v_min, REM.v_max)
        v2n = np.clip(v2 + a2 * dt, EGO.v_min, EGO.v_max)
        r1n = r1 - 0.5 * (v1 + v1n) * dt
        r2n = r2 - 0.5 * (v2 + v2n) * dt
        for target, done, out, test in ((0.0, doneP, P, lambda x: x < -S), (-S, doneQ, Q, lambda x: x > 0)):
            hit = ~done & (r1 > target) & (r1n <= target)
            if hit.any():
                f = (r1[hit] - target) / (r1[hit] - r1n[hit])
                out[hit] = test(r2[hit] + f * (r2n[hit] - r2[hit]))
                done |= hit
        r1, v1, r2, v2 = r1n, v1n, r2n, v2n
        if doneP.all() and doneQ.all():
            break
    return P, Q


# ---------------------------------------------------------------------------

def sample_states(rng, n, tol=0.1):
    """Half uniform over the state space, half placed tol..1 m either side of a
    randomly chosen boundary — where a wrong formula would actually show."""
    r1, v1 = rng.uniform(0.5, 250, n), rng.uniform(REM.v_min, REM.v_max, n)
    r2, v2 = rng.uniform(-S, 250, n), rng.uniform(0, EGO.v_max, n)
    for i in range(n // 2):
        b = boundaries(SCN, r1[i], v1[i], v2[i])
        edge = [x for x in (b.p1, b.p2, b.q1, b.q2) if math.isfinite(x) and -S + 1 < x < 250]
        if edge:
            r2[i] = rng.choice(edge) + rng.choice((-1, 1)) * rng.uniform(tol + 0.05, 1.0)
    return r1, v1, r2, v2


def margins(r1, v1, r2, v2):
    """Closed-form P/Q colours and distance (m) of r2 to the nearest boundary."""
    cP, cQ, gap = [], [], []
    for a, b, c, d in zip(r1, v1, r2, v2):
        cl = classify(SCN, a, b, c, d)
        cP.append(cl.P)
        cQ.append(cl.Q)
        gap.append(min(abs(c - x) for x in (cl.b.p1, cl.b.p2, cl.b.q1, cl.b.q2) if math.isfinite(x)))
    return np.array(cP), np.array(cQ), np.array(gap)


def check_extremes(rng, n, tol, report):
    r1, v1, r2, v2 = sample_states(rng, n, tol)
    cP, cQ, gap = margins(r1, v1, r2, v2)
    ok = gap > tol
    P_ff, _ = simulate(r1, v1, r2, v2, REM.a_max, EGO.a_max)
    P_sf, _ = simulate(r1, v1, r2, v2, REM.a_min, EGO.a_max)
    _, Q_sb = simulate(r1, v1, r2, v2, REM.a_min, EGO.a_min)
    _, Q_fb = simulate(r1, v1, r2, v2, REM.a_max, EGO.a_min)
    rows = [
        ("Pg  <=>  P under (a_max,1, a_max,2)", (cP == GREEN) == P_ff),
        ("not Pr  <=>  P under (a_min,1, a_max,2)", (cP != RED) == P_sf),
        ("Qg  <=>  Q under (a_min,1, a_min,2)", (cQ == GREEN) == Q_sb),
        ("not Qr  <=>  Q under (a_max,1, a_min,2)", (cQ != RED) == Q_fb),
    ]
    counts = {c: int((cP == c).sum()) for c in (GREEN, YELLOW, RED)}
    countsQ = {c: int((cQ == c).sum()) for c in (GREEN, YELLOW, RED)}
    print(f"  {n} random states ({ok.sum()} more than {tol} m from a boundary); "
          f"P g/y/r = {counts[GREEN]}/{counts[YELLOW]}/{counts[RED]}, "
          f"Q g/y/r = {countsQ[GREEN]}/{countsQ[YELLOW]}/{countsQ[RED]}")
    for name, agree in rows:
        bad = int((~agree & ok).sum())
        report(name, bad == 0, f"{bad} disagreements")


def check_random_inputs(rng, n, profiles, tol, report):
    r1, v1, r2, v2 = sample_states(rng, n, tol)
    cP, cQ, gap = margins(r1, v1, r2, v2)
    keep = gap > tol
    r1, v1, r2, v2, cP, cQ = r1[keep], v1[keep], r2[keep], v2[keep], cP[keep], cQ[keep]
    m = r1.size
    t_end = 30.0
    viol = {k: 0 for k in ("Pg", "Pr", "Qg", "Qr")}
    trials = {k: 0 for k in viol}
    for _ in range(profiles):
        u1 = piecewise_inputs(rng, m, t_end, REM.a_min, REM.a_max)
        u2 = piecewise_inputs(rng, m, t_end, EGO.a_min, EGO.a_max)
        P_best, _ = simulate(r1, v1, r2, v2, u1, EGO.a_max, t_end=t_end)
        _, Q_best = simulate(r1, v1, r2, v2, u1, EGO.a_min, t_end=t_end)
        P_any, Q_any = simulate(r1, v1, r2, v2, u1, u2, t_end=t_end)
        for key, mask, bad in (("Pg", cP == GREEN, ~P_best), ("Pr", cP == RED, P_any),
                               ("Qg", cQ == GREEN, ~Q_best), ("Qr", cQ == RED, Q_any)):
            trials[key] += int(mask.sum())
            viol[key] += int((mask & bad).sum())
    print(f"  {m} states x {profiles} random (u1, u2) profiles")
    report("Pg: P for every sampled u1 (ego at a_max,2)", viol["Pg"] == 0, f"{viol['Pg']} of {trials['Pg']} trials failed")
    report("Pr: P for no sampled (u1, u2)", viol["Pr"] == 0, f"{viol['Pr']} of {trials['Pr']} trials achieved P")
    report("Qg: Q for every sampled u1 (ego at a_min,2)", viol["Qg"] == 0, f"{viol['Qg']} of {trials['Qg']} trials failed")
    report("Qr: Q for no sampled (u1, u2)", viol["Qr"] == 0, f"{viol['Qr']} of {trials['Qr']} trials achieved Q")


def check_theorem_1(report):
    """Largest r1 at which some (v1, v2) leaves a gap between Pg and Qg (p1 <= q1)."""
    v1s = np.linspace(REM.v_min, REM.v_max, 61)
    v2s = np.linspace(0, EGO.v_max, 141)

    def gap_exists(r1):
        return any(boundaries(SCN, r1, a, b).p1 <= boundaries(SCN, r1, a, b).q1 for a in v1s for b in v2s)

    lo, hi = 0.0, 300.0
    assert gap_exists(1.0) and not gap_exists(hi)
    for _ in range(30):                                   # bisection on the last failing r1
        mid = 0.5 * (lo + hi)
        if any(gap_exists(r) for r in np.linspace(mid, hi, 8)[:-1]):
            lo = mid
        else:
            hi = mid
    closed = comm_range(SCN)
    report("Theorem 1 range by search vs (20)-(22)", abs(hi - closed) < 0.5,
           f"search {hi:.2f} m, closed form {closed:.2f} m, paper 124 m")


def yellow_fraction(intent, plane):
    """Share of the chart that is yellow in the unified sense, on the Fig. 3/6 axes."""
    ys = np.linspace(-25, 125, 301)
    xs = np.linspace(0, 35, 141) if plane == "v2r2" else np.linspace(-25, 125, 301)
    y = 0
    for x in xs:
        for r2 in ys:
            c = classify(SCN, 50, 28, r2, x, intent) if plane == "v2r2" else classify(SCN, x, 28, r2, 25, intent)
            y += c.unified == YELLOW
    return y / (len(xs) * len(ys))


def check_intent(report):
    for plane, label in (("v2r2", "(v2, r2) plane, v1=28, r1=50"), ("r1r2", "(r1, r2) plane, v1=28, v2=25")):
        a, b = yellow_fraction(None, plane), yellow_fraction(FIG6_INTENT, plane)
        report(f"Theorem 2: intent shrinks yellow, {label}", b <= a, f"{100 * a:.1f}% -> {100 * b:.1f}% of the chart")


def draw_figure(path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap

    cmap = ListedColormap(["#a8d5b5", "#ece16a", "#f2a0a0"])      # green, yellow, red as in the paper
    code = {GREEN: 0, YELLOW: 1, RED: 2}
    fig, axes = plt.subplots(2, 2, figsize=(10, 8.4), constrained_layout=True)
    ys = np.linspace(-25, 125, 301)
    for row, intent in enumerate((None, FIG6_INTENT)):
        bar = "̄" if intent else ""
        # (v2, r2) plane at v1 = 28, r1 = 50  — Fig. 3(c) / 6(c)
        xs = np.linspace(0, 35, 176)
        grid = np.array([[code[classify(SCN, 50, 28, r2, v2, intent).unified] for v2 in xs] for r2 in ys])
        ax = axes[row, 0]
        ax.imshow(grid, origin="lower", extent=(xs[0], xs[-1], ys[0], ys[-1]), aspect="auto", cmap=cmap, vmin=0, vmax=2)
        bs = [boundaries(SCN, 50, 28, v2, intent) for v2 in xs]
        for attr, col, ls in (("p1", "#1f4fd1", "-"), ("p2", "#d11f1f", "-"), ("q1", "black", "-"), ("q2", "#2ca02c", "--")):
            ax.plot(xs, [getattr(b, attr) for b in bs], color=col, ls=ls, lw=1.3, label=f"{attr[0]}{bar}{attr[1]}")
        ax.set(xlim=(0, 35), ylim=(-25, 125), xlabel="v2 [m/s]", ylabel="r2 [m]",
               title=f"{'Fig. 6(c) — with intent' if intent else 'Fig. 3(c) — status only'}:  v1=28 m/s, r1=50 m")
        ax.legend(loc="upper left", fontsize=8)
        # (r1, r2) plane at v1 = 28, v2 = 25  — Fig. 3(f) / 6(f)
        xs = np.linspace(-25, 125, 301)
        grid = np.array([[code[classify(SCN, r1, 28, r2, 25, intent).unified] for r1 in xs] for r2 in ys])
        ax = axes[row, 1]
        ax.imshow(grid, origin="lower", extent=(xs[0], xs[-1], ys[0], ys[-1]), aspect="auto", cmap=cmap, vmin=0, vmax=2)
        xb = xs[xs > 0]
        bs = [boundaries(SCN, r1, 28, 25, intent) for r1 in xb]
        for attr, col, ls in (("p1", "#1f4fd1", "-"), ("p2", "#d11f1f", "-")):
            ax.plot(xb, [getattr(b, attr) for b in bs], color=col, ls=ls, lw=1.3)
        bs = [boundaries(SCN, r1, 28, 25, intent) for r1 in xs]
        for attr, col, ls in (("q1", "black", "-"), ("q2", "#2ca02c", "--")):
            ax.plot(xs, [getattr(b, attr) for b in bs], color=col, ls=ls, lw=1.3)
        ax.add_patch(plt.Rectangle((-25, -25), 25, 25, fill=False, ec="#b00000", lw=1.5))
        ax.set(xlim=(-25, 125), ylim=(-25, 125), xlabel="r1 [m]", ylabel="r2 [m]",
               title=f"{'Fig. 6(f) — with intent' if intent else 'Fig. 3(f) — status only'}:  v1=28 m/s, v2=25 m/s")
    fig.suptitle("Unified conflict charts recomputed from Table I (green: guaranteed decision, "
                 "yellow: depends on remote, red: conflict unavoidable)", fontsize=10)
    fig.savefig(path, dpi=110)
    print(f"  figure written to {path}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--states", type=int, default=4000)
    ap.add_argument("--profiles", type=int, default=16)
    ap.add_argument("--tol", type=float, default=0.1, help="ignore states this close (m) to a boundary")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--figure", default="")
    args = ap.parse_args()
    rng = np.random.default_rng(args.seed)

    results = []

    def report(name, ok, detail):
        results.append(ok)
        print(f"  [{'PASS' if ok else 'FAIL'}] {name}: {detail}")

    t0 = time.time()
    print("1. closed-form sets vs simulated extreme inputs")
    check_extremes(rng, args.states, args.tol, report)
    print("2. quantifiers vs random input histories")
    check_random_inputs(rng, args.states // 4, args.profiles, args.tol, report)
    print("3. Theorem 1 (communication range)")
    check_theorem_1(report)
    print("4. Theorem 2 / Corollary 2 (value of intent)")
    check_intent(report)
    if args.figure:
        print("5. figure")
        draw_figure(args.figure)
    print(f"\nRESULT: {'PASS' if all(results) else 'FAIL'} ({sum(results)}/{len(results)} checks, {time.time() - t0:.0f} s)")
    sys.exit(0 if all(results) else 1)


if __name__ == "__main__":
    main()
