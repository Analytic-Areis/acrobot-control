"""
The main swing-up comparisons again, with 200 random starts instead of 40.

Same controllers, same start spread, same "held" test as the report
(within 1 deg and 0.05 rad/s of upright after 30 s), five link masses:

    energy     Phase 4 energy swing-up -> LQR
    rl         SAC policy trained on 1 kg links only
    rl_robust  SAC policy trained on random masses (0.7-1.3 kg) + missing-energy input
    rl_hold    rl_robust, retrained so the catch bonus is paid only if the LQR then
               holds the arm for 1 s (policies/sac_swingup_hold.zip, if present)

Also the Phase 4 test itself (energy swing-up, nominal model, 40 s) with 200 starts, and
energy / rl_robust / rl_hold at 0.4, 1.6, 1.8 and 2.0 kg, far outside every training range.
Every success rate comes with a 95% Wilson interval. The first 40 starts are the
report's 40, so those counts must equal the report's numbers (checked and printed).

    ../phase2/.venv/bin/python statistics_200.py
Writes results_200.json and fig_stats.pdf. Runs on all CPU cores.
"""

import json
import os
import sys
import time
from multiprocessing import Pool

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
RL = os.path.join(HERE, "..", "phase5_rl")
sys.path.insert(0, RL)
sys.path.insert(0, HERE)
import acrobot_env as E                 # noqa: E402
import realism_tests as RT              # noqa: E402  (vectorised energy controller, starts, Wilson interval)

N, H = 200, 2e-3
MASSES = [0.6, 0.8, 1.0, 1.2, 1.4]
POLICIES = {"rl": "sac_swingup", "rl_robust": "sac_swingup_robust", "rl_hold": "sac_swingup_hold"}
CTRLS = ["energy"] + [k for k, f in POLICIES.items() if os.path.exists(os.path.join(RL, "policies", f + ".zip"))]
LABEL = {"energy": "energy swing-up", "rl": "RL, 1 kg only", "rl_robust": "RL, random masses",
         "rl_hold": "RL, random masses + hold reward"}
COL = {"energy": "#2563eb", "rl": "#e46c12", "rl_robust": "#16a34a", "rl_hold": "#7c3aed"}
K, S = np.ravel(E.K_TOP), E.S_TOP


def top_err(X):
    return np.array([RT.wrap(X[0] - np.pi), RT.wrap(X[1]), X[2], X[3]])


def run(task):
    """All starts for one controller and one link mass, vectorised over the starts."""
    ctrl, m, T = task
    import torch
    torch.set_num_threads(1)
    pol = None
    if ctrl != "energy":
        from stable_baselines3 import SAC
        pol = SAC.load(os.path.join(RL, "policies", POLICIES[ctrl]), device="cpu")
        with_energy = pol.observation_space.shape[0] == 7
    X = RT.starts()                                   # 4 x N, first 40 = report's starts
    n = X.shape[1]
    t_since, tau_rl = np.full(n, E.CTRL_DT), np.zeros(n)
    t_catch = np.full(n, np.nan)
    was_lqr, entries = np.zeros(n, bool), np.zeros(n, int)
    for i in range(int(round(T / H))):
        e = top_err(X)
        inside = np.einsum("in,ij,jn->n", e, S, e) < E.C_SWITCH
        if ctrl == "energy":
            tau = RT.control(X, "swing")             # same hybrid rule inside
        else:
            swing = ~inside
            t_since[swing] += H
            need = swing & (t_since >= E.CTRL_DT - 1e-12)
            if need.any():
                obs = E.observe(X[:, need], with_energy).T
                a, _ = pol.predict(obs, deterministic=True)
                tau_rl[need] = np.clip(a[:, 0], -1, 1) * E.TAU_MAX
                t_since[need] = 0.0
            tau = np.where(inside, np.clip(-(K @ e), -E.TAU_MAX, E.TAU_MAX), tau_rl)
        t_catch = np.where(np.isnan(t_catch) & inside, i * H, t_catch)
        entries += inside & ~was_lqr
        was_lqr = inside
        X = E.rk4(X, tau, H, m, m)
    e = top_err(X)
    held = np.all(np.abs(np.degrees(e[:2])) < 1, axis=0) & np.all(np.abs(e[2:]) < 0.05, axis=0)
    k = int(held.sum())
    return dict(held=k, of=n, ci=RT.wilson(k, n), held_first40=int(held[:40].sum()),
                median_catch_s=round(float(np.nanmedian(t_catch[held])), 2) if k else None,
                reached_zone=int((entries > 0).sum()), median_handovers=float(np.median(entries)))


if __name__ == "__main__":
    t0 = time.time()
    RT.N_STARTS = N
    BEYOND = [0.4, 1.6, 1.8, 2.0]                     # far outside every training range
    tasks = [(c, m, 30.0) for c in CTRLS for m in MASSES] + [("energy", 1.0, 40.0)]
    tasks += [(c, m, 30.0) for c in ("energy", "rl_robust", "rl_hold") if c in CTRLS for m in BEYOND]
    with Pool(min(len(tasks), os.cpu_count() or 4)) as pool:
        res = pool.map(run, tasks)
    R = {"starts": N, "criterion": "within 1 deg and 0.05 rad/s of upright at the end (as in the report)"}
    for (c, m, T), r in zip(tasks, res):
        key = "phase4_energy_40s" if T == 40.0 else (f"{c}@{m:g}kg" if m in MASSES else f"beyond:{c}@{m:g}kg")
        R[key] = r
        print(f"{key:22s} held {r['held']:3d}/{N} {r['ci']}  (first 40: {r['held_first40']})  "
              f"catch {r['median_catch_s']}  zone {r['reached_zone']}  hand-overs {r['median_handovers']}")
    # consistency with the report's 40-start numbers
    rep = json.load(open(os.path.join(RL, "results.json")))
    names = {0.6: "mass_minus40", 0.8: "mass_minus20", 1.0: "nominal", 1.2: "mass_plus20", 1.4: "mass_plus40"}
    R["check_first40_vs_report"] = {f"{c}@{m:g}kg": [R[f"{c}@{m:g}kg"]["held_first40"], rep[names[m]][c]["held"]]
                                    for c in CTRLS if c in rep["nominal"] for m in MASSES}
    print("first 40 vs report:", R["check_first40_vs_report"])
    with open(os.path.join(HERE, "results_200.json"), "w") as fh:
        json.dump(R, fh, indent=1)

    plt.rcParams.update({"font.size": 8, "font.family": "serif", "axes.grid": True, "grid.alpha": 0.3})
    fig, ax = plt.subplots(figsize=(7.2, 2.9), layout="constrained")
    w = 0.8 / len(CTRLS)
    for xo in (0, 4):
        ax.axvspan(xo - 0.5, xo + 0.5, color="0.93", zorder=0)
    for j, c in enumerate(CTRLS):
        y = np.array([100 * R[f"{c}@{m:g}kg"]["held"] / N for m in MASSES])
        ci = np.array([R[f"{c}@{m:g}kg"]["ci"] for m in MASSES])
        xs = np.arange(len(MASSES)) + (j - (len(CTRLS) - 1) / 2) * w
        ax.bar(xs, y, w, color=COL[c], label=LABEL[c], yerr=[y - ci[:, 0], ci[:, 1] - y], capsize=1.5,
               error_kw=dict(lw=0.7))
    ax.set_xticks(range(len(MASSES)), [f"{m:g} kg" + (" (correct)" if m == 1.0 else "") for m in MASSES])
    ax.set(ylim=(0, 118), ylabel="held [%] of 200 starts\n(95% CI)", xlim=(-0.5, 4.5),
           xlabel="true link masses (all controllers assume 1 kg; RL policies with random masses practised on 0.7–1.3 kg)")
    ax.set_yticks(range(0, 101, 20))
    ax.legend(fontsize=6.5, ncol=len(CTRLS), loc="upper center")
    fig.savefig(os.path.join(HERE, "fig_stats.pdf"))
    print(f"done in {time.time() - t0:.0f} s")
