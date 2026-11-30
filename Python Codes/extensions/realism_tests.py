"""
Realism tests: how do the controllers cope with things the ideal model leaves out?

The controllers are NOT redesigned: the upright LQR (R = 0.03) and the energy
swing-up -> LQR (gains 20, 2, 3, catch at x~'Sx~ < 5) are used exactly as in the
report. Only the "plant" and the measurement change, one effect at a time:

    noise     Gaussian noise on all four measured states, level n:
              sigma = n x 0.1 deg on the angles, n x 1 deg/s on the rates
    sampling  the controller is computed only every 1/fs s and held in between
              (zero-order hold); 500 Hz is the baseline (every 2 ms step)
    delay     the motor applies the torque computed d ms earlier
    friction  viscous friction b (N m s/rad) at both joints; the shoulder is
              no longer frictionless, so the swing-up must also overcome it
    noise+EKF the same noise on the angles, but the rates are not measured: an extended
              Kalman filter (nominal model) estimates all four states from the angles
    combined  noise level 2 + 100 Hz + 5 ms delay + b = 0.05, without and with the EKF

Two measurements per case:
    swing-up  share of 200 random starts near hanging that are swung up and held
              (40 s, same start spread as Phase 4), with a 95% Wilson interval
    LQR       largest initial shoulder tilt from which the upright LQR still holds
              the arm (starts at rest, 0.25 deg steps)

"Held" = during the last second of the run the true arm stays within 3 deg of upright
(both angles). This ignores the small jitter that measurement noise causes (the LQR has
high gains and passes rate noise straight to the motor) but catches every fall. The jitter
itself is reported as the RMS shoulder rate over the last second of the held runs.

    ../phase2/.venv/bin/python realism_tests.py
Writes results_realism.json and fig_realism.pdf. Every case runs on its own CPU core.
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
for sub in ("phase2", "phase3", "phase4"):
    sys.path.insert(0, os.path.join(HERE, "..", sub))
import acrobot_phase4_design as d4  # noqa: E402

K = np.ravel(d4.K_TOP)
S = d4.S_TOP
GAINS, C_SW, E_TOP, TAU_MAX = d4.SWING_GAINS, d4.C_SWITCH, d4.E_TOP, 20.0
H = 2e-3                                   # integration step = baseline control period (500 Hz)
N_STARTS, T_SWING = 200, 40.0


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def f(X, tau, b=0.0):
    """Project model (1 kg links) with viscous friction b at both joints; X is 4 x N."""
    q1, q2, d1, d2 = X
    c2, s2 = np.cos(q2), np.sin(q2)
    m11, m12, m22 = 2.663 + 2 * c2, 1.33 + c2, 1.33
    h1 = -9.81 * (1.5 * np.sin(q1) + np.sin(q1 + q2)) + s2 * (2 * d1 * d2 + d2 * d2) - b * d1
    h2 = -9.81 * np.sin(q1 + q2) + tau - s2 * d1 * d1 - b * d2
    det = m11 * m22 - m12 * m12
    return np.array([d1, d2, (m22 * h1 - m12 * h2) / det, (m11 * h2 - m12 * h1) / det])


def rk4(X, tau, b):
    k1 = f(X, tau, b); k2 = f(X + H / 2 * k1, tau, b)
    k3 = f(X + H / 2 * k2, tau, b); k4 = f(X + H * k3, tau, b)
    return X + H / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def control(Y, mode):
    """Controller on measured states Y (4 x N). mode 'lqr' = upright LQR only, 'swing' = hybrid."""
    q1, q2, d1, d2 = Y
    e = np.array([wrap(q1 - np.pi), wrap(q2), d1, d2])
    u_lqr = -(K @ e)
    if mode == "lqr":
        return np.clip(u_lqr, -TAU_MAX, TAU_MAX)
    k1, k2, k3 = GAINS
    c2, s2 = np.cos(q2), np.sin(q2)
    m11, m12, m22 = 2.663 + 2 * c2, 1.33 + c2, 1.33
    E = 0.5 * (m11 * d1 * d1 + 2 * m12 * d1 * d2 + m22 * d2 * d2) - 14.715 * np.cos(q1) - 9.81 * np.cos(q1 + q2)
    h1 = -s2 * (2 * d1 * d2 + d2 * d2) + 9.81 * (1.5 * np.sin(q1) + np.sin(q1 + q2))
    h2 = s2 * d1 * d1 + 9.81 * np.sin(q1 + q2)
    v = -k1 * wrap(q2) - k2 * d2 + k3 * d1 * (E - E_TOP)
    u_sw = (m22 - m12 * m12 / m11) * v + h2 - m12 * h1 / m11
    inside = np.einsum("in,ij,jn->n", e, S, e) < C_SW
    return np.clip(np.where(inside, u_lqr, u_sw), -TAU_MAX, TAU_MAX)


class EKF:
    """Extended Kalman filter for many runs at once. Measures only the two angles (noisy);
    estimates all four states with the nominal model (no friction, no delay)."""

    def __init__(self, X, dt, sig_q):
        self.x, self.dt = X.copy(), dt
        n = X.shape[1]
        self.P = np.tile(np.diag([1e-4, 1e-4, 1e-2, 1e-2]), (n, 1, 1))
        self.Q = np.diag([1e-10, 1e-10, 1e-7, 1e-7]) * dt / 2e-3        # model error per step (tuned: 1e-5..1e-7 tried)
        self.Rm = np.eye(2) * max(sig_q, np.radians(0.01)) ** 2

    def step(self, u, y):
        n, dt = self.x.shape[1], self.dt
        # predict: one RK4 step of the nominal model; F from finite differences
        fx = f(self.x, u)
        J = np.empty((n, 4, 4))
        for j in range(4):
            d = np.zeros((4, 1)); d[j] = 1e-6
            J[:, :, j] = ((f(self.x + d, u) - fx) / 1e-6).T
        k1 = fx; k2 = f(self.x + dt / 2 * k1, u); k3 = f(self.x + dt / 2 * k2, u); k4 = f(self.x + dt * k3, u)
        self.x = self.x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        F = np.eye(4)[None] + J * dt
        self.P = F @ self.P @ F.transpose(0, 2, 1) + self.Q
        # update with the measured angles
        innov = wrap(y - self.x[:2])                                    # 2 x n
        Sm = self.P[:, :2, :2] + self.Rm
        G = self.P[:, :, :2] @ np.linalg.inv(Sm)                        # n x 4 x 2
        self.x = self.x + np.einsum("nij,jn->in", G, innov)
        self.P = self.P - G @ self.P[:, :2, :]
        return self.x


def simulate(X0, T, mode, noise=0.0, fs=500.0, delay_ms=0.0, b=0.0, filt_hz=None, ekf=False, seed=0,
             return_jitter=False):
    rng = np.random.default_rng(seed)
    X = np.array(X0, float)
    n = X.shape[1]
    every = max(1, int(round(1.0 / (fs * H))))           # control steps between updates
    lag = int(round(delay_ms * 1e-3 / H))                 # delay in integration steps
    sig = noise * np.array([np.radians(0.1), np.radians(0.1), np.radians(1.0), np.radians(1.0)])[:, None]
    u_hold = np.zeros(n)
    queue = [np.zeros(n)] * lag
    steps = int(round(T / H))
    last = steps - int(round(1.0 / H))                    # start of the last second
    worst = np.zeros(n)                                   # max |angle deviation| in the last second [deg]
    rate_sq = np.zeros(n)
    for i in range(steps):
        if i % every == 0 and ekf:                        # angles only, rates estimated by the EKF
            if i == 0:
                est = EKF(X, every * H, sig[0, 0])
                Y = est.x
            else:
                Y = est.step(u_hold, X[:2] + sig[:2] * rng.standard_normal((2, n)))
            u_hold = control(Y, mode)
        elif i % every == 0:
            Y = X + sig * rng.standard_normal(X.shape) if noise else X.copy()
            if filt_hz:                                   # first-order low-pass on the measured rates
                if i == 0:
                    Yf = Y[2:].copy()
                a = (every * H) / (every * H + 1.0 / (2 * np.pi * filt_hz))
                Yf = Yf + a * (Y[2:] - Yf)
                Y[2:] = Yf
            u_hold = control(Y, mode)
        queue.append(u_hold)
        tau = queue.pop(0)
        X = rk4(X, tau, b)
        X[:, ~np.all(np.isfinite(X), axis=0)] = 0.0       # diverged runs: park them (counted as failed)
        if i >= last:
            dev = np.degrees(np.abs(np.array([wrap(X[0] - np.pi), wrap(X[1])])))
            worst = np.maximum(worst, dev.max(axis=0))
            rate_sq += X[2] ** 2
    held = worst < 3.0
    jitter = np.degrees(np.sqrt(rate_sq / (steps - last)))
    return (held, jitter) if return_jitter else held


def draw(rng, n):
    return np.column_stack([rng.uniform(-0.6, 0.6, n), rng.uniform(-0.6, 0.6, n),
                            rng.uniform(-0.5, 0.5, n), rng.uniform(-0.5, 0.5, n)])


def starts():
    """N_STARTS starts near hanging. The first 40 are exactly the report's 40 (same generator
    and draw sizes as Phase 4 and evaluate.py); the rest come from a second generator."""
    s = draw(np.random.default_rng(0), 40)
    s[:3] = [[0.01, 0, 0, 0], [-0.01, 0, 0, 0], [0.05, 0, 0, 0]]
    if N_STARTS > 40:
        s = np.vstack([s, draw(np.random.default_rng(1), N_STARTS - 40)])
    return s[:N_STARTS].T


def wilson(k, n, z=1.96):
    p = k / n
    c = (p + z * z / (2 * n)) / (1 + z * z / n)
    h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return [round(float(100 * (c - h)), 1), round(float(100 * (c + h)), 1)]


def run_case(task):
    """One case (for the process pool): swing-up from all starts + LQR tilt limit."""
    name, key, lv = task
    kw = dict(COMBINED) if name.startswith("combined") else {key: lv}
    if name.endswith("EKF"):
        kw["ekf"] = True
    ok, jit = simulate(starts(), T_SWING, "swing", return_jitter=True, **kw)
    k = int(ok.sum())
    return dict(swing_held=k, swing_ci=wilson(k, N_STARTS), lqr_max_tilt_deg=lqr_limit(**kw),
                jitter_deg_s=round(float(np.median(jit[ok])), 2) if k else None)


def lqr_limit(**kw):
    tilts = np.arange(0.25, 12.01, 0.25)
    X0 = np.zeros((4, len(tilts)))
    X0[0] = np.pi + np.radians(tilts)
    ok = simulate(X0, 8.0, "lqr", **kw)
    # largest tilt such that every smaller tilt is also held
    bad = np.where(~ok)[0]
    return float(tilts[bad[0] - 1]) if len(bad) and bad[0] > 0 else (0.0 if len(bad) else float(tilts[-1]))


CASES = {
    "noise":    ("noise level n", "noise", [0, 1, 2, 5, 10]),
    "sampling": ("control rate [Hz]", "fs", [500, 200, 100, 50, 20]),
    "delay":    ("delay [ms]", "delay_ms", [0, 2, 5, 10, 20]),
    "friction": ("b [N m s/rad]", "b", [0, 0.05, 0.1, 0.2, 0.5]),
    "noise + EKF": ("noise level n", "noise", [0, 1, 2, 5, 10]),
}
COMBINED = dict(noise=2, fs=100, delay_ms=5, b=0.05)

if __name__ == "__main__":
    t0 = time.time()
    R = {"criterion": "both angles within 3 deg of upright during the last second", "starts": N_STARTS}
    tasks = [(name, key, lv) for name, (label, key, levels) in CASES.items() for lv in levels]
    tasks += [("combined", None, 0), ("combined + EKF", None, 0)]
    with Pool(min(len(tasks), os.cpu_count() or 4)) as pool:          # every case on its own CPU core
        out = dict(zip([(t[0], t[2]) for t in tasks], pool.map(run_case, tasks)))
    for name, (label, key, levels) in CASES.items():
        R[name] = dict(label=label, rows=[dict(level=lv, **out[(name, lv)]) for lv in levels])
        for r in R[name]["rows"]:
            print(f"{name:12s} {r['level']:>6}: swing-up {r['swing_held']:3d}/{N_STARTS} {r['swing_ci']}  "
                  f"LQR holds up to {r['lqr_max_tilt_deg']:.2f} deg  jitter {r['jitter_deg_s']} deg/s")
    for name in ("combined", "combined + EKF"):
        R[name] = dict(setting=COMBINED, **out[(name, 0)])
        print(name, R[name])
    with open(os.path.join(HERE, "results_realism.json"), "w") as fh:
        json.dump(R, fh, indent=1)

    # ------------------------------------------------------------ figure
    plt.rcParams.update({"font.size": 7.5, "font.family": "serif", "axes.grid": True, "grid.alpha": 0.3})
    fig, axs = plt.subplots(2, 5, figsize=(7.6, 3.9), layout="constrained", sharey="row")
    comb = [("combined", "#dc2626", ":"), ("combined + EKF", "#7c3aed", "--")]
    for j, (name, (label, key, levels)) in enumerate(CASES.items()):
        rows = R[name]["rows"]
        x = np.arange(len(levels))
        y = np.array([100 * r["swing_held"] / N_STARTS for r in rows])
        lo = y - np.array([r["swing_ci"][0] for r in rows])
        hi = np.array([r["swing_ci"][1] for r in rows]) - y
        axs[0, j].bar(x, y, 0.6, color="#2563eb", yerr=[lo, hi], capsize=2, error_kw=dict(lw=0.8))
        axs[1, j].plot(x, [r["lqr_max_tilt_deg"] for r in rows], "o-", color="#16a34a", ms=3.5)
        for cn, cc, ls in comb:
            axs[0, j].axhline(100 * R[cn]["swing_held"] / N_STARTS, color=cc, ls=ls, lw=1)
            axs[1, j].axhline(R[cn]["lqr_max_tilt_deg"], color=cc, ls=ls, lw=1)
        axs[0, j].set(ylim=(0, 105), xticks=x, xticklabels=[f"{v:g}" for v in levels], title=name)
        axs[1, j].set(ylim=(0, 7), xticks=x, xticklabels=[f"{v:g}" for v in levels])
        axs[1, j].set_xlabel(label, fontsize=6.5)
    axs[0, 0].set_ylabel("swing-up held [%]\n(200 starts, 95% CI)")
    axs[1, 0].set_ylabel("upright LQR:\nlargest tilt held [deg]")
    from matplotlib.lines import Line2D
    fig.legend([Line2D([], [], color=c, ls=l) for _, c, l in comb],
               [f"all combined{' + EKF' if 'EKF' in n else ''} (noise 2, 100 Hz, 5 ms, b = 0.05)" for n, _, _ in comb],
               loc="outside lower center", ncol=2, fontsize=6.5, frameon=False)
    fig.savefig(os.path.join(HERE, "fig_realism.pdf"))
    print(f"done in {time.time() - t0:.0f} s")
