# Acrobot Project — Phase 2 MATLAB Code

**Team:** Bhargav (2025102061), Sreekar (2025102074), Katta Srikaushik (2025102071), Divijat (2025102040)

Requires MATLAB with the Control System Toolbox. Run from inside this `matlab/` folder; it takes under a minute.

## Files

| File | Purpose |
| :--- | :--- |
| `Acrobot_Phase2_Main.m` | For each equilibrium: poles, zeros, ranks, characteristic polynomial and stability verdict. Nonlinear `ode45` check of growth rates. Single-angle PD test at the upright, with a gain-grid search (saves `Fig_Phase2_PD.pdf`). |
| `Acrobot_Nonlinear_Dynamics.m`, `Acrobot_Linearize.m` | Model and linearization from Phase 1. |

## Expected output (matches the report)

**Stability of each equilibrium**

| Equilibrium | eig(A) | Zeros of G₁ / G₂ | Verdict |
| :--- | :--- | :--- | :--- |
| E1 | ±6.1011j, ±2.2400j | ±2.0519j / ±2.2934j | marginally stable |
| E2 | ±4.3010j, ±3.1775 | ±5.4523 / ±2.7200j | unstable, 1 RHP pole |
| E3 | ±6.1011, ±2.2400 | ±2.0519 / ±2.2934 | unstable, 2 RHP poles |
| E4 | ±4.3010, ±3.1775j | ±5.4523j / ±2.7200 | unstable, 1 RHP pole |

- **Characteristic polynomial:** the s³ and s¹ coefficients are 0 at every equilibrium.
- **Ranks:** controllability rank = 4, and observability rank from q1 alone or from q2 alone = 4.

**Nonlinear check** (growth rate vs largest RHP pole):

| Equilibrium | Measured | Pole | Error |
| :--- | :--- | :--- | :--- |
| E2 | 3.171 | 3.1775 | 0.20% |
| E3 | 6.088 | 6.1011 | 0.21% |
| E4 | 4.300 | 4.3010 | 0.03% |

E1 stays bounded: max |q1| = 10.00° over 20 s, never decaying.

**Upright E3, PD on one angle:** impossible for both angles, because the coefficients have opposite signs.

| Measured angle | Smallest max Re(pole) on the grid | At |
| :--- | :--- | :--- |
| q1 | 0.962 | Kp = −15, Kd = 0 |
| q2 | 2.294 | Kp = 400, Kd = 150 |

## Report figures

Related figures are grouped into one script. Each script adds `../Shared Helpers/` to the path itself, opens every figure on screen, and also saves it as vector PDF + PNG to `Plots/Plots_Matlab/Stability/`.

| Script | Figures | Shows | Runtime |
| :--- | :--- | :--- | :--- |
| `Acrobot_Stability_Analysis.m` | `Stability_Chart`, `OpenLoop_Trajectories`, `Growth_and_Spectrum` | Where each equilibrium sits in the (tr P, det P) plane and the Hessian of U; free response in the (δq₁, δq₂) plane with the unstable eigenvector; growth of a tiny offset vs the RHP pole (E₂ 3.171, E₃ 6.088, E₄ 4.294 1/s) and the E₁ spectrum. | ~30 s |
| `Acrobot_Single_Angle_Feedback.m` | `SingleAngle_PD`, `Observer_LQR` | PD on one angle at E₃ over the (K_p, K_d) plane (never stable) with a nonlinear run; observer + LQR from one angle, largest offset held 1.35° (q₁), 0.26° (q₂), 4.64° (full state). | ~1 min |

Run in MATLAB from this folder by typing the script name, or from a terminal at the repo root (this opens MATLAB with the figures; use `-batch` instead of `-r` to only save the files):

```bash
matlab -r "run('$PWD/MATLAB Codes/Stability (Phase 2)/Acrobot_Stability_Analysis.m')"
```

```bash
matlab -r "run('$PWD/MATLAB Codes/Stability (Phase 2)/Acrobot_Single_Angle_Feedback.m')"
```
