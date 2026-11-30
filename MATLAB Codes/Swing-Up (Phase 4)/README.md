# Acrobot Project — Phase 4 MATLAB Code

**Team:** Bhargav (2025102061), Sreekar (2025102074), Katta Srikaushik (2025102071), Divijat (2025102040)

Requires MATLAB with the Control System Toolbox (`lqr`). Run from inside this `matlab/` folder; it takes about 2 minutes.

## Files

| File | Purpose |
| :--- | :--- |
| `Acrobot_Phase4_Main.m` | LQR at the upright, swing-up runs from three starts (fixed-step RK4, 1 ms, 30 s), plots of angles / energy / torque (`Fig_Phase4_SwingUp.pdf`), and a robustness test from 40 random starts. Set `DO_ROBUST = false` to skip the slowest part. |
| `Acrobot_Phase4_Controller.m` | Hybrid controller, the same law as the Python model: an energy-pumping swing-up through partial feedback linearization, which switches to the Phase 3 LQR when x̃ᵀSx̃ < 5. |
| `Acrobot_Nonlinear_Dynamics.m`, `Acrobot_Linearize.m` | Model and linearization from Phase 1. |

## Expected output

**LQR at E3:** K = [−503.03 −203.89 −218.34 −101.52]

**Swing-up runs**

| Start (from hanging) | First catch | Final deviation from upright |
| :--- | :--- | :--- |
| (3°, 0) | 2.17 s | 0.000° |
| (0.5°, 0) | 1.91 s | 0.000° |
| (−10°, 20°) | 8.74 s | 0.000° |

**Robustness (40 random starts)**

| Gains | Swung up and held |
| :--- | :--- |
| [20 2 3] | 39 of 40 |
| [50 5 10] | 29 of 40 |

The Python/PyBullet value for [50 5 10] is 25 of 40; the swing-up is sensitive to the integrator, but both show the same gap.

## Report figures

Related figures are grouped into one script. Each script adds `../Shared Helpers/` to the path itself, opens every figure on screen, and also saves it as vector PDF + PNG to `Plots/Plots_Matlab/SwingUp/`.

| Script | Figures | Shows | Runtime |
| :--- | :--- | :--- | :--- |
| `Acrobot_SwingUp_Simulations.m` | `SwingUp_Response`, `SwingUp_Recovery` | Swing-up from 3° (first catch 2.17 s); knocked off by a 0.8 rad/s kick at 8 s and re-caught at 9.74 s; phase portrait from (−10°, 20°). | ~30 s |
| `Acrobot_SwingUp_Gain_Study.m` | `SwingUp_Gain_Study` | 144-design gain search, 40-start robustness, success map over (k₁, k₃), saturation study, chosen vs textbook gains. | ~3 min |

Run in MATLAB from this folder by typing the script name, or from a terminal at the repo root (this opens MATLAB with the figures; use `-batch` instead of `-r` to only save the files):

```bash
matlab -r "run('$PWD/MATLAB Codes/Swing-Up (Phase 4)/Acrobot_SwingUp_Simulations.m')"
```

```bash
matlab -r "run('$PWD/MATLAB Codes/Swing-Up (Phase 4)/Acrobot_SwingUp_Gain_Study.m')"
```
