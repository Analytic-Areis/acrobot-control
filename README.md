# Acrobot: Modelling, Stability, Control and Swing-Up

Systems Thinking project. The acrobot is a two-link pendulum with a passive shoulder and a single motor at the elbow (|τ| ≤ 20 N m). We model it, analyse the stability of its four equilibria, design controllers around them, swing it up from hanging and catch it at the top. We also compare the hand-designed swing-up with one learned by reinforcement learning.

**Team:** Bhargav (2025102061), Sreekar (2025102074), Katta Srikaushik (2025102071), Divijat (2025102040)

## Folder structure

```
.
├── Report.pdf                     final report (all phases, organised by topic; single-column, double-spaced)
├── Problem Statement.pdf          project handout
├── Phase1 Helper.pdf              helper document (given model and parameters)
├── Phase Reports
│   ├── Phase1_Report.pdf, Phase1_Report_IEEE.pdf
│   └── Phase2_Report.pdf … Phase5_Report.pdf
├── Simulink Models
│   ├── Acrobot_OpenLoop.slx       open loop: nonlinear plant vs. linear State-Space block
│   ├── Acrobot_SingleAnglePD.slx  PD feedback from one measured angle
│   ├── Acrobot_LQR.slx            full-state LQR (any equilibrium)
│   ├── Acrobot_SwingUp.slx        energy swing-up → LQR catch
│   ├── build_simulink_models.m    builds the four models from script
│   ├── run_simulink_models.m      runs 15 checks (all PASS)
│   ├── make_simulink_figures.m    exports the diagrams and the trajectories (results/*.csv)
│   ├── plot_simulink_results.py   per-case plots (Plots/Plots_Simulink)
│   └── compare_with_python.py     cross-check against the Python model
├── MATLAB Codes
│   ├── Modelling (Phase 1)        Acrobot_Phase1_Main.m: model, equilibria, linearization, linear simulation
│   ├── Stability (Phase 2)        Acrobot_Phase2_Main.m: poles, zeros, ranks, stability, single-angle PD test
│   ├── Control (Phase 3)          Acrobot_Phase3_Main.m: LQR / pole placement / elbow PD, regions of attraction
│   └── Swing-Up (Phase 4)         Acrobot_Phase4_Main.m: swing-up → LQR, 40-start robustness test
├── Python Codes
│   ├── phase2                     PyBullet model + interactive dashboard, stability results
│   ├── phase3                     controller design + dashboard
│   ├── phase4                     swing-up + dashboard, record_dashboard.py (dashboard video)
│   ├── phase5_rl                  RL environment, SAC training, evaluation, trained policies (incl. hold-reward policy)
│   └── extensions                 realism tests (noise, sampling, delay, friction, EKF), 200-start statistics
├── Plots
│   ├── Plots_Matlab               figures from the MATLAB scripts
│   │   ├── Stability, Control, SwingUp
│   ├── Plots_Simulink
│   │   ├── Diagrams               the four block diagrams
│   │   ├── OpenLoop               OpenLoop_E1_JT, OpenLoop_E3_JT
│   │   ├── LQR                    LQR_E3_<2|5.5|7.5>deg_JT / _Torque
│   │   ├── SwingUp                SwingUp_3deg_JT / _Torque, SwingUp_Snapshots
│   │   └── Comparison             Simulink_vs_Python
│   └── Plots_Python               figures from the Python / PyBullet simulations
│       ├── Modelling, Stability, Control, SwingUp, RL (incl. Statistics_200_Starts)
│       ├── Realism                noise, sampling, delay, friction, EKF
│       └── Dashboard              screenshots of the interactive dashboards
└── Videos
    ├── Phase1_Model_and_Equilibria.mp4 … Phase4_SwingUp_2K.mp4   Manim animations
    ├── Phase5_RL_vs_Energy_SwingUp_2K.mp4                         RL vs. energy swing-up
    └── PyBullet_Dashboard_Demo_2K.mp4                             narrated recording of the dashboard
```

Plot names follow `<Controller>_<Case>_<JT|Torque>.png`. JT = joint angles, Torque = elbow motor torque.

## Results at a glance

| Part | Result |
|---|---|
| Equilibria | four with τ = 0: E1 down-down (marginally stable), E2 down-up, E3 up-up, E4 up-down (unstable: 1, 2, 1 RHP poles) |
| One measured angle | PD can never hold the upright (real RHP zero); observer + LQR can, from ≈1.4° only |
| Full-state LQR at E3 | holds ≈6° (shoulder) / 13° (elbow) with 20 N m; the torque limit, not the tuning, sets this |
| Other equilibria | E2 LQR 99.7% of rest positions, E4 LQR 35°/55°, elbow PD stabilises E1 |
| Swing-up → LQR | 39 of 40 random starts, caught at 2.17 s from 3° |
| RL (SAC) swing-up | 40/40, twice as fast; trained on random masses: 40/40 from 0.6 to 1.2 kg |
| Simulink | 15/15 checks pass; agrees with Python to 1e-10° where the torque is smooth |
| Realism | sampling ≥ 50 Hz, delay ≤ 20 ms, light friction barely matter; rate noise is the weak point, fixed largely by an EKF |
| 200 starts | every 40-start conclusion confirmed, 95% intervals ≈ ±5% |
| RL, hold reward | 200/200 held at every link mass from 0.4 to 2.0 kg |

## How to run

**MATLAB** (R2025b, Control System Toolbox): open a folder in `MATLAB Codes` and run its `*_Main.m`. Each folder has the model files it needs.

**Simulink** (Simulink + Control System Toolbox): from `Simulink Models`, run

```matlab
build_simulink_models   % regenerate the four .slx files
run_simulink_models     % 15 checks, all PASS
```

Each model can also be opened and run by hand after setting its workspace inputs (see `Simulink Models/README.md`).

**Python** (Python 3 with `numpy`, `scipy`, `matplotlib`, `pybullet`; plus `stable-baselines3` for RL): create the virtual environment described in `Python Codes/phase2/README.md`, then for example, from `Python Codes/phase4`:

```bash
../phase2/.venv/bin/python acrobot_phase4_sim.py
```

The Python folders import from each other (`phase4` → `phase3` → `phase2`), so keep them side by side. The MATLAB and Simulink files that the Python READMEs mention are in `MATLAB Codes` and `Simulink Models` here.
