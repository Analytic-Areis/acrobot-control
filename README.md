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
│   └── make_simulink_figures.m    exports the diagrams and the trajectories (results/*.csv)
├── MATLAB Codes
│   ├── Modelling (Phase 1)        Acrobot_Phase1_Main.m: model, equilibria, linearization, linear simulation
│   │                              Acrobot_Linear_vs_Nonlinear.m: report figure
│   ├── Stability (Phase 2)        Acrobot_Phase2_Main.m: poles, zeros, ranks, stability, single-angle PD test
│   │                              Acrobot_Stability_Analysis.m, Acrobot_Single_Angle_Feedback.m: report figures
│   ├── Control (Phase 3)          Acrobot_Phase3_Main.m: LQR / pole placement / elbow PD, regions of attraction
│   │                              Acrobot_LQR_Design_and_Limits.m, Acrobot_Closed_Loop_Responses.m: report figures
│   ├── Swing-Up (Phase 4)         Acrobot_Phase4_Main.m: swing-up → LQR, 40-start robustness test
│   │                              Acrobot_SwingUp_Simulations.m, Acrobot_SwingUp_Gain_Study.m: report figures
│   └── Shared Helpers             batch dynamics, RK4, closed-loop runner, ROA grid, plot style
├── Python Codes
│   ├── acrobot_env.py             RL environment (Gymnasium), RLThenLQR / EnergyThenLQR
│   ├── train.py                   SAC training (nominal, robust random-mass, hold-reward)
│   ├── evaluate.py                40-start & mass-robustness benchmark + PyBullet check
│   ├── check_hold_pybullet.py     PyBullet check of the hold-reward policy
│   ├── policies/                  trained SAC models (sac_swingup*.zip)
│   ├── extensions/                realism_tests.py (noise, delay, friction, EKF) & statistics_200.py
│   └── acrobot_phase{2_sim,3_design,4_design}.py   model, LQR, and swing-up dependencies for RL
├── Plots
│   ├── Plots_Matlab               report figures of Phases 1–4: Modelling, Stability, Control, SwingUp (PDF + PNG)
│   ├── Plots_Simulink
│   │   ├── Diagrams               the four block diagrams
│   │   ├── OpenLoop               OpenLoop_E1_JT, OpenLoop_E3_JT
│   │   ├── LQR                    LQR_E3_<2|5.5|7.5>deg_JT / _Torque
│   │   ├── SwingUp                SwingUp_3deg_JT / _Torque, SwingUp_Snapshots
│   │   └── Simulink_vs_Python.png
│   └── Plots_Python               figures from the Python / PyBullet simulations
│       ├── Modelling, Stability, Control, SwingUp, RL (incl. Statistics_200_Starts)
│       ├── Realism_Noise_Sampling_Delay_Friction.png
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
| One measured angle | PD can never hold the upright (real RHP zero); observer + LQR can, from ≈1.35° only |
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

**Report figures, Phases 1–4** (MATLAB): related figures are grouped into one script each. Every figure opens on screen and is also saved (PDF + PNG) to `Plots/Plots_Matlab/`. Run from the repo root (each command opens MATLAB with the figures; use `-batch` instead of `-r` to only save the files), or open the phase folder in MATLAB and type the script name:

| Phase | Script | Figures |
|---|---|---|
| 1 | `Acrobot_Linear_vs_Nonlinear.m` | Linear_vs_Nonlinear |
| 2 | `Acrobot_Stability_Analysis.m` | Stability_Chart, OpenLoop_Trajectories, Growth_and_Spectrum |
| 2 | `Acrobot_Single_Angle_Feedback.m` | SingleAngle_PD, Observer_LQR |
| 3 | `Acrobot_LQR_Design_and_Limits.m` | LQR_Weight_Selection, Region_of_Attraction |
| 3 | `Acrobot_Closed_Loop_Responses.m` | Upright_LQR_Response, Other_Equilibria |
| 4 | `Acrobot_SwingUp_Simulations.m` | SwingUp_Response, SwingUp_Recovery |
| 4 | `Acrobot_SwingUp_Gain_Study.m` | SwingUp_Gain_Study |

```bash
matlab -r "run('$PWD/MATLAB Codes/Modelling (Phase 1)/Acrobot_Linear_vs_Nonlinear.m')"
matlab -r "run('$PWD/MATLAB Codes/Stability (Phase 2)/Acrobot_Stability_Analysis.m')"
matlab -r "run('$PWD/MATLAB Codes/Stability (Phase 2)/Acrobot_Single_Angle_Feedback.m')"
matlab -r "run('$PWD/MATLAB Codes/Control (Phase 3)/Acrobot_LQR_Design_and_Limits.m')"
matlab -r "run('$PWD/MATLAB Codes/Control (Phase 3)/Acrobot_Closed_Loop_Responses.m')"
matlab -r "run('$PWD/MATLAB Codes/Swing-Up (Phase 4)/Acrobot_SwingUp_Simulations.m')"
matlab -r "run('$PWD/MATLAB Codes/Swing-Up (Phase 4)/Acrobot_SwingUp_Gain_Study.m')"
```

**Simulink** (Simulink + Control System Toolbox): from `Simulink Models`, run

```matlab
build_simulink_models   % regenerate the four .slx files
run_simulink_models     % 15 checks, all PASS
```

Each model can also be opened and run by hand after setting its workspace inputs (see `Simulink Models/README.md`).

**Python (RL)** (Python 3.10+ with `numpy`, `scipy`, `matplotlib`, `pybullet`, `gymnasium`, `stable-baselines3`, `torch`): from `Python Codes`:

```bash
python evaluate.py
```
