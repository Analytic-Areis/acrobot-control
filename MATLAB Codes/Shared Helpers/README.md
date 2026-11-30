# Shared Helpers

Functions used by the report-figure scripts of every phase (each script adds this folder to the path itself).

| File | Purpose |
| :--- | :--- |
| `Acrobot_Dynamics_Batch.m` | Nonlinear model ẋ = f(x, τ) for many states at once (columns). |
| `Acrobot_RK4_Step.m` | One fixed-step RK4 step, torque held over the step. |
| `Acrobot_Energy.m` | Total energy T + U. |
| `Simulate_Closed_Loop.m` | One closed-loop run (RK4, |τ| ≤ 20 N·m), optional shoulder kick; logs t, x, τ. |
| `Simulate_Batch.m`, `Is_Converged.m`, `ROA_Map.m` | Many saturated full-state-feedback runs at once; the "recovered" test; region-of-attraction grid. |
| `Wrap_Angle.m`, `Break_Wraps.m` | Wrap angles to [−π, π); break plotted lines at the ±180° seam. |
| `Plot_Style.m`, `New_Figure.m`, `Heat_Colormap.m`, `Save_Figure.m` | Common look and colours of the report figures; save as PDF + PNG to `Plots/Plots_Matlab/<group>/`. |
