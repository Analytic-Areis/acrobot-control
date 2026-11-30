# Extensions: realism tests and 200-start statistics

Two scripts that test the project's controllers beyond the ideal model. Both use the
controllers exactly as designed in Phases 3–5 and run on all CPU cores. They need the
Phase 2 virtual environment and import from `../phase2`, `../phase3`, `../phase4` and
`../phase5_rl`, so keep this folder next to those.

```bash
../phase2/.venv/bin/python realism_tests.py
```

```bash
../phase2/.venv/bin/python statistics_200.py
```

## `realism_tests.py` → `results_realism.json`, `fig_realism.pdf`

Upright LQR (R = 0.03) and energy swing-up → LQR, with one realistic effect added at a time:

| Effect | Levels |
|---|---|
| sensor noise (all four states), level n: σ = n·0.1° and n·1°/s | 0, 1, 2, 5, 10 |
| sampled control (zero-order hold) | 500, 200, 100, 50, 20 Hz |
| actuator delay | 0, 2, 5, 10, 20 ms |
| viscous joint friction b | 0, 0.05, 0.1, 0.2, 0.5 N m s/rad |
| sensor noise, rates estimated by an extended Kalman filter from the angles | 0, 1, 2, 5, 10 |
| all combined (noise 2, 100 Hz, 5 ms, b = 0.05), without / with the EKF | – |

For each case: swing-up held out of 200 starts (95% Wilson interval) and the largest shoulder tilt from rest that the LQR still holds. "Held" = both angles within 3° of upright during the last second (noise makes a held arm jitter).

Main findings: sampling down to 50 Hz, delay up to 20 ms and light friction barely matter. Unfiltered rate noise is the weak point, because the high-gain LQR turns it into torque noise. Smaller gains and a low-pass filter do not help, but the EKF does.

## `statistics_200.py` → `results_200.json`, `fig_stats.pdf`

The Phase 4 test and the Phase 5 comparison (energy, RL 1 kg, RL random masses and, if `policies/sac_swingup_hold.zip` exists, the hold-reward policy) at five link masses, with 200 starts instead of 40. The first 40 starts are exactly the report's 40, and the script checks that their counts reproduce the published numbers.
