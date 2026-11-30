"""PyBullet check of the hold-reward policy (second simulator, same harness as evaluate.py).

    ../phase2/.venv/bin/python check_hold_pybullet.py
"""
import os

import numpy as np
import pybullet as p
from stable_baselines3 import SAC

import acrobot_env as E

HERE = os.path.dirname(os.path.abspath(__file__))
acro = E.acro
pol = SAC.load(os.path.join(HERE, "policies", "sac_swingup_hold"), device="cpu")
sim = acro.AcrobotSim()
for start in ((3.0, 0.0), (-10.0, 20.0), (25.0, -30.0)):
    sim.configure(1, start, 0, 0, 0, 0)
    c, t_catch = E.RLThenLQR(pol), None
    for i in range(int(round(12 / acro.DT))):
        q, qd = sim.state()
        tau = c(np.r_[q, qd], acro.DT)
        if c.mode == "lqr" and t_catch is None:
            t_catch = i * acro.DT
        p.setJointMotorControl2(sim.robot, 1, p.TORQUE_CONTROL, force=tau, physicsClientId=sim.cid)
        p.stepSimulation(physicsClientId=sim.cid)
    q, qd = sim.state()
    e = E.top_error(np.r_[q, qd])
    print(f"start {start}: first catch {t_catch:.2f} s, end deviation {np.round(np.degrees(e[:2]), 3)} deg")
p.disconnect(sim.cid)
