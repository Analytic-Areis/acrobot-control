"""
Screen recording of the interactive PyBullet dashboard, made reproducibly.

Drives the real Phase 4 dashboard (it contains every controller of Phases 2-4)
through 12 scenes. Each scene follows the same pattern, with a caption strip
under the window saying what is being done:

    1. press Pause, explain what the next experiment is;
    2. click the equilibrium and controller, type the start offset (step by step);
    3. press Resume and watch; the caption then states the result.

An on-screen cursor clicks and types exactly as a user would. Every frame of
the dashboard window is written to an mp4 (2K, 30 fps). The physics is the same
PyBullet simulation as in the live dashboard, run at real-time speed.

    ../phase2/.venv/bin/python record_dashboard.py            # writes the video
    ../phase2/.venv/bin/python record_dashboard.py --check    # no video: print the outcome of each scene

Needs ffmpeg on the PATH.
"""

import argparse
import os
import subprocess
import sys

import matplotlib
matplotlib.use("Agg")
import numpy as np                                   # noqa: E402
from matplotlib.backends.backend_agg import FigureCanvasAgg   # noqa: E402
from matplotlib.figure import Figure                 # noqa: E402
from matplotlib.patches import Circle, FancyBboxPatch, Polygon   # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import acrobot_phase4_sim as s4                      # noqa: E402

base = sys.modules[s4.s3.acro.__name__]              # phase2 module: holds Dashboard and its clock
FPS, DPI = 30, 190                                   # dashboard 13.5 x 8.2 in at 190 dpi = 2565 x 1558 px
STRIP_IN = 1.0                                       # caption strip under the window [in]
OUT = os.path.join(HERE, "..", "final_submission", "videos", "PyBullet_Dashboard_Demo_2K.mp4")
READ_PLAN = 4.5        # seconds to read "what comes next" while paused
READ_STEP = 1.1        # seconds to read a step caption before the cursor moves
READ_RESULT = 3.0      # extra seconds the result stays on screen
BADGE = {"paused": ("PAUSED", "#d97706"), "setup": ("SETTING UP", "#2563eb"),
         "running": ("RUNNING", "#16a34a"), "result": ("RESULT", "#16a34a"), "info": ("DASHBOARD", "#475569")}


class Clock:
    """Replaces time.perf_counter inside the dashboard so the physics advances exactly 1/FPS per frame."""
    t = 0.0

    @classmethod
    def perf_counter(cls):
        return cls.t


class Recorder:
    def __init__(self, check=False):
        base.time = Clock                            # the dashboard reads time.perf_counter()
        self.check = check
        self.d = d = s4.Phase4Dashboard()
        fig = self.fig = d.fig
        fig.set_dpi(DPI)
        self.W, self.H = fig.canvas.get_width_height()
        # overlay for the mouse cursor and click ripple (pixel coordinates)
        ov = fig.add_axes([0, 0, 1, 1], zorder=100)
        ov.set_xlim(0, self.W)
        ov.set_ylim(0, self.H)
        ov.axis("off")
        ov.patch.set_alpha(0)
        s = 1.35
        self.arrow_shape = s * np.array([(0, 0), (0, -34), (9, -26), (15, -40), (21, -37), (15, -24), (26, -24)])
        self.cursor = Polygon(self.arrow_shape, closed=True, fc="white", ec="black", lw=1.4, zorder=102)
        self.ripple = Circle((0, 0), 0, fill=False, ec="#2563eb", lw=3, zorder=101, alpha=0)
        ov.add_patch(self.cursor)
        ov.add_patch(self.ripple)
        self.pos = np.array([0.55 * self.W, 0.5 * self.H])
        self.ripple_age = None
        # caption strip (its own small figure, stacked under the dashboard frame)
        self.strip_fig = Figure(figsize=(self.W / DPI, STRIP_IN), dpi=DPI, facecolor="#0f172a")
        FigureCanvasAgg(self.strip_fig)
        self.strip_px = None
        self.cap = ("info", "", "")
        self.cap_drawn = None
        self.title = ""
        self.log, self.frames, self.ff = [], 0, None
        if not check:
            os.makedirs(os.path.dirname(OUT), exist_ok=True)
            hs = int(round(STRIP_IN * DPI))
            self.ff = subprocess.Popen(
                ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgba",
                 "-s", f"{self.W}x{self.H + hs}", "-r", str(FPS), "-i", "-",
                 "-vf", "scale=2560:-2:flags=lanczos", "-c:v", "libx264", "-preset", "slow",
                 "-crf", "18", "-pix_fmt", "yuv420p", "-movflags", "+faststart", OUT],
                stdin=subprocess.PIPE)

    # ---------------------------------------------------------------- captions
    def say(self, kind, text, title=None):
        if title is not None:
            self.title = title
        self.cap = (kind, self.title, text)

    def strip(self):
        if self.cap_drawn != self.cap:
            kind, title, text = self.cap
            f = self.strip_fig
            f.clear()
            ax = f.add_axes([0, 0, 1, 1])
            ax.set_xlim(0, 1)
            ax.set_ylim(0, 1)
            ax.axis("off")
            word, col = BADGE[kind]
            ax.add_patch(FancyBboxPatch((0.012, 0.30), 0.105, 0.40, boxstyle="round,pad=0.004,rounding_size=0.02",
                                        fc=col, ec="none", transform=ax.transAxes))
            ax.text(0.0645, 0.50, word, ha="center", va="center", color="white", fontsize=13, weight="bold")
            ax.text(0.132, 0.70, title, ha="left", va="center", color="#94a3b8", fontsize=13, weight="bold")
            ax.text(0.132, 0.32, text, ha="left", va="center", color="white", fontsize=16)
            f.canvas.draw()
            self.strip_px = np.asarray(f.canvas.buffer_rgba()).copy()
            self.cap_drawn = self.cap
        return self.strip_px

    # ---------------------------------------------------------------- frames
    def emit(self, run=True):
        Clock.t += 1.0 / FPS if run else 0.0
        self.d.frame(None)
        self.cursor.set_xy(self.arrow_shape + self.pos)
        if self.ripple_age is not None:
            a = self.ripple_age
            self.ripple.set(center=self.pos, radius=12 + 70 * a, alpha=max(0.0, 0.9 * (1 - a / 0.45)))
            self.ripple_age = a + 1.0 / FPS if a < 0.45 else None
        else:
            self.ripple.set_alpha(0)
        self.frames += 1
        if self.check:
            return
        self.fig.canvas.draw()
        frame = np.asarray(self.fig.canvas.buffer_rgba())
        self.ff.stdin.write(np.vstack([frame, self.strip()]).tobytes())

    def hold(self, sec, run=True):
        for _ in range(int(round(sec * FPS))):
            self.emit(run)

    # ---------------------------------------------------------------- pointer
    @staticmethod
    def centre(ax):
        return np.array(ax.transAxes.transform((0.5, 0.5)))

    def move(self, target, sec=0.8):
        start, n = self.pos.copy(), max(1, int(sec * FPS))
        for k in range(1, n + 1):
            s = k / n
            s = s * s * (3 - 2 * s)                  # ease in/out
            self.pos = start + s * (np.asarray(target) - start)
            self.emit()

    def click(self, target, action=None):
        self.move(target)
        self.ripple_age = 0.0
        if action:
            action()
        self.hold(0.5)

    def radio(self, rb, label, what):
        i = [t.get_text() for t in rb.labels].index(label)
        if rb.value_selected == label:               # already selected: nothing to click
            return
        b = rb._buttons                              # the radio circles are a scatter in axes coordinates
        xy = np.array(b.get_offset_transform().transform(b.get_offsets()[i]))
        self.say("setup", f"{what}: click “{label}”")
        self.hold(READ_STEP)
        self.click(xy, None if rb.value_selected == label else (lambda: rb.set_active(i)))
        self.hold(0.5)

    def type(self, key, value, what):
        """Click a value box, type the value character by character, press Enter."""
        tb = self.d.boxes[key]
        txt = f"{value:g}"
        if self.d.vals[key] == float(value):         # box already shows this value
            return
        self.say("setup", f"{what}: type {txt} and press Enter")
        self.hold(READ_STEP)
        self.click(self.centre(tb.ax))
        self.d.mute = True
        for k in range(len(txt) + 1):
            tb.set_val(txt[:k])
            tb.cursor.set_visible(False)
            self.hold(0.16)
        self.d.mute = False
        self.d.on_text(key, txt)
        self.hold(0.6)

    def pause(self, text):
        """Press Pause (if running) and explain what comes next."""
        if not self.d.paused:
            self.say("paused", "Press Pause to stop the simulation")
            self.hold(READ_STEP)
            self.click(self.centre(self.d.b_pause.ax), self.d.toggle_pause)
        self.say("paused", text)
        self.hold(READ_PLAN)

    def resume(self, watch, sim_sec, result, result_at=0.5):
        """Press Resume and let the physics run for sim_sec simulated seconds (longer on video in
        slow motion); the result caption appears part-way and then stays READ_RESULT s longer."""
        self.say("running", "Press Resume to start")
        self.hold(READ_STEP)
        self.click(self.centre(self.d.b_pause.ax), self.d.toggle_pause)
        self.say("running", watch)
        sec = sim_sec / self.d.vals["speed"]
        self.hold(max(result_at * sec, 3.5))
        self.say("result", result)
        self.hold((1 - result_at) * sec + READ_RESULT)

    # ---------------------------------------------------------------- outcome
    def note(self, scene):
        dq, _ = self.d.sim.deviation()
        self.log.append((scene, self.d.sim.t, np.degrees(dq), self.d.sim.tau))

    def close(self):
        if self.ff:
            self.ff.stdin.close()
            self.ff.wait()
        for scene, t, dq, tau in self.log:
            print(f"{scene:34s} t={t:6.2f} s  dq=({dq[0]:+8.2f}, {dq[1]:+8.2f}) deg  tau={tau:+6.2f}")
        print(f"{self.frames} frames = {self.frames / FPS:.1f} s" + ("" if self.check else f" -> {os.path.relpath(OUT)}"))


def scenes(r):
    d = r.d
    EQ = {1: "E1 down-down", 2: "E2 down-up", 3: "E3 up-up", 4: "E4 up-down"}
    M = d.MODE_LABELS

    def setup(eq, mode, dq1, dq2, joint=None, gains=None):
        r.radio(d.rb_eq, EQ[eq], "Choose the equilibrium")
        r.radio(d.rb_mode, M[mode], "Choose the controller")
        if joint is not None:
            r.radio(d.rb_joint, joint, "Choose the measured angle")
        if gains:
            r.type("kp", gains[0], "Set the PD gain Kp")
            r.type("kd", gains[1], "Set the PD gain Kd")
        r.type("dq1", dq1, "Start offset of the shoulder Δq1(0) in degrees")
        r.type("dq2", dq2, "Start offset of the elbow Δq2(0) in degrees")

    r.say("info", "Left: the PyBullet arm.  Middle: angles and motor torque.  Right: poles and live status.",
          "Acrobot PyBullet dashboard: every controller of the project, run live")
    r.hold(6.0)
    r.pause("Every experiment: pause, choose equilibrium + controller + start, then resume and watch")

    # 1
    r.title = "1 / 12  ·  Hanging (E1), no control"
    r.pause("Next: let the hanging arm go from (20°, −10°) with the motor off (τ = 0)")
    setup(1, 0, 20, -10)
    r.resume("Watch: does the swing grow, shrink or stay the same?  (dashed arm = linear model)", 7,
             "Result: it swings forever at the same size: E1 is only marginally stable (no friction)")
    r.note("E1 open loop")

    # slow motion for the rest of the demo: falls and the swing-up take only about a second
    r.title = "Slow motion"
    r.pause("Falls and the swing-up happen in about one second, so from here on the video runs in slow motion")
    r.type("speed", 0.5, "Set the speed to 0.5× real time")

    # 2
    r.title = "2 / 12  (0.5×)  ·  Upright (E3), no control"
    r.pause("Next: stand the arm upright, tilted by just 1°, motor off")
    setup(3, 0, 1, 0)
    r.resume("Watch how quickly a 1° tilt grows", 3.5,
             "Result: it falls within about a second: the upright has a pole at +6.10 /s", 0.5)
    r.note("E3 open loop")

    # 3
    r.title = "3 / 12  (0.5×)  ·  Upright (E3), PD on one measured angle"
    r.pause("Next: try to balance using only the shoulder angle q1 with PD control (Kp = −15)")
    setup(3, 1, 1, 0, joint="q1 shoulder", gains=(-15, 0))
    r.resume("Watch: can one measured angle hold it?", 4,
             "Result: it falls. No PD gains can work: the measured angle first moves the wrong way (RHP zero)")
    r.note("E3 PD on q1")

    # 4
    r.title = "4 / 12  (0.5×)  ·  Upright (E3), observer + LQR from one angle"
    r.pause("Next: estimate the full state from q1 with an observer, and feed the estimate to an LQR")
    setup(3, 2, 1, 0, joint="q1 shoulder")
    r.resume("Watch: start 1° off upright", 5,
             "Result: held. But only from small tilts: about 1.4° when measuring q1")
    r.note("E3 observer + LQR, 1 deg")

    # 5
    r.title = "5 / 12  (0.5×)  ·  Upright (E3), full-state LQR"
    r.pause("Next: measure all four states and use the LQR designed for the upright; start 5° off")
    setup(3, 3, 5, 0)
    r.resume("Watch the torque plot: the motor hits its ±20 N m limit", 5,
             "Result: held from 5°, but the motor saturates on the way: we are close to the limit")
    r.note("E3 LQR, 5 deg")

    # 6
    r.title = "6 / 12  (0.5×)  ·  Upright (E3), full-state LQR, larger tilt"
    r.pause("Next: the same LQR, but start 7.5° off upright")
    r.type("dq1", 7.5, "Start offset of the shoulder Δq1(0) in degrees")
    r.resume("Watch: 7.5° is past the ~6° limit found in the report", 4,
             "Result: it falls. A 20 N m elbow motor cannot save the arm beyond about 6°")
    r.note("E3 LQR, 7.5 deg")

    # 7
    r.title = "7 / 12  (0.5×)  ·  Upright (E3), pole placement"
    r.pause("Next: compare pole placement (closed-loop poles at −3, −4, −5, −6) from 4°")
    setup(3, 4, 4, 0)
    r.resume("Watch the green closed-loop poles: all in the left half-plane", 5,
             "Result: held, and it settles faster than the LQR, but it saves a smaller range of tilts")
    r.note("E3 pole placement, 4 deg")

    # 8
    r.title = "8 / 12  (0.5×)  ·  Down-up (E2), LQR"
    r.pause("Next: balance link 2 upright on a hanging link 1, starting far away at (60°, 90°)")
    setup(2, 3, 60, 90)
    r.resume("Watch: a large start offset", 5,
             "Result: held. At E2 the LQR recovers almost any rest position (99.7%)")
    r.note("E2 LQR")

    # 9
    r.title = "9 / 12  (0.5×)  ·  Up-down (E4), LQR"
    r.pause("Next: link 1 up, link 2 hanging, start at (20°, 30°)")
    setup(4, 3, 20, 30)
    r.resume("Watch the torque: only a few N m are needed here", 5,
             "Result: held, with a peak torque of about 4.5 N m")
    r.note("E4 LQR")

    # 10
    r.title = "10 / 12  (0.5×)  ·  Hanging (E1), PD on the elbow only"
    r.pause("Next: stop the hanging arm from swinging using only the elbow angle; start 30° off")
    setup(1, 5, 30, 0)
    r.resume("Watch the swing get smaller", 8,
             "Result: the swing dies out; an energy argument (LaSalle) proves it always will", 0.5)
    r.note("E1 elbow PD")

    # 11
    r.title = "11 / 12  (0.5×)  ·  Swing-up → LQR"
    r.pause("Next: start hanging, 3° off, and swing all the way up: the motor must add 49 J")
    setup(1, 6, 3, 0)
    r.resume("Watch: energy pumping first, then the LQR catches it at the top (status turns green)", 8,
             "Result: caught at 2.2 s and held upright (the plots show 180° away from hanging)", 0.4)
    r.note("swing-up -> LQR")

    # 12
    r.title = "12 / 12  (0.5×)  ·  Disturbance"
    r.pause("Next: while it balances, kick the shoulder (+0.8 rad/s)")
    r.say("running", "Press Resume to start")
    r.hold(READ_STEP)
    r.click(r.centre(d.b_pause.ax), d.toggle_pause)
    r.say("running", "Running: it is balancing upright")
    r.hold(2.0)
    r.say("running", "Press Kick shoulder")
    r.hold(READ_STEP)
    r.click(r.centre(d.b_kick.ax), d.sim.kick)
    r.say("running", "Watch: it falls, the swing-up takes over again ...")
    r.hold(7)
    r.say("result", "Result: swung back up and caught again: the hybrid controller retries automatically")
    r.hold(6 + READ_RESULT)
    r.note("after kick")

    r.say("info", "Run it yourself: phase4/acrobot_phase4_sim.py  (Phase 2 and 3 dashboards: acrobot_phase2_sim.py, acrobot_phase3_sim.py)",
          "End of the demonstration")
    r.move(np.array([0.9 * r.W, 0.06 * r.H]), sec=1.0)
    r.hold(7.0)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true", help="run the scenes without writing a video")
    rec = Recorder(check=ap.parse_args().check)
    try:
        scenes(rec)
    finally:
        rec.close()
