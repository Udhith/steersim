"""Lesson 3: drive the robot with a fixed command (forward speed v and turn rate omega), with no path to follow.

This shows the two lowest layers of the controller on their own:
  * allocation: (v, omega) -> a speed for each wheel (and steering angles), different for each steering design,
  * the wheel speed PI loop: wheel speed error -> motor torque, limited to tau_max, every 2 ms.

    python isaac/lesson03_drive.py --arch skid --v 0.5 --omega 0.0       # straight
    python isaac/lesson03_drive.py --arch pivot --v 0.5 --omega 0.2      # circle of radius v/omega = 2.5 m
    python isaac/lesson03_drive.py --arch skid --v 0.5 --omega 0.2       # skid steer cannot make this turn at 6.1 N m
    python isaac/lesson03_drive.py --arch skid --omega 0.2 --tau-max 48 --mu 0.5   # the paper's "relaxed" skid steer

What you should see: every second the measured speed and turn rate next to the commanded ones. With enough motor torque
they match after the start ramp. If the motor torque sits at its limit (tau_max) and the turn rate stays low,
the robot cannot produce the turn: that is the skid-steer result of the study.
"""
import argparse, os, sys

ap = argparse.ArgumentParser()
ap.add_argument("--arch", choices=["pivot", "skid", "ackermann", "independent"], default="skid")
ap.add_argument("--v", type=float, default=0.5, help="forward speed, m/s")
ap.add_argument("--omega", type=float, default=0.0, help="turn rate, rad/s (positive = left)")
ap.add_argument("--seconds", type=float, default=12.0)
ap.add_argument("--tau-max", type=float, default=None, help="override the motor torque limit, N m")
ap.add_argument("--mu", type=float, default=None, help="override the tyre-ground friction coefficient")
ap.add_argument("--headless", action="store_true")
a, _ = ap.parse_known_args()

from isaacsim import SimulationApp

app = SimulationApp({"headless": a.headless})

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import isaacsim.core.experimental.utils.app as app_utils
import common as cm
from steersim import config as C
from steersim.controller import Follower, rate_limit


class ConstantCommand:
    """Has the same methods as steersim.episode.Episode, so the Fleet can drive it. Ramps v up at 0.3 m/s^2."""

    def __init__(self, arch, v, omega, seconds):
        self.arch, self.v_cmd, self.om_cmd, self.t_max = arch, v, omega, seconds
        self.fol = Follower(arch, v_set=v); self.t = 0.0; self.done = False; self.steer_prev = {}; self.v = 0.0
        self.log = []

    def start_pose(self):
        return 0.0, 0.0, 0.0

    def control(self, pose, theta):
        self.v = min(self.v_cmd, self.v + 0.3 * C.CTRL_DT)
        om = self.om_cmd * self.v / max(self.v_cmd, 1e-6)          # keep the turn radius constant during the ramp
        w, st = self.fol.allocate(self.v, om, theta)
        st = rate_limit(st, self.steer_prev, C.CTRL_DT); self.steer_prev = st or self.steer_prev
        return w, st

    def after_tick(self, pose, theta, totals):
        self.t += C.CTRL_DT; self.totals = totals
        self.log.append((self.t, *pose, theta, totals[5]))
        self.done = self.t >= self.t_max

    def result(self):
        A = np.array(self.log); k = A[:, 0] > 4.0
        d = np.hypot(np.diff(A[k, 1]), np.diff(A[k, 2])).sum(); dt = A[k, 0][-1] - A[k, 0][0]
        yaw = np.unwrap(A[k, 3])
        return dict(speed=d / dt, turn_rate=(yaw[-1] - yaw[0]) / dt, peak_torque=self.totals[5])


usd_path, spec = cm.urdf_to_usd(a.arch)
cm.new_scene(a.mu if a.mu is not None else spec["mu"])
cmd = ConstantCommand(a.arch, a.v, a.omega, a.seconds)
fleet = cm.Fleet(spec, usd_path, [cmd], offsets=[[0.0, 0.0]], tau_max=a.tau_max)
cm.look_at(eye=[-4.0, -7.0, 6.0], target=[2.0, 1.0, 0.0])

app_utils.play()
app.update()
fleet.configure()
fleet.start()                                     # from now on PhysX calls the Fleet before every 2 ms physics step

print(f"\n{a.arch}: command v = {a.v} m/s, omega = {a.omega} rad/s, torque limit {fleet.tau} N m")
last = -1
while app.is_running() and not fleet.finished:
    app.update()
    if fleet.phase == "run" and int(fleet.t) != last and len(cmd.log) > 51:
        last = int(fleet.t)
        A = np.array(cmd.log[-51:])                                   # last second
        v_meas = np.hypot(A[-1, 1] - A[0, 1], A[-1, 2] - A[0, 2]) / (A[-1, 0] - A[0, 0])
        om_meas = np.unwrap(A[:, 3])[-1] - np.unwrap(A[:, 3])[0]
        u = np.abs(fleet.u[0])
        print(f"  t = {fleet.t:4.1f} s   speed {v_meas:5.2f} m/s (cmd {cmd.v:4.2f})   turn rate {om_meas / (A[-1, 0] - A[0, 0]):6.3f} rad/s"
              f" (cmd {a.omega * cmd.v / max(a.v, 1e-6):6.3f})   wheel torques {np.round(u, 2)} N m")

if fleet.phase == "run":
    r = cmd.result()
    print(f"\nAfter the ramp: speed {r['speed']:.3f} m/s, turn rate {r['turn_rate']:.3f} rad/s, peak wheel torque {r['peak_torque']:.2f} N m")
fleet.stop()
print("Lesson 3 done. Close the window to finish.")
while app.is_running() and not a.headless:
    app.update()
app.close()
