"""Lesson 4: the full closed loop on one robot and one path, in the Isaac Sim window.

    python isaac/lesson04_follow_path.py --arch pivot --path slalom --seed 1000
    python isaac/lesson04_follow_path.py --arch ackermann --path uturn1.5 --seed 1000     # Ackermann cannot make this turn
    python isaac/lesson04_follow_path.py --arch independent --path figure8 --realtime 0    # as fast as possible

Every 20 ms the robot measures its own pose (with noise and a 40 ms delay), the path follower picks a speed and turn
rate, the allocation layer turns that into wheel speeds and steering angles, and the wheel PI loop makes motor torques.
Nothing is replayed. The orange line is the path.

At the end the script prints the same metrics as the MuJoCo study, next to the MuJoCo result for the same seed,
and writes the run log to results/isaac/lesson04_<arch>_<path>_<seed>.csv.
"""
import argparse, csv, os, sys, time

ap = argparse.ArgumentParser()
ap.add_argument("--arch", choices=["pivot", "skid", "ackermann", "independent"], default="pivot")
ap.add_argument("--path", default="slalom", help="straight circle5 circle3 scurve corner90 uturn3 uturn1.5 slalom figure8")
ap.add_argument("--seed", type=int, default=1000)
ap.add_argument("--speed", type=float, default=0.5)
ap.add_argument("--realtime", type=float, default=1.0, help="1 = real time, 2 = twice as fast, 0 = as fast as possible")
ap.add_argument("--headless", action="store_true")
a, _ = ap.parse_known_args()

from isaacsim import SimulationApp

app = SimulationApp({"headless": a.headless})

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import isaacsim.core.experimental.utils.app as app_utils
import common as cm
from steersim.episode import Episode
from steersim.paths import REGISTRY
from steersim import config as C
from steersim.results import mujoco_results_file, random_start

path = REGISTRY[a.path]()
usd_path, spec = cm.urdf_to_usd(a.arch)
cm.new_scene(spec["mu"])
cm.draw_path(path)
start_offset = C.CONFIGS.get(a.arch, (a.arch, {}))[1].get("start_offset", True)   # skid: starts on the path
ep = Episode(a.arch, path, a.speed, a.seed, start_offset=start_offset)
fleet = cm.Fleet(spec, usd_path, [ep], offsets=[[0.0, 0.0]])
cx, cy = float(np.mean(path.x)), float(np.mean(path.y)); span = max(np.ptp(path.x), np.ptp(path.y), 6.0)
cm.look_at(eye=[cx, cy - 0.9 * span, 0.8 * span], target=[cx, cy, 0.0])

app_utils.play()
app.update()
fleet.configure()
fleet.start()
print(f"\n{a.arch} on {path.name}, seed {a.seed}: start offset {ep.e0:+.2f} m, {np.degrees(ep.p0):+.1f} deg")

wall0, last = time.time(), -5.0
while app.is_running() and not fleet.finished:
    app.update()
    if a.realtime > 0 and fleet.phase == "run":                      # slow down to real time so you can watch
        ahead = fleet.t / a.realtime - (time.time() - wall0)
        if ahead > 0:
            time.sleep(min(ahead, 0.05))
    elif fleet.phase != "run":
        wall0 = time.time()
    if fleet.t - last >= 5.0 and ep.log:
        last = fleet.t
        t, x, y, yaw, eR, eM, eF = ep.log[-1][:7]
        print(f"  t = {t:5.1f} s   progress {100 * ep.path.s[ep.fol.idx] / ep.path.L:5.1f} %   error at the guidance point "
              f"{ {'pivot': eF, 'ackermann': eR}.get(a.arch, eM):+.3f} m")
fleet.stop()

if not getattr(ep, "log", None):
    print("The window was closed before the robot started driving.")
else:
    r = ep.result()
    keys = ["ok", "completed", "t_end", "max_F", "max_M", "max_R", "env_width", "energy_J_per_m", "tau2_per_m",
            "steer_energy_J_per_m", "max_theta_deg"]
    ref = None
    ref_file = mujoco_results_file()
    if os.path.isfile(ref_file):
        for row in csv.DictReader(open(ref_file)):
            if (row["config"] == a.arch and row["path_key"] == a.path and int(row["seed"]) == a.seed
                    and abs(float(row["v_set"]) - a.speed) < 1e-9 and random_start(row) == start_offset):
                ref = row
    def fmt(z):
        if z is None or z == "":
            return f"{'-':>12s}"
        if isinstance(z, bool) or str(z) in ("True", "False"):
            return f"{str(z):>12s}"
        return f"{float(z):12.3f}"
    print(f"\n{'metric':22s} {'Isaac Sim':>12s} {'MuJoCo':>12s}")
    for k in keys:
        v = r.get(k); m = ref.get(k) if ref else None
        print(f"{k:22s} {fmt(v)} {fmt(m)}")
    out = os.path.join(cm.ROOT, "results", "isaac"); os.makedirs(out, exist_ok=True)
    fn = os.path.join(out, f"lesson04_{a.arch}_{a.path}_{a.seed}.csv")
    with open(fn, "w", newline="") as fh:
        w = csv.writer(fh); w.writerow(["t", "x", "y", "yaw", "err_R", "err_M", "err_F", "v_cmd", "omega_cmd", "theta", "energy", "peak_tau"])
        w.writerows(ep.log)
    print(f"run log written to {os.path.relpath(fn, cm.ROOT)}")

print("Lesson 4 done. Close the window to finish.")
while app.is_running() and not a.headless:
    app.update()
app.close()
