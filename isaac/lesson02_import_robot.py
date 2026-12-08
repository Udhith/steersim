"""Lesson 2: turn the robot's URDF into USD, put it on the ground, and check that Isaac Sim sees the same robot as MuJoCo.

    python isaac/lesson02_import_robot.py --arch pivot
    python isaac/lesson02_import_robot.py --arch ackermann --force      # --force re-imports after you change the URDF

What you should see:
  * a table of the robot's joints (DOFs) with the motor settings PhysX actually received,
  * total mass about 132.2 kg (Ackermann 132.8, independent 133.4: the steering knuckles add 0.3 kg each),
  * the robot standing still; its height settles near the MuJoCo value printed for comparison.
Close the window to finish.
"""
import argparse, os, sys

ap = argparse.ArgumentParser()
ap.add_argument("--arch", choices=["pivot", "skid", "ackermann", "independent"], default="pivot")
ap.add_argument("--load-kg", type=float, default=100.0)
ap.add_argument("--force", action="store_true", help="convert the URDF again even if the USD already exists")
ap.add_argument("--headless", action="store_true")
a, _ = ap.parse_known_args()

from isaacsim import SimulationApp

app = SimulationApp({"headless": a.headless})

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import isaacsim.core.experimental.utils.app as app_utils
import common as cm
from steersim.episode import Episode
from steersim.paths import straight

# Settled chassis height (m) and arm angle (deg) after 2 s in MuJoCo, for comparison.
MUJOCO_REF = {"pivot": (0.3027, -1.43), "skid": (0.3028, -1.38), "ackermann": (0.3028, -1.38), "independent": (0.3026, -1.31)}

usd_path, spec = cm.urdf_to_usd(a.arch, a.load_kg, force=a.force)   # 1. URDF -> USD (done once, then reused)
cm.new_scene(spec["mu"])                                              # 2. ground, light, physics scene
ep = Episode(a.arch, straight(), noise=False)                         # only used here for the start pose
fleet = cm.Fleet(spec, usd_path, [ep], offsets=[[0.0, 0.0]])          # 3. add one robot to the stage
cm.look_at(eye=[-3.0, -4.0, 2.5], target=[0.5, 0.0, 0.2])

app_utils.play()                                                      # 4. physics starts; the robot now exists in PhysX
app.update()
fleet.configure()                                                     # 5. motors, springs, servos, joint friction
print(f"\n{spec['name']}: degrees of freedom (joints) and motor settings as PhysX holds them")
fleet.print_setup()

print("\nCollision shapes and their friction material (each wheel should show /World/Physics/tyre_ground):")
cm.report_collision_materials(fleet.paths[0])

arm_idx = fleet.ai
print("\nWatching the robot settle on its springs (wheels free, no motor torque):")
# Read the robot from inside the physics step, as the Fleet does. (Read between app.update() calls, the values can be
# the stale USD copy instead of PhysX's: the first version of this lesson printed a robot that never moved.)
seen = []
def watch(dt, context):
    p, _ = fleet.art.get_world_poses()
    q = fleet.art.get_dof_positions().numpy()[0]
    seen.append((len(seen) * dt, float(p.numpy()[0, 2]), np.degrees(q[arm_idx]) if len(arm_idx) else np.zeros(0)))
cb = cm.SimulationManager.register_callback(watch, event=cm.SimulationEvent.PHYSICS_PRE_STEP)
next_print = 0.0
for _ in range(5000):                          # 2 simulated seconds; the limit only guards against a physics stall
    if seen and seen[-1][0] >= 2.0:
        break
    app.update()
    while seen and seen[-1][0] >= next_print - 1e-9 and next_print <= 2.0:
        t, z, arms = min(seen, key=lambda r: abs(r[0] - next_print))
        print(f"  t = {t:4.2f} s: chassis height {z:.4f} m, arm angles {np.round(arms, 2)} deg")
        next_print += 0.5
cm.SimulationManager.deregister_callback(cb)
if not seen:
    print("  PhysX never stepped: check that the timeline is playing (app_utils.play()).")
zr, ar = MUJOCO_REF[a.arch]
print(f"MuJoCo after 2 s: chassis height {zr:.4f} m, arm angles {ar:.2f} deg. A difference of a few millimetres is fine.")

print("\nLesson 2 done. Close the window to finish.")
while app.is_running() and not a.headless:
    app.update()
app.close()
