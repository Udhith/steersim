"""Lesson 1: start Isaac Sim from Python, make a ground and a box, and watch gravity act on it.

    python isaac/lesson01_hello_world.py

What you should see: a window opens (the first time can take 5-10 minutes while shaders compile), an orange box drops
from 2 m and comes to rest on the ground. The terminal prints the box height falling from 2.0 to 0.25 m (half the 0.5 m box).
Close the window to finish.
"""
# 1. The SimulationApp must be created before ANY other Isaac Sim import. It starts the whole Omniverse application.
from isaacsim import SimulationApp

app = SimulationApp({"headless": False})     # False = open a window; True = run without one

# 2. Only now can the rest of Isaac Sim be imported.
import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.objects import Cube, GroundPlane
from isaacsim.core.experimental.prims import GeomPrim, RigidPrim
from isaacsim.core.simulation_manager import SimulationManager

# 3. A "stage" is the USD scene: everything in Isaac Sim is a prim (an object) at a path such as /World/box.
stage_utils.create_new_stage(template="sunlight")            # empty scene with a light and the /World prim
stage_utils.set_stage_up_axis("Z")                           # z up, like the MuJoCo study
stage_utils.set_stage_units(meters_per_unit=1.0)             # metres

GroundPlane("/World/ground")                                 # a flat floor that things can collide with
Cube("/World/box", sizes=0.5, positions=[[0.0, 0.0, 2.0]], colors="orange")   # a 0.5 m box, 2 m up
GeomPrim("/World/box", apply_collision_apis=True)            # give the box a collision shape
box = RigidPrim("/World/box", masses=10.0)                   # make it a 10 kg rigid body, so gravity moves it

# 4. Physics settings: step size and device. 1/60 s is enough for a falling box; the robots use 2 ms.
SimulationManager.setup_simulation(dt=1.0 / 60.0, device="cpu")

# 5. Press "play" and step the application. Each app.update() renders a frame and advances physics.
app_utils.play()
app.update()
for i in range(240):
    app.update()
    if i % 20 == 0:
        pos, _ = box.get_world_poses()                       # Isaac Sim returns Warp arrays; .numpy() turns them into NumPy
        print(f"t = {SimulationManager.get_simulation_time():5.2f} s   box height = {pos.numpy()[0, 2]:.3f} m")

print("Lesson 1 done. Look around the scene (right mouse + WASD), then close the window.")
while app.is_running():
    app.update()
app.close()
