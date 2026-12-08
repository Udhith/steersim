"""Lesson 5: the main experiment of the paper in Isaac Sim, without a window.

5 robot configurations x 9 paths x 30 seeds (1000-1029) at 0.5 m/s, exactly as in MuJoCo.
For each configuration and path, the 30 seeds run at the same time as 30 robots in one scene. All 30 start at the world
origin and drive through each other: collision filtering lets each robot touch only the ground (common.py,
filter_robot_collisions). An earlier layout with the robots 40 m apart gave results that drifted with the distance from
the origin (up to 19 % too fast at 200 m), so every robot now drives where a single robot would.

    python isaac/lesson05_run_experiment.py --configs pivot --paths straight --seeds 3      # quick test first (a minute or two)
    python isaac/lesson05_run_experiment.py                                                 # everything (hours; not timed)
    python isaac/lesson05_run_experiment.py --resume                                        # continue after a stop

Results: results/isaac/main_isaac.csv, one row per run, same columns as the MuJoCo results/mujoco_reference/main.csv.
"""
import argparse, csv, os, sys, time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from steersim import config as C   # noqa: E402  (pure Python, safe to import before Isaac Sim)

ap = argparse.ArgumentParser()
ap.add_argument("--configs", nargs="+", default=list(C.CONFIGS), choices=list(C.CONFIGS))
ap.add_argument("--paths", nargs="+", default=C.PATHS)
ap.add_argument("--seeds", type=int, default=30, help="how many seeds, starting at 1000")
ap.add_argument("--speed", type=float, default=0.5)
ap.add_argument("--out", default=os.path.join("results", "isaac", "main_isaac.csv"))
ap.add_argument("--resume", action="store_true", help="skip configuration/path pairs already in the output file")
ap.add_argument("--spacing", type=float, default=0.0, help="distance between the robots, m (0 = all at the origin)")
a, _ = ap.parse_known_args()

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import isaacsim.core.experimental.utils.app as app_utils
from isaacsim.core.simulation_manager import SimulationManager
import common as cm
from steersim.episode import Episode
from steersim.paths import REGISTRY

out = a.out if os.path.isabs(a.out) else os.path.join(cm.ROOT, a.out)
os.makedirs(os.path.dirname(out), exist_ok=True)
rows = list(csv.DictReader(open(out))) if (a.resume and os.path.isfile(out)) else []
old = [r for r in rows if float(r.get("spacing") or 40.0) != a.spacing]   # rows without a spacing column used 40 m
if old:                                                                    # never mix two robot layouts in one file
    keep = out[:-4] + f"_spacing{float(old[0].get('spacing') or 40.0):g}m.csv"
    os.replace(out, keep)
    print(f"{len(old)} earlier runs used a different robot layout; moved to {os.path.relpath(keep, cm.ROOT)}; starting afresh")
    rows = []
done = {(r["config"], r["path_key"]) for r in rows}
seeds = C.SEEDS[:a.seeds] if a.seeds <= len(C.SEEDS) else list(range(1000, 1000 + a.seeds))

# Convert every robot URDF to USD first: the importer replaces the open stage, so it must not run mid-experiment.
usd = {}
for cfg in a.configs:
    arch = C.CONFIGS[cfg][0]
    if arch not in usd:
        usd[arch] = cm.urdf_to_usd(arch)


def grid_offsets(n, spacing):
    cols = int(np.ceil(np.sqrt(n)))
    return np.array([[(i % cols) * spacing, (i // cols) * spacing] for i in range(n)])


def save(rows):
    keys = sorted({k for r in rows for k in r})
    with open(out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=keys); w.writeheader(); w.writerows(rows)


jobs = [(cfg, p) for p in a.paths for cfg in a.configs if (cfg, p) not in done]
t_start = time.time()
for n, (cfg, pname) in enumerate(jobs, 1):
    arch, over = C.CONFIGS[cfg]
    usd_path, spec = usd[arch]
    path = REGISTRY[pname]()
    t0 = time.time()
    cm.new_scene(mu=over.get("mu", spec["mu"]), ground_size=max(100.0, 2 * a.spacing * (int(np.ceil(np.sqrt(len(seeds)))) + 2)))
    eps = [Episode(arch, path, a.speed, s, start_offset=over.get("start_offset", True)) for s in seeds]
    fleet = cm.Fleet(spec, usd_path, eps, grid_offsets(len(seeds), a.spacing), tau_max=over.get("tau_max"))
    app_utils.play()
    app.update()
    fleet.configure()
    fleet.start()
    while not fleet.finished:
        SimulationManager.step(steps=fleet.nsub * 50)          # one simulated second at a time
    fleet.stop()
    new = fleet.results(config=cfg, path_key=pname, engine="isaac", spacing=a.spacing)
    app_utils.stop()
    app.update()
    rows += [{k: v for k, v in r.items()} for r in new]
    save(rows)
    ok = sum(bool(r["ok"]) for r in new)
    print(f"[{n}/{len(jobs)}] {cfg:13s} {pname:10s} ok {ok}/{len(new)}   {time.time() - t0:6.0f} s   (total {time.time() - t_start:6.0f} s)", flush=True)

print(f"Done. {len(rows)} runs in {os.path.relpath(out, cm.ROOT)}")
app.close()
