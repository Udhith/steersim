"""Lesson 6: compare the Isaac Sim results with the MuJoCo results, seed by seed.

Plain Python (numpy + matplotlib). Run it in the environment that has matplotlib, for example your MuJoCo project venv:

    python isaac/lesson06_compare.py
    python isaac/lesson06_compare.py --isaac results/isaac/main_isaac.csv --mujoco results/mujoco_reference/main.csv

Writes results/isaac/compare_isaac_mujoco.csv (one row per configuration and path) and
results/isaac/fig_isaac_vs_mujoco.png / .pdf (success rate and road-width envelope, MuJoCo against Isaac Sim).

Both engines used the same 30 seeds, so each Isaac run has a MuJoCo twin with the same start offset and the same noise.
"Agree" = the share of seeds where both engines give the same success/fail verdict.
"""
import argparse, csv, os, sys
from collections import defaultdict
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from steersim import config as C   # noqa: E402
from steersim.results import mujoco_results_file, same_start   # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--isaac", default=os.path.join(ROOT, "results", "isaac", "main_isaac.csv"))
ap.add_argument("--mujoco", default=mujoco_results_file())
ap.add_argument("--out", default=os.path.join(ROOT, "results", "isaac"))
a = ap.parse_args()


def load(fn):
    d = {}
    for r in csv.DictReader(open(fn)):
        if abs(float(r.get("v_set", 0.5)) - 0.5) > 1e-9:
            continue
        d[(r["config"], r["path_key"], int(r["seed"]))] = r
    return d


I, M = load(a.isaac), load(a.mujoco)
pairs = defaultdict(list)
skipped = 0
for key, ri in I.items():
    if key in M:
        if same_start(ri, M[key]):
            pairs[key[:2]].append((ri, M[key]))
        else:
            skipped += 1
if skipped:
    print(f"note: {skipped} runs skipped because the two engines used a different start (random vs on the path)")
if not pairs:
    raise SystemExit("No matching runs. Run lesson05 first, and check that both files use the same configs, paths and seeds.")

ok = lambda r: str(r["ok"]) in ("True", "1", "1.0")
num = lambda r, k: float(r[k]) if r.get(k, "") not in ("", "nan") else np.nan
cols = ["config", "path", "n", "success_mujoco_pct", "success_isaac_pct", "agree_pct", "env_mujoco_m", "env_isaac_m",
        "energy_mujoco_Jpm", "energy_isaac_Jpm", "tau2_mujoco", "tau2_isaac", "max_err_mujoco_m", "max_err_isaac_m"]
table = []
for cfg in C.CONFIGS:
    for p in C.PATHS:
        prs = pairs.get((cfg, p))
        if not prs:
            continue
        gp = {"pivot": "max_F", "ackermann": "max_R"}.get(C.CONFIGS[cfg][0], "max_M")
        si = np.array([ok(i) for i, _ in prs]); sm = np.array([ok(m) for _, m in prs])
        mean = lambda which, k: float(np.nanmean([num(i if which == "i" else m, k) for i, m in prs]))
        table.append(dict(config=cfg, path=p, n=len(prs), success_mujoco_pct=100 * sm.mean(), success_isaac_pct=100 * si.mean(),
                          agree_pct=100 * (si == sm).mean(),
                          env_mujoco_m=mean("m", "env_width"), env_isaac_m=mean("i", "env_width"),
                          energy_mujoco_Jpm=mean("m", "total_energy_J_per_m"), energy_isaac_Jpm=mean("i", "total_energy_J_per_m"),
                          tau2_mujoco=mean("m", "tau2_per_m"), tau2_isaac=mean("i", "tau2_per_m"),
                          max_err_mujoco_m=mean("m", gp), max_err_isaac_m=mean("i", gp)))

os.makedirs(a.out, exist_ok=True)
fn = os.path.join(a.out, "compare_isaac_mujoco.csv")
with open(fn, "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=cols); w.writeheader()
    w.writerows([{k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()} for r in table])

print(f"{'config':13s} {'path':10s} {'n':>3s} {'success M/I %':>15s} {'agree %':>8s} {'envelope M/I m':>16s} {'energy M/I J/m':>16s}")
for r in table:
    print(f"{r['config']:13s} {r['path']:10s} {r['n']:3d} {r['success_mujoco_pct']:7.1f}/{r['success_isaac_pct']:<7.1f} {r['agree_pct']:8.1f} "
          f"{r['env_mujoco_m']:7.2f}/{r['env_isaac_m']:<8.2f} {r['energy_mujoco_Jpm']:7.1f}/{r['energy_isaac_Jpm']:<8.1f}")
print(f"\nwrote {os.path.relpath(fn, ROOT)}")

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError:
    raise SystemExit("matplotlib is not installed here; the table above and the CSV are complete. Run this lesson in your MuJoCo venv for the figure.")

COL = {"pivot": "#0072B2", "ackermann": "#E69F00", "independent": "#009E73", "skid": "#CC79A7", "skid_relaxed": "#7F7F7F"}
LAB = {"pivot": "Pivot bogie", "ackermann": "Ackermann", "independent": "Independent", "skid": "Skid steer", "skid_relaxed": "Skid (relaxed)"}
plt.rcParams.update({"font.size": 8, "axes.spines.top": False, "axes.spines.right": False})
fig, ax = plt.subplots(1, 2, figsize=(7.16, 3.0))
for cfg in C.CONFIGS:
    rs = [r for r in table if r["config"] == cfg]
    if not rs:
        continue
    ax[0].scatter([r["success_mujoco_pct"] for r in rs], [r["success_isaac_pct"] for r in rs], s=18, color=COL[cfg], label=LAB[cfg], alpha=0.8)
    ax[1].scatter([r["env_mujoco_m"] for r in rs], [r["env_isaac_m"] for r in rs], s=18, color=COL[cfg], alpha=0.8)
ax[0].plot([0, 100], [0, 100], "k--", lw=0.8); ax[0].set_xlabel("success, MuJoCo (%)"); ax[0].set_ylabel("success, Isaac Sim (%)")
lim = max(max(r["env_mujoco_m"] for r in table), max(r["env_isaac_m"] for r in table)) * 1.1
ax[1].plot([0.8, lim], [0.8, lim], "k--", lw=0.8); ax[1].set_xscale("log"); ax[1].set_yscale("log")
ax[1].set_xlabel("road-width envelope, MuJoCo (m)"); ax[1].set_ylabel("road-width envelope, Isaac Sim (m)")
ax[0].legend(frameon=False, fontsize=6.5, loc="upper left")
ax[0].set_title("each point = one robot on one path (30 seeds)", fontsize=7)
fig.tight_layout()
for ext in ("png", "pdf"):
    fig.savefig(os.path.join(a.out, f"fig_isaac_vs_mujoco.{ext}"), dpi=300)
print(f"wrote {os.path.relpath(os.path.join(a.out, 'fig_isaac_vs_mujoco.png'), ROOT)}")
