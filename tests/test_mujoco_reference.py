"""Re-runs four of the paper's MuJoCo runs (seed 1000) and compares them with results/mujoco_reference/main.csv.

With mujoco 3.16.0 (the version in requirements-mujoco.txt) the numbers are identical. Other versions give tiny
round-off differences; anything above 1e-6 means your MuJoCo setup does not reproduce the paper.

    python tests/test_mujoco_reference.py
"""
import csv, os, sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, 'mujoco')); sys.path.insert(0, os.path.join(ROOT, 'robots'))
import importlib.metadata as md                     # noqa: E402
from backend_mujoco import run                      # noqa: E402
from steersim.paths import REGISTRY                 # noqa: E402

ref = {(r['config'], r['path_key'], int(r['seed'])): r
       for r in csv.DictReader(open(os.path.join(ROOT, 'results', 'mujoco_reference', 'main.csv')))
       if abs(float(r['v_set']) - 0.5) < 1e-9}
keys = ['env_width', 'energy_J_per_m', 'tau2_per_m', 'max_F', 'max_M', 'max_R']
worst = 0.0
for arch, p in [('pivot', 'slalom'), ('ackermann', 'corner90'), ('skid', 'straight'), ('independent', 'uturn1.5')]:
    r = run(arch, REGISTRY[p](), 0.5, 1000)
    m = ref[(arch, p, 1000)]
    d = max(abs(float(r[k]) - float(m[k])) for k in keys)
    same = str(r['ok']) == str(m['ok'])
    worst = max(worst, d if same else float('inf'))
    print(f'{arch:12s} {p:9s} success {r["ok"]} (paper {m["ok"]})   largest difference {d:.2e}')
print(f'mujoco {md.version("mujoco")}:', 'PASS' if worst < 1e-6 else f'DIFFERENCE {worst:.3e}')
raise SystemExit(0 if worst < 1e-6 else 1)
