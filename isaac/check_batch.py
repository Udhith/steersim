"""Compares an Isaac Sim results file with the paper's MuJoCo results, robot by robot (same seed = same start).

Plain Python (numpy only), no Isaac Sim needed:

    python isaac/check_batch.py results/isaac/verify.csv
    python isaac/check_batch.py results/isaac/main_isaac.csv

For each configuration and path it prints: how often both engines give the same pass/fail verdict, how much the time
to finish differs (the signature of the robot-layout problem found on 6 Dec 2026: robots far from the origin finished
up to 7 s early), and the typical path-following error in each engine.
"""
import argparse, csv, os, statistics as st, sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from steersim.results import mujoco_results_file, same_start   # noqa: E402
ap = argparse.ArgumentParser()
ap.add_argument("isaac", nargs="?", default=os.path.join(ROOT, "results", "isaac", "main_isaac.csv"))
ap.add_argument("--mujoco", default=mujoco_results_file())
ap.add_argument("--max-dt", type=float, default=1.0, help="largest allowed finish-time difference, s")
a = ap.parse_args()

I = list(csv.DictReader(open(a.isaac)))
M = {(r["config"], r["path_key"], r["seed"]): r for r in csv.DictReader(open(a.mujoco))
     if abs(float(r["v_set"]) - 0.5) < 1e-9}
GP = {"pivot": "max_F", "ackermann": "max_R"}       # error at each design's guidance point; others use the midpoint
ok = lambda r: str(r["ok"]) == "True"

pairs = {}
for r in I:
    pairs.setdefault((r["config"], r["path_key"]), []).append(r)
print(f"{len(I)} Isaac Sim runs in {os.path.relpath(a.isaac, ROOT)}"
      + (f" (robot spacing {I[0].get('spacing')} m)" if I and I[0].get("spacing") not in (None, "") else ""))
print(f"{'config':13s}{'path':10s}{'pass M/I':>9s}{'same':>7s} {'finish time, Isaac - MuJoCo (s)':>32s}{'path error M/I (m)':>20s}")
bad = []
for (cfg, p), rs in pairs.items():
    rs = [r for r in rs if same_start(r, M[(cfg, p, r["seed"])])]
    if not rs:
        print(f"{cfg:13s}{p:10s} MuJoCo results used a different start; rerun them with: bash run_paper.sh mujoco"); continue
    ms = [M[(cfg, p, r["seed"])] for r in rs]
    same = sum(ok(x) == ok(y) for x, y in zip(rs, ms))
    both_ok = [(x, y) for x, y in zip(rs, ms) if ok(x) and ok(y)]           # robots that drove the path properly in both
    dts = [float(x["t_end"]) - float(y["t_end"]) for x, y in both_ok]
    k = GP.get(rs[0].get("arch") or cfg, "max_M")
    eM = st.median(float(y[k]) for y in ms); eI = st.median(float(x[k]) for x in rs)
    dt_txt = f"median {st.median(dts):+5.2f}, worst {max(dts, key=abs):+5.2f}" if dts else "(none passed in both)"
    print(f"{cfg:13s}{p:10s}{sum(map(ok, ms)):4d}/{sum(map(ok, rs)):<4d}{same:4d}/{len(rs):<3d} {dt_txt:>27s}{eM:9.3f}/{eI:<7.3f}")
    if dts and max(abs(d) for d in dts) > a.max_dt:
        bad.append(f"{cfg} {p}: finish times differ by up to {max(abs(d) for d in dts):.1f} s")
print()
if bad:
    print("CHECK: " + "; ".join(bad))
    print("(Robots that finish the same path at clearly different times suggest a set-up problem, not physics.)")
    sys.exit(1)
print(f"PASS: every robot that passed in both engines finished within {a.max_dt:g} s of its MuJoCo twin.")
