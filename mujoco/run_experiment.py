"""The paper's main experiment in MuJoCo: configurations x paths x seeds at 0.5 m/s, using the settings in
steersim/config.py (CONFIGS), several runs in parallel.

By default it reruns only the configurations whose settings changed after the paper's MuJoCo results were made
(skid and skid_relaxed: start exactly on the path since 6 Dec 2026) and writes a complete results file:

    results/mujoco/main_mujoco.csv  = paper's MuJoCo rows for the unchanged configurations
                                    + new rows for the rerun ones          (column start_offset says which start was used)

    python mujoco/run_experiment.py                                    # skid + skid_relaxed, 9 paths, 30 seeds
    python mujoco/run_experiment.py --configs pivot --paths straight   # any subset
    python mujoco/run_experiment.py --workers 4                        # parallel runs (default: all CPU cores)

results/mujoco_reference/main.csv (the paper's original MuJoCo results) is never changed.
"""
import argparse, csv, os, sys, time
from multiprocessing import Pool

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, 'mujoco'), os.path.join(ROOT, 'robots')]
from steersim import config as C            # noqa: E402
from steersim.paths import REGISTRY         # noqa: E402

REF = os.path.join(ROOT, 'results', 'mujoco_reference', 'main.csv')


def one(job):
    cfg, pname, seed, v = job
    from backend_mujoco import run
    arch, over = C.CONFIGS[cfg]
    phys = {k: over[k] for k in ('tau_max', 'mu') if k in over}
    r = run(arch, REGISTRY[pname](), v, seed, start_offset=over.get('start_offset', True), **phys)
    r.pop('log', None)
    r.update(config=cfg, path_key=pname, engine='mujoco')
    return {k: (bool(x) if hasattr(x, 'dtype') and x.dtype == bool else (float(x) if hasattr(x, 'dtype') else x))
            for k, x in r.items()}


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--configs', nargs='+', default=['skid', 'skid_relaxed'], choices=list(C.CONFIGS))
    ap.add_argument('--paths', nargs='+', default=C.PATHS)
    ap.add_argument('--seeds', type=int, default=30)
    ap.add_argument('--speed', type=float, default=0.5)
    ap.add_argument('--workers', type=int, default=os.cpu_count())
    ap.add_argument('--out', default=os.path.join(ROOT, 'results', 'mujoco', 'main_mujoco.csv'))
    ap.add_argument('--base', default=REF, help="rows kept for every configuration/path not rerun ('' = none)")
    a = ap.parse_args()

    seeds = list(range(1000, 1000 + a.seeds))
    jobs = [(c, p, s, a.speed) for c in a.configs for p in a.paths for s in seeds]
    t0 = time.time(); rows = []
    with Pool(a.workers) as pool:
        for i, r in enumerate(pool.imap(one, jobs), 1):
            rows.append(r)
            if i % 30 == 0 or i == len(jobs):
                print(f'{i}/{len(jobs)} runs   {r["config"]:13s} {r["path_key"]:9s}   {time.time() - t0:6.0f} s', flush=True)
    rerun = {(r['config'], r['path_key']) for r in rows}
    keep = []
    if a.base:
        for r in csv.DictReader(open(a.base)):
            if abs(float(r['v_set']) - a.speed) < 1e-9 and (r['config'], r['path_key']) not in rerun:
                r.setdefault('start_offset', 'True'); r.setdefault('engine', 'mujoco'); keep.append(r)
    allrows = keep + rows
    keys = sorted({k for r in allrows for k in r})
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    with open(a.out, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=keys); w.writeheader(); w.writerows(allrows)
    print(f'{len(rows)} new runs + {len(keep)} kept from {os.path.relpath(a.base, ROOT) if a.base else "-"} '
          f'-> {os.path.relpath(a.out, ROOT)}   ({time.time() - t0:.0f} s)')
    for c in a.configs:
        line = '  '.join(f'{p} {sum(str(r["ok"]) == "True" for r in rows if r["config"] == c and r["path_key"] == p)}/{len(seeds)}'
                         for p in a.paths)
        print(f'{c:13s} {line}')
