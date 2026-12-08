"""Paper figure: the Isaac Sim (PhysX) cross-check of the MuJoCo main experiment.

    python isaac/paper_figure_crosscheck.py [--out folder]

(a) pass count out of 30 per design and path, MuJoCo vs Isaac Sim, cells shaded by agreement;
(b) mean road-width envelope per design and path, Isaac Sim against MuJoCo.
Reads results/isaac_reference/main_isaac.csv and results/mujoco/main_mujoco.csv. Colours and fonts follow the paper's
other figures (Okabe-Ito colours); marker shapes repeat the design identity for colour-blind readers.
"""
import argparse, csv, os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ap = argparse.ArgumentParser()
ap.add_argument('--isaac', default=os.path.join(ROOT, 'results', 'isaac_reference', 'main_isaac.csv'))
ap.add_argument('--mujoco', default=os.path.join(ROOT, 'results', 'mujoco', 'main_mujoco.csv'))
ap.add_argument('--out', default=os.path.join(ROOT, 'results', 'isaac_reference'))
a = ap.parse_args()

CFG = ['pivot', 'ackermann', 'independent', 'skid', 'skid_relaxed']
LAB = {'pivot': 'Pivot bogie', 'ackermann': 'Ackermann', 'independent': 'Independent', 'skid': 'Skid steer*',
       'skid_relaxed': 'Skid (relaxed)*'}
COL = {'pivot': '#0072B2', 'ackermann': '#E69F00', 'independent': '#009E73', 'skid': '#CC79A7', 'skid_relaxed': '#7F7F7F'}
MK = {'pivot': 'o', 'ackermann': 's', 'independent': '^', 'skid': 'D', 'skid_relaxed': 'v'}
PATHS = ['straight', 'circle5', 'circle3', 'scurve', 'corner90', 'uturn3', 'uturn1.5', 'slalom', 'figure8']
plt.rcParams.update({'font.size': 8, 'axes.labelsize': 8, 'legend.fontsize': 6.5, 'xtick.labelsize': 7, 'ytick.labelsize': 7,
                     'axes.spines.top': False, 'axes.spines.right': False, 'savefig.dpi': 300, 'pdf.fonttype': 42,
                     'font.family': 'DejaVu Sans'})

load = lambda fn: {(r['config'], r['path_key'], r['seed']): r for r in csv.DictReader(open(fn))
                   if abs(float(r['v_set']) - 0.5) < 1e-9}
I, M = load(a.isaac), load(a.mujoco)
ok = lambda r: r['ok'] == 'True'
npass = {}; env = {}
for c in CFG:
    for p in PATHS:
        ks = [k for k in I if k[0] == c and k[1] == p and k in M]
        npass[c, p] = (sum(ok(M[k]) for k in ks), sum(ok(I[k]) for k in ks), len(ks))
        env[c, p] = (np.mean([float(M[k]['env_width']) for k in ks]), np.mean([float(I[k]['env_width']) for k in ks]),
                     all(ok(M[k]) and ok(I[k]) for k in ks))

fig, (ax, bx) = plt.subplots(1, 2, figsize=(7.16, 2.55), gridspec_kw=dict(width_ratios=[1.3, 1]))
# (a) agreement grid
SH = {'pass': '#D9D9D9', 'fail': '#FFFFFF', 'differ': '#D55E00'}
for i, c in enumerate(CFG):
    for j, p in enumerate(PATHS):
        m, s, n = npass[c, p]
        kind = 'differ' if m != s else ('pass' if m == n else ('fail' if m == 0 else 'pass'))
        ax.add_patch(plt.Rectangle((j - 0.5, i - 0.5), 1, 1, facecolor=SH[kind], edgecolor='white', lw=2))
        ax.text(j, i, f'{m}/{s}', ha='center', va='center', fontsize=5.8, color='white' if kind == 'differ' else '#222222',
                fontweight='bold' if kind == 'differ' else 'normal')
ax.set_xlim(-0.5, len(PATHS) - 0.5); ax.set_ylim(len(CFG) - 0.5, -0.5)
ax.set_xticks(range(len(PATHS))); ax.set_xticklabels(PATHS, rotation=35, ha='right')
ax.set_yticks(range(len(CFG))); ax.set_yticklabels([LAB[c] for c in CFG])
ax.tick_params(length=0); [s.set_visible(False) for s in ax.spines.values()]
ax.set_title('(a) runs passed out of 30, MuJoCo / Isaac Sim', fontsize=7.5, loc='left')
ax.legend(handles=[Patch(facecolor=SH['pass'], label='both pass'), Patch(facecolor=SH['fail'], edgecolor='#BBBBBB', label='both fail'),
                   Patch(facecolor=SH['differ'], label='engines differ')],
          loc='upper center', bbox_to_anchor=(0.5, -0.33), ncol=3, frameon=False)
# (b) road-width envelope per path, both engines (MuJoCo filled, Isaac Sim hollow)
dx = {c: o for c, o in zip(CFG, np.linspace(-0.32, 0.32, len(CFG)))}
for c in CFG:
    for j, p in enumerate(PATHS):
        em, ei, _ = env[c, p]
        bx.plot([j + dx[c] - 0.06, j + dx[c] + 0.06], [em, ei], color=COL[c], lw=0.6, zorder=2)
        bx.scatter(j + dx[c] - 0.06, em, s=14, marker=MK[c], facecolor=COL[c], edgecolor=COL[c], lw=0.7, zorder=3)
        bx.scatter(j + dx[c] + 0.06, ei, s=14, marker=MK[c], facecolor='white', edgecolor=COL[c], lw=0.8, zorder=3)
    bx.scatter([], [], s=18, marker=MK[c], facecolor=COL[c], edgecolor=COL[c], label=LAB[c])
bx.scatter([], [], s=18, marker='o', facecolor='#555555', edgecolor='#555555', label='MuJoCo')
bx.scatter([], [], s=18, marker='o', facecolor='white', edgecolor='#555555', label='Isaac Sim')
bx.set_yscale('log'); bx.set_ylim(0.8, 30)
bx.yaxis.set_major_locator(matplotlib.ticker.FixedLocator([1, 2, 5, 10, 20]))
bx.yaxis.set_major_formatter(matplotlib.ticker.FuncFormatter(lambda v, _: f'{v:g}'))
bx.yaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())
bx.set_xticks(range(len(PATHS))); bx.set_xticklabels(PATHS, rotation=35, ha='right')
bx.set_xlim(-0.6, len(PATHS) - 0.4)
for j in range(len(PATHS) - 1):
    bx.axvline(j + 0.5, color='#EEEEEE', lw=0.6, zorder=0)
bx.set_ylabel('road-width envelope, m')
bx.set_title('(b) mean envelope per path', fontsize=7.5, loc='left')
bx.legend(loc='upper center', bbox_to_anchor=(0.5, -0.30), ncol=4, frameon=False, handletextpad=0.2, columnspacing=0.8)
fig.tight_layout(w_pad=1.5)
os.makedirs(a.out, exist_ok=True)
for ext in ('pdf', 'png'):
    fn = os.path.join(a.out, f'fig01_two_engines.{ext}'); fig.savefig(fn, bbox_inches='tight'); print('wrote', fn)
