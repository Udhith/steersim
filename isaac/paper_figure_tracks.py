"""Paper figures: where the robots actually drove (seed 1000), MuJoCo and Isaac Sim.

    python isaac/paper_figure_tracks.py [--out folder]

fig02_tracks:       robot tracks on uturn1.5, slalom, figure8 and corner90 for the pivot bogie, Ackermann and independent
                    steering. Solid = MuJoCo (recomputed here with mujoco/backend_mujoco.py), dashed = Isaac Sim.
fig03_error_vs_time: guidance-point cross-track error over time on the S-curve and the slalom.

Isaac Sim tracks are the lesson-4 run logs (lesson04_<arch>_<path>_1000.csv) made by `bash run_paper.sh tracks`.
They are read from results/isaac_reference/tracks/ or, failing that, results/isaac/. Missing logs are simply not drawn.
"""
import argparse, os, sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, 'mujoco'), os.path.join(ROOT, 'robots')]
from steersim.paths import REGISTRY                 # noqa: E402
from steersim import config as C                    # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('--out', default=os.path.join(ROOT, 'results', 'isaac_reference'))
ap.add_argument('--isaac-dirs', nargs='+', default=[os.path.join(ROOT, 'results', 'isaac_reference', 'tracks'),
                                                    os.path.join(ROOT, 'results', 'isaac')])
a = ap.parse_args()

R3 = ['pivot', 'ackermann', 'independent']
COL = {'pivot': '#0072B2', 'ackermann': '#E69F00', 'independent': '#009E73'}
LAB = {'pivot': 'Pivot bogie', 'ackermann': 'Ackermann', 'independent': 'Independent'}
ERR = {'pivot': 6, 'ackermann': 4}          # log columns: t x y yaw err_R err_M err_F ...; guidance point per design
plt.rcParams.update({'font.size': 8, 'axes.labelsize': 8, 'axes.titlesize': 8, 'legend.fontsize': 7, 'xtick.labelsize': 6,
                     'ytick.labelsize': 6, 'axes.spines.top': False, 'axes.spines.right': False, 'savefig.dpi': 300,
                     'pdf.fonttype': 42, 'font.family': 'DejaVu Sans'})
W2 = 7.16


def mujoco_log(arch, pname, cache={}):
    if (arch, pname) not in cache:
        from backend_mujoco import run
        over = C.CONFIGS.get(arch, (arch, {}))[1]
        cache[arch, pname] = run(arch, REGISTRY[pname](), 0.5, 1000, start_offset=over.get('start_offset', True))['log']
    return cache[arch, pname]


def isaac_log(arch, pname):
    for d in a.isaac_dirs:
        fn = os.path.join(d, f'lesson04_{arch}_{pname}_1000.csv')
        if os.path.isfile(fn):
            return np.genfromtxt(fn, delimiter=',', skip_header=1)
    return None


found = []
fig, axs = plt.subplots(1, 4, figsize=(W2, 2.4), gridspec_kw=dict(width_ratios=[1, 1.9, 1.3, 0.9]))
for ax, pn in zip(axs, ['uturn1.5', 'slalom', 'figure8', 'corner90']):
    path = REGISTRY[pn]()
    ax.plot(path.x, path.y, color='#222222', ls=':', lw=0.8)
    for arch in R3:
        L = mujoco_log(arch, pn)
        ax.plot(L[:, 1], L[:, 2], color=COL[arch], lw=1.0)
        I = isaac_log(arch, pn)
        if I is not None:
            ax.plot(I[:, 1], I[:, 2], color=COL[arch], lw=1.0, ls=(0, (3, 1.5)), alpha=0.9); found.append(f'{arch}/{pn}')
    ax.set_aspect('equal' if pn != 'slalom' else 'auto'); ax.set_title(pn); ax.set_xlabel('x, m')
axs[0].set_ylabel('y, m')
handles = [Line2D([], [], color=COL[c], lw=1.2, label=LAB[c]) for c in R3]
handles += [Line2D([], [], color='#555555', lw=1.0, label='MuJoCo'),
            Line2D([], [], color='#555555', lw=1.0, ls=(0, (3, 1.5)), label='Isaac Sim'),
            Line2D([], [], color='#222222', lw=0.8, ls=':', label='path')]
fig.tight_layout()
fig.legend(handles=handles, frameon=False, ncol=6, loc='lower center', bbox_to_anchor=(0.5, -0.07))
os.makedirs(a.out, exist_ok=True)
for ext in ('pdf', 'png'):
    fig.savefig(os.path.join(a.out, f'fig02_tracks.{ext}'), bbox_inches='tight')

fig, axs = plt.subplots(1, 2, figsize=(W2, 2.0))
for ax, pn in zip(axs, ['scurve', 'slalom']):
    for arch in R3:
        col = ERR.get(arch, 5)
        L = mujoco_log(arch, pn)
        ax.plot(L[:, 0], 100 * L[:, col], color=COL[arch], lw=1.0)
        I = isaac_log(arch, pn)
        if I is not None:
            ax.plot(I[:, 0], 100 * I[:, col], color=COL[arch], lw=1.0, ls=(0, (3, 1.5)), alpha=0.9); found.append(f'{arch}/{pn}')
    ax.axvline(8, color='0.6', lw=0.6, ls=':'); ax.set_xlabel('time, s'); ax.set_ylabel('cross-track error, cm'); ax.set_title(pn)
fig.tight_layout()
fig.legend(handles=handles[:5], frameon=False, ncol=5, loc='lower center', bbox_to_anchor=(0.5, -0.09))
for ext in ('pdf', 'png'):
    fig.savefig(os.path.join(a.out, f'fig03_error_vs_time.{ext}'), bbox_inches='tight')
print('wrote fig02_tracks and fig03_error_vs_time in', a.out)
print('Isaac Sim logs drawn:', ', '.join(sorted(set(found))) or 'none')
