"""Watch one run in MuJoCo's own 3D viewer. No NVIDIA GPU needed.

    python mujoco/watch.py --config pivot --path slalom --seed 1000
    python mujoco/watch.py --config ackermann --path uturn1.5            # Ackermann runs wide on the tight U-turn
    python mujoco/watch.py --config skid --path circle3                  # skid steer tries (and fails) to turn
    python mujoco/watch.py --config independent --path figure8 --speedup 4

It is the same closed loop as mujoco/backend_mujoco.py (same controller, sensor noise, delay and metrics), shown while
it happens. The path is the orange line on the ground. When the run ends the simulation stops, so the robot stays where
it finished; close the viewer window to quit. The metrics are printed in the terminal, the same ones as lesson 4.

Viewer controls: left-drag rotates the view, right-drag moves it, scroll zooms, Tab and Shift+Tab hide the side panels.
"""
import argparse, os, sys, time
import numpy as np
import mujoco
import mujoco.viewer

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, 'mujoco')]
from steersim import config as C            # noqa: E402
from steersim.episode import Episode        # noqa: E402
from steersim.paths import REGISTRY         # noqa: E402
from backend_mujoco import Robot            # noqa: E402

GUIDE = {'pivot': 'F', 'ackermann': 'R'}    # guidance point used for scoring; the others use M (chassis midpoint)


def draw_path(scn, path, every=5, width=0.03, z=0.01):
    """Orange capsules along the path, added to the viewer's extra-shapes scene."""
    pts = np.c_[path.x[::every], path.y[::every]]
    if (pts[-1] != (path.x[-1], path.y[-1])).any():
        pts = np.r_[pts, [[path.x[-1], path.y[-1]]]]
    n = min(len(pts) - 1, scn.maxgeom - scn.ngeom)
    rgba = np.array([1.0, 0.55, 0.1, 1.0], np.float32)
    for i in range(n):
        g = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).flatten(), rgba)
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, width,
                             np.array([pts[i, 0], pts[i, 1], z]), np.array([pts[i + 1, 0], pts[i + 1, 1], z]))
        scn.ngeom += 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', choices=list(C.CONFIGS), default='pivot',
                    help='pivot, ackermann, independent, skid or skid_relaxed (as in the paper)')
    ap.add_argument('--path', choices=list(REGISTRY), default='slalom')
    ap.add_argument('--seed', type=int, default=1000)
    ap.add_argument('--speed', type=float, default=0.5, help='set speed, m/s')
    ap.add_argument('--speedup', type=float, default=1.0, help='1 = real time, 4 = four times faster, 0 = as fast as possible')
    a = ap.parse_args()

    arch, over = C.CONFIGS[a.config]
    phys = {k: over[k] for k in ('tau_max', 'mu') if k in over}
    path = REGISTRY[a.path]()
    rb = Robot(arch, **phys)
    ep = Episode(arch, path, a.speed, a.seed, start_offset=over.get('start_offset', True))
    rb.reset(*ep.start_pose())
    print(f'{a.config} on {path.name}, seed {a.seed}: start offset {ep.e0:+.2f} m, {np.degrees(ep.p0):+.1f} deg')

    with mujoco.viewer.launch_passive(rb.m, rb.d) as v:
        draw_path(v.user_scn, path)
        with v.lock():                                   # camera over the middle of the path
            v.cam.lookat[:] = [(path.x.min() + path.x.max()) / 2, (path.y.min() + path.y.max()) / 2, 0.0]
            v.cam.distance = 0.9 * max(np.ptp(path.x), np.ptp(path.y), 6.0) + 3.0
            v.cam.azimuth, v.cam.elevation = 90.0, -50.0
            for _ in range(int(C.SETTLE_S / rb.dt)):     # settle on the suspension, wheels held at zero speed
                rb.step()
            rb.zero()
        v.sync()

        nsub = int(round(C.CTRL_DT / rb.dt)); wall0 = time.time(); last = -5.0
        while v.is_running() and ep.t < ep.t_max and not ep.done:
            w, st = ep.control(rb.pose(), rb.theta())
            rb.w_ref[:] = w; rb.set_steer(st)
            with v.lock():
                for _ in range(nsub):
                    rb.step()
            ep.after_tick(rb.pose(), rb.theta(), rb.totals())
            v.sync()
            if ep.t - last >= 5.0:
                last = ep.t; e = ep.log[-1]
                err = {'R': e[4], 'M': e[5], 'F': e[6]}[GUIDE.get(arch, 'M')]
                print(f'  t = {ep.t:5.1f} s   progress {100 * path.s[ep.fol.idx] / path.L:5.1f} %'
                      f'   error at the guidance point {err:+.3f} m', flush=True)
            if a.speedup > 0:
                ahead = ep.t / a.speedup - (time.time() - wall0)
                if ahead > 0:
                    time.sleep(ahead)

        if ep.log:
            r = ep.result()
            print()
            for k in ('ok', 'completed', 't_end', 'max_F', 'max_M', 'max_R', 'env_width', 'energy_J_per_m',
                      'tau2_per_m', 'steer_energy_J_per_m', 'max_theta_deg'):
                val = r.get(k)
                print(f'{k:22s} {val:>10.3f}' if isinstance(val, (float, np.floating)) else f'{k:22s} {str(val):>10s}')
            print('\nThe run is over and the robot stays where it finished. Close the viewer window to quit.')
        while v.is_running():                            # keep the window open; physics is no longer stepped
            v.sync(); time.sleep(0.05)


if __name__ == '__main__':
    main()
