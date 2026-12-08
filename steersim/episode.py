"""One closed-loop run of one robot on one path, written so that any physics engine can drive it.

The physics engine (MuJoCo or Isaac Sim) does three things:
  1. puts the robot at `ep.start_pose()` and lets it settle,
  2. every 20 ms calls `ep.control(pose, theta)` and applies the wheel speed references and steering angles it returns,
     then advances physics 10 steps of 2 ms (running its own wheel PI loop and energy bookkeeping),
  3. calls `ep.after_tick(pose, theta, totals)` and stops when `ep.done` is True or `ep.t >= ep.t_max`.
`ep.result()` then gives exactly the metrics of the MuJoCo study (sim/runner.py).

`totals` = (drive energy, drive net work, tau^2 integral, steering energy, steering net work, peak torque) since the start.
"""
from collections import deque
import numpy as np
from . import config as C
from .controller import Follower, rate_limit


def envelope(A, path, foot=C.FOOT, t0=C.METRIC_START_S):
    """Lateral extent of the robot outline relative to the path over the run: (left, right, total width) in metres."""
    hint = np.zeros(len(foot), int); lo, hi = 0.0, 0.0
    for t, x, y, yaw in A[A[:, 0] > t0][::3, :4]:
        c, s_ = np.cos(yaw), np.sin(yaw)
        for k, (fx, fy) in enumerate(foot):
            px, py = x + fx * c - fy * s_, y + fx * s_ + fy * c
            i = path.nearest(px, py, hint[k]); hint[k] = i
            ey = path.errors(px, py, yaw, i)[0]; lo, hi = min(lo, ey), max(hi, ey)
    return hi, -lo, hi - lo


class Episode:
    def __init__(self, arch, path, v_set=0.5, seed=0, noise=True, ctrl_dt=C.CTRL_DT, follower_kw=None, L=C.L, track=None,
                 start_offset=True):
        """start_offset=False: the robot starts exactly on the path, pointing along it (sensor noise and delay stay on).
        The random start is still drawn, so every other random number of the run is the same as with start_offset=True."""
        self.arch, self.path, self.v_set, self.seed, self.noise = arch, path, v_set, seed, noise
        self.start_offset = start_offset
        self.ctrl_dt, self.L = ctrl_dt, L
        self.gx = C.GUIDE_X[arch]
        self.rng = np.random.default_rng(seed)
        kw = dict(follower_kw or {}); kw.setdefault('L', L)
        if track is not None: kw.setdefault('track', track)
        self.fol = Follower(arch, v_set=v_set, dt=ctrl_dt, **kw)
        rng = self.rng
        # random start: lateral offset and heading offset of the guidance point, relative to the path start
        self.e0 = rng.uniform(-C.START_OFFSET_M, C.START_OFFSET_M)
        self.p0 = np.radians(rng.uniform(-C.START_HEADING_DEG, C.START_HEADING_DEG)) if noise else 0.0
        if not noise or not start_offset: self.e0, self.p0 = 0.0, 0.0
        self.sp, self.sy, self.sb = (C.POSE_NOISE_M, C.YAW_NOISE_RAD, C.THETA_NOISE_RAD) if noise else (0, 0, 0)
        delay = C.DELAY_STEPS if noise else 0
        self.hist = deque(maxlen=delay + 1)
        self.t_max = path.L / max(v_set * 0.5, 0.1) + 20.0
        self.t = 0.0; self.done = False; self.base = None; self.log = []; self.steer_prev = {}
        self.v = 0.0; self.om = 0.0; self.dg = {'remaining': path.L}

    def start_pose(self):
        """Chassis pose (x, y, yaw) of the rear-axle origin at the start, so that the guidance point sits on the offset start."""
        p = self.path; yaw0 = p.th[0] + self.p0
        gxw = p.x[0] - self.e0 * np.sin(p.th[0]); gyw = p.y[0] + self.e0 * np.cos(p.th[0])
        return gxw - self.gx * np.cos(yaw0), gyw - self.gx * np.sin(yaw0), yaw0

    def control(self, pose, theta_true=0.0):
        """pose = true chassis (x, y, yaw). Returns wheel speed references (4,) and a steering command dict."""
        rng = self.rng
        self.hist.append(tuple(pose)); xm, ym, yawm = self.hist[0]
        gxm = xm + self.gx * np.cos(yawm) + rng.normal(0, self.sp); gym = ym + self.gx * np.sin(yawm) + rng.normal(0, self.sp)
        v, om, dg = self.fol.guidance((gxm, gym, yawm + rng.normal(0, self.sy)), self.path)
        th = theta_true + rng.normal(0, self.sb)
        w, st = self.fol.allocate(v, om, th); st = rate_limit(st, self.steer_prev, self.ctrl_dt); self.steer_prev = st or self.steer_prev
        self.v, self.om, self.dg = v, om, dg
        return w, st

    def _point(self, pose, xx):
        x, y, yaw = pose
        return x + xx * np.cos(yaw), y + xx * np.sin(yaw)

    def after_tick(self, pose, theta_true, totals):
        """Call after the 10 physics steps of one control tick. totals: see module docstring."""
        self.t += self.ctrl_dt
        if self.base is None and self.t >= C.METRIC_START_S:          # energy metrics exclude the start-up transient
            self.base = (*totals[:5], len(self.log))
        e = {}
        for nm, xx in (('R', 0.0), ('M', self.L / 2), ('F', self.L)):  # true errors at three reference points
            px, py = self._point(pose, xx); i = self.path.nearest(px, py, self.fol.idx)
            e[nm] = self.path.errors(px, py, pose[2], i)[0]
        self.log.append((self.t, *pose, e['R'], e['M'], e['F'], self.v, self.om, theta_true, totals[0], totals[5]))
        if self.dg['remaining'] < 0.1 and self.v < 0.12:
            self.done = True
        self.totals = totals

    def result(self):
        A = np.array(self.log); p = self.path; tot = self.totals
        res = dict(arch=self.arch, path=p.name, v_set=self.v_set, seed=self.seed, t_end=self.t, completed=bool(self.done),
                   start_offset=bool(self.start_offset))
        if not len(A):
            return res
        k = A[:, 0] > C.METRIC_START_S
        for j, nm in ((4, 'R'), (5, 'M'), (6, 'F')):
            res['rms_' + nm] = float(np.sqrt(np.mean(A[k, j] ** 2))) if k.any() else np.nan
            res['max_' + nm] = float(np.max(np.abs(A[k, j]))) if k.any() else np.nan
        dist = float(np.sum(np.hypot(np.diff(A[:, 1]), np.diff(A[:, 2])))) if len(A) > 1 else 0.0
        b = self.base or (0, 0, 0, 0, 0, 0)
        d8 = float(np.sum(np.hypot(np.diff(A[b[5]:, 1]), np.diff(A[b[5]:, 2])))) if len(A) - b[5] > 1 else 1e-6
        d8 = max(d8, 1e-6)
        res.update(distance=dist,
                   energy_J_per_m=(tot[0] - b[0]) / d8, work_J_per_m=(tot[1] - b[1]) / d8, tau2_per_m=(tot[2] - b[2]) / d8,
                   steer_energy_J_per_m=(tot[3] - b[3]) / d8,
                   total_energy_J_per_m=(tot[0] - b[0] + tot[3] - b[3]) / d8,
                   total_work_J_per_m=(tot[1] - b[1] + tot[4] - b[4]) / d8,
                   peak_tau=tot[5], max_theta_deg=float(np.degrees(np.max(np.abs(A[:, 9])))),
                   e0=float(self.e0), progress=float(p.s[min(self.fol.idx, len(p.s) - 1)] / p.L))
        res['env_left'], res['env_right'], res['env_width'] = envelope(A, p)
        gp = {'pivot': 'F', 'ackermann': 'R'}.get(self.arch, 'M')
        res['ok'] = bool(self.done and res['max_' + gp] <= C.SUCCESS_MAX_ERR and res['max_theta_deg'] < C.SUCCESS_MAX_THETA_DEG)
        return res
