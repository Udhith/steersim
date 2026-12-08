"""MuJoCo version of the experiment, rewritten on top of steersim.episode so it shares every line of control and metric code
with the Isaac Sim version. Used to check that the refactor reproduces the original study exactly.

    python mujoco/backend_mujoco.py --arch pivot --path slalom --seed 1000
"""
import argparse, importlib.util, os, sys
import numpy as np
import mujoco

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from steersim import config as C
from steersim.episode import Episode
from steersim.paths import REGISTRY


def builder():
    spec = importlib.util.spec_from_file_location('bc', os.path.join(ROOT, 'robots', 'chassis', 'build_chassis_nov2026.py'))
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod); return mod


def builder_args(arch, tau_max=None, mu=None, load_kg=None, track=None, extra=()):
    a = ['--arch', arch, '--preset', 'bare100']
    if tau_max is not None: a += ['--tau-max', str(tau_max)]
    if mu is not None: a += ['--mu', str(mu)]
    if load_kg is not None: a += ['--load-kg', str(load_kg)]
    if track is not None: a += ['--track', str(track)]
    return a + list(extra)


def make_model(arch, **kw):
    bc = builder(); a = bc.parse(builder_args(arch, **kw))
    xml, _ = bc.build(a) if arch == 'pivot' else bc.build_conv(a)
    return mujoco.MjModel.from_xml_string(xml)


class Robot:
    """Wheel PI speed loops (Kp 3, Ki 10) -> motor torque limited to tau_max; steering by position actuators."""
    def __init__(self, arch, Kp=C.WHEEL_KP, Ki=C.WHEEL_KI, **kw):
        self.arch = arch; self.m = make_model(arch, **kw); self.d = mujoco.MjData(self.m); m = self.m
        J = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n); self.J = J
        self.vj = [m.jnt_dofadr[J(n)] for n in ('front_L_j', 'front_R_j', 'wheel_L_j', 'wheel_R_j')]
        self.act = {m.actuator(i).name: i for i in range(m.nu)}
        self.tau = float(m.actuator_ctrlrange[0, 1]); self.Kp, self.Ki = Kp, Ki
        self.I = np.zeros(4); self.w_ref = np.zeros(4); self.dt = m.opt.timestep
        self.s_idx = [i for i in range(m.nu) if m.actuator(i).name.startswith('steer')]
        self.s_dof = [int(m.jnt_dofadr[m.actuator_trnid[i, 0]]) for i in self.s_idx]
        self.zero()

    def zero(self):
        self.energy = self.work = self.tau2 = self.peak_tau = self.steer_energy = self.steer_work = 0.0

    def totals(self):
        return (self.energy, self.work, self.tau2, self.steer_energy, self.steer_work, self.peak_tau)

    def reset(self, x, y, yaw):
        mujoco.mj_resetData(self.m, self.d)
        self.d.qpos[0:2] = [x, y]; self.d.qpos[3:7] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
        self.I[:] = 0; self.w_ref[:] = 0; self.zero(); mujoco.mj_forward(self.m, self.d)

    def pose(self):
        qw, qx, qy, qz = self.d.qpos[3:7]
        return float(self.d.qpos[0]), float(self.d.qpos[1]), float(np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))

    def theta(self):
        return float(self.d.qpos[self.m.jnt_qposadr[self.J('pivot')]]) if self.arch == 'pivot' else 0.0

    def set_steer(self, cmd):
        for k, v in cmd.items(): self.d.ctrl[self.act[k]] = v

    def step(self):
        e = self.w_ref - self.d.qvel[self.vj]; self.I += e * self.dt
        self.I = np.clip(self.I, -self.tau / self.Ki, self.tau / self.Ki)
        u = np.clip(self.Kp * e + self.Ki * self.I, -self.tau, self.tau)
        self.d.ctrl[:4] = u
        mujoco.mj_step(self.m, self.d)
        w = self.d.qvel[self.vj]
        self.energy += float(np.sum(np.maximum(u * w, 0.0))) * self.dt
        self.work += float(np.sum(u * w)) * self.dt
        self.tau2 += float(np.sum(u * u)) * self.dt
        self.peak_tau = max(self.peak_tau, float(np.max(np.abs(u))))
        if self.s_idx:
            ps = self.d.actuator_force[self.s_idx] * self.d.qvel[self.s_dof]
            self.steer_energy += float(np.sum(np.maximum(ps, 0.0))) * self.dt; self.steer_work += float(np.sum(ps)) * self.dt


def run(arch, path, v_set=0.5, seed=0, noise=True, start_offset=True, **kw):
    rb = Robot(arch, **kw)
    ep = Episode(arch, path, v_set, seed, noise=noise, start_offset=start_offset)
    rb.reset(*ep.start_pose())
    for _ in range(int(C.SETTLE_S / rb.dt)): rb.step()           # settle on the suspension, wheels held at zero speed
    rb.zero()
    nsub = int(round(C.CTRL_DT / rb.dt))
    while ep.t < ep.t_max and not ep.done:
        w, st = ep.control(rb.pose(), rb.theta())
        rb.w_ref[:] = w; rb.set_steer(st)
        for _ in range(nsub): rb.step()
        ep.after_tick(rb.pose(), rb.theta(), rb.totals())
    out = ep.result(); out['log'] = np.array(ep.log)
    return out


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--arch', choices=['pivot', 'skid', 'ackermann', 'independent'], default='pivot')
    ap.add_argument('--path', choices=list(REGISTRY), default='slalom')
    ap.add_argument('--seed', type=int, default=1000)
    ap.add_argument('--speed', type=float, default=0.5)
    a = ap.parse_args()
    r = run(a.arch, REGISTRY[a.path](), a.speed, a.seed)
    for k, v in r.items():
        if k != 'log':
            print(f'{k:22s} {float(v):10.4f}' if isinstance(v, (float, np.floating)) else f'{k:22s} {v!s:>10s}')
