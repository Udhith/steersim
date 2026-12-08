"""Checks the Isaac Sim Fleet logic (isaac/common.py) without Isaac Sim or a GPU.

Isaac Sim's Articulation and SimulationManager are replaced by small stand-ins that drive MuJoCo robots, so the
per-physics-step callback, settle phase, control timing and energy bookkeeping of the Fleet can be compared with the
plain MuJoCo run (mujoco/backend_mujoco.py) seed by seed. Same physics + same control => results must match.

    python tests/test_fleet_logic.py
"""
import os, sys, types
import numpy as np
import mujoco

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, 'mujoco')); sys.path.insert(0, os.path.join(ROOT, 'robots'))
from backend_mujoco import Robot, run as run_mujoco   # noqa: E402
from steersim import config as C                       # noqa: E402
from steersim.episode import Episode                   # noqa: E402
from steersim.paths import REGISTRY                    # noqa: E402
import make_urdf                                       # noqa: E402


class _W:                                   # mimics a warp array: has .numpy()
    def __init__(self, a): self.a = np.asarray(a)
    def numpy(self): return self.a


class FakeSim:
    callbacks = []
    @classmethod
    def register_callback(cls, fn, event): cls.callbacks.append(fn); return len(cls.callbacks) - 1
    @classmethod
    def deregister_callback(cls, uid): cls.callbacks[uid] = None
    @classmethod
    def setup_simulation(cls, **kw): pass
    @classmethod
    def step(cls, steps=1):
        for _ in range(steps):
            for cb in cls.callbacks:
                if cb: cb(C.PHYS_DT, None)
            for r in (FakeArticulation.current.robots if FakeArticulation.current else []): mujoco.mj_step(r.m, r.d)


class FakeArticulation:
    """Isaac-like Articulation over N MuJoCo copies of one robot. Steering targets go to the MuJoCo position actuators
    (same law as a PhysX position drive: kp, kv, force limit); springs and pivot friction are already in the MuJoCo model."""
    current = None
    arch = None

    def __init__(self, paths, positions=None, orientations=None, reset_xform_op_properties=False):
        self.robots = [Robot(FakeArticulation.arch) for _ in paths]
        m = self.robots[0].m
        self.jn = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in range(1, m.njnt)]
        self.qadr = [m.jnt_qposadr[j] for j in range(1, m.njnt)]; self.vadr = [m.jnt_dofadr[j] for j in range(1, m.njnt)]
        for r, p, q in zip(self.robots, positions, orientations):
            r.reset(p[0], p[1], 2 * np.arctan2(q[3], q[0])); r.d.qpos[2] = p[2]; mujoco.mj_forward(r.m, r.d)
        FakeArticulation.current = self

    dof_names = property(lambda self: self.jn)
    num_dofs = property(lambda self: len(self.jn))
    def get_dof_indices(self, names): return _W([self.jn.index(n) for n in names])
    def set_dof_gains(self, K, D): pass
    def set_dof_max_efforts(self, F): pass
    def set_dof_friction_properties(self, **kw): pass
    def set_sleep_thresholds(self, v): pass

    def set_dof_position_targets(self, tgt, dof_indices=None):
        tgt = np.atleast_2d(tgt)
        names = self.jn if dof_indices is None else [self.jn[i] for i in dof_indices]
        for r, row in zip(self.robots, tgt):
            for n, v in zip(names, row):
                a = 'steer_f' if (n == 'steer_fL_j' and 'steer_f' in r.act) else n[:-2]
                if a in r.act: r.d.ctrl[r.act[a]] = v

    def set_dof_efforts(self, u, dof_indices=None):
        for r, row in zip(self.robots, u): r.d.ctrl[:4] = row

    def get_dof_positions(self): return _W([[r.d.qpos[a] for a in self.qadr] for r in self.robots])
    def get_dof_velocities(self): return _W([[r.d.qvel[a] for a in self.vadr] for r in self.robots])
    def get_world_poses(self):
        return _W([r.d.qpos[0:3] for r in self.robots]), _W([r.d.qpos[3:7] for r in self.robots])


def install_stubs():
    """Make `import isaac.common` work without Isaac Sim."""
    def mod(name, **attrs):
        m = types.ModuleType(name); m.__dict__.update(attrs); sys.modules[name] = m; return m
    noop = lambda *a, **k: None
    for n in ['isaacsim', 'isaacsim.core', 'isaacsim.core.experimental', 'isaacsim.core.experimental.utils']:
        mod(n)
    mod('isaacsim.core.experimental.utils.app', enable_extension=noop, play=noop, update_app=noop)
    mod('isaacsim.core.experimental.utils.stage', add_reference_to_stage=noop, get_current_stage=noop)
    mod('isaacsim.core.experimental.materials', RigidBodyMaterial=object)
    mod('isaacsim.core.experimental.objects', GroundPlane=object)
    mod('isaacsim.core.experimental.prims', Articulation=FakeArticulation)
    mod('isaacsim.core.simulation_manager', SimulationEvent=types.SimpleNamespace(PHYSICS_PRE_STEP='pre'), SimulationManager=FakeSim)
    if 'pxr' not in sys.modules:
        try:
            import pxr  # noqa: F401
        except ImportError:
            mod('pxr', Gf=None, Sdf=None, Usd=None, UsdGeom=None, UsdPhysics=None, UsdShade=None)


def run_fleet(arch, path_name, seeds):
    install_stubs()
    sys.path.insert(0, os.path.join(ROOT, 'isaac'))
    import common
    common.bind_physics_material = lambda *a, **k: None
    common.prepare_robot_prim = lambda *a, **k: None
    common.filter_robot_collisions = lambda *a, **k: None
    FakeArticulation.arch = arch; FakeSim.callbacks = []
    _, _, spec, _ = make_urdf.build(arch)
    path = REGISTRY[path_name]()
    eps = [Episode(arch, path, 0.5, s) for s in seeds]
    fleet = common.Fleet(spec, 'unused.usda', eps, offsets=np.zeros((len(seeds), 2)))
    fleet.configure(); fleet.start()
    while not fleet.finished:
        FakeSim.step(steps=fleet.nsub)
    return fleet.results()


if __name__ == '__main__':
    keys = ['ok', 't_end', 'max_F', 'max_M', 'max_R', 'env_width', 'energy_J_per_m', 'work_J_per_m', 'tau2_per_m', 'peak_tau',
            'max_theta_deg', 'steer_energy_J_per_m']
    worst_all = 0.0
    for arch, p in [('pivot', 'slalom'), ('skid', 'circle5'), ('independent', 'uturn1.5'), ('ackermann', 'corner90')]:
        seeds = [1000, 1001, 1002]
        fl = run_fleet(arch, p, seeds)
        for s, a in zip(seeds, fl):
            b = run_mujoco(arch, REGISTRY[p](), 0.5, s)
            d = {k: abs(float(a[k]) - float(b[k])) for k in keys}
            core = max(v for k, v in d.items() if k != 'steer_energy_J_per_m')
            if arch != 'ackermann':     # Ackermann: Isaac drives both front wheels with servos, MuJoCo one servo + linkage, so not compared
                core = max(core, d['steer_energy_J_per_m'])
            worst_all = max(worst_all, core)
            print(f'{arch:12s} {p:9s} seed {s}: ok {a["ok"]}/{b["ok"]}  max difference {core:.2e}'
                  f'  steering energy {a["steer_energy_J_per_m"]:.3f} vs {b["steer_energy_J_per_m"]:.3f} J/m')
    print('PASS' if worst_all < 1e-9 else f'DIFFERENCE {worst_all:.3e}')
    raise SystemExit(0 if worst_all < 1e-9 else 1)
