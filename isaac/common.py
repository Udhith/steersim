"""Shared Isaac Sim helpers for the lessons. Import this file only AFTER creating the SimulationApp
(every lesson starts with `from isaacsim import SimulationApp; app = SimulationApp({...})`).

Written for Isaac Sim 6.2 and its "experimental" core API (isaacsim.core.experimental.*), which replaces the older
isaacsim.core.api World / ArticulationAction classes that 6.x marks as deprecated.
"""
import json, os, sys
import numpy as np

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.materials import RigidBodyMaterial
from isaacsim.core.experimental.objects import GroundPlane
from isaacsim.core.experimental.prims import Articulation
from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from steersim import config as C                      # noqa: E402
from steersim.controller import ackermann_right_angle  # noqa: E402

GEN = os.path.join(ROOT, 'robots', 'generated')
USD_DIR = os.path.join(ROOT, 'robots', 'usd')


# ----------------------------------------------------------------------------------------------------------------------
# Robot files
# ----------------------------------------------------------------------------------------------------------------------
def robot_files(arch, load_kg=100.0):
    """Paths of the URDF and its JSON side file written by robots/make_urdf.py."""
    name = f'{arch}_load{load_kg:g}'
    urdf = os.path.join(GEN, name, name + '.urdf'); spec = os.path.join(GEN, name, name + '.json')
    if not os.path.isfile(urdf):
        raise SystemExit(f'{urdf} not found. Run:  python robots/make_urdf.py --arch {arch} --load-kg {load_kg:g}')
    return name, urdf, json.load(open(spec))


def urdf_to_usd(arch, load_kg=100.0, force=False):
    """Convert the URDF to USD once (Isaac Sim's URDF importer) and return the USD file path.
    The importer opens the converted file as the current stage, so call this BEFORE building the scene."""
    name, urdf, spec = robot_files(arch, load_kg)
    out = os.path.join(USD_DIR, name, name + '.usda')
    if os.path.isfile(out) and not force:
        return out, spec
    app_utils.enable_extension('isaacsim.asset.importer.urdf')
    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
    cfg = URDFImporterConfig(
        urdf_path=urdf,
        usd_path=USD_DIR,          # writes robots/usd/<name>/<name>.usda
        fix_base=False,            # IMPORTANT: a mobile robot must not be bolted to the world
        merge_fixed_joints=False,
        robot_type='Wheeled',
    )
    path = URDFImporter(cfg).import_urdf()
    print(f'[urdf_to_usd] {os.path.relpath(urdf, ROOT)} -> {path}')
    return path, spec


# ----------------------------------------------------------------------------------------------------------------------
# Scene
# ----------------------------------------------------------------------------------------------------------------------
def new_scene(mu=C.MU, ground_size=500.0):
    """Empty stage, Z up, metres, a light, a ground plane with the tyre-ground friction coefficient, and a physics scene
    stepping every 2 ms on the CPU."""
    stage_utils.create_new_stage(template='sunlight')
    stage_utils.set_stage_up_axis('Z')
    stage_utils.set_stage_units(meters_per_unit=1.0)
    ground = GroundPlane('/World/ground', sizes=ground_size)
    mat = RigidBodyMaterial('/World/Physics/tyre_ground', static_frictions=mu, dynamic_frictions=mu, restitutions=0.0)
    ground.apply_physics_materials(mat)
    SimulationManager.setup_simulation(dt=C.PHYS_DT, device='cpu')
    return mat


PHYSICS_VARIANT = 'physx'


def select_physics_variant(prim_path, wanted=PHYSICS_VARIANT):
    """Isaac Sim 6.x saves an imported robot in layers: shapes in one, and rigid bodies, joints and the articulation root
    in a "Physics" variant (choices none / physics / physx) that the importer leaves UNSELECTED. Until a choice is made
    the robot is only a picture: no mass, no joints, nothing for PhysX to simulate. This picks the PhysX choice."""
    prim = stage_utils.get_current_stage(backend='usd').GetPrimAtPath(prim_path)
    vsets = prim.GetVariantSets()
    if 'Physics' not in vsets.GetNames():
        return None                                   # older flat USD files have physics built in
    vs = vsets.GetVariantSet('Physics')
    names = vs.GetVariantNames()
    for want in (wanted, 'physics'):
        for n in names:
            if n.lower() == want:
                vs.SetVariantSelection(n)
                return n
    raise SystemExit(f'{prim_path}: no PhysX choice in its "Physics" variant (choices: {list(names)})')


def articulation_roots(prim_path):
    """Prims under prim_path that PhysX will treat as the root of an articulation (should be exactly one: the chassis)."""
    prim = stage_utils.get_current_stage(backend='usd').GetPrimAtPath(prim_path)
    return [p for p in Usd.PrimRange(prim, Usd.TraverseInstanceProxies(Usd.PrimAllPrimsPredicate))
            if p.HasAPI(UsdPhysics.ArticulationRootAPI)]


def prepare_robot_prim(prim_path):
    """Everything a freshly referenced robot needs before PhysX sees it: physics switched on, PhysX articulation
    settings on its root (as NVIDIA's own examples do), and the tyre friction material on its wheels."""
    select_physics_variant(prim_path)
    roots = articulation_roots(prim_path)
    if len(roots) != 1:
        raise SystemExit(f'{prim_path}: expected one articulation root (the chassis), found {[str(r.GetPath()) for r in roots]}. '
                         'Delete the robots/usd folder and run again; if it persists, send the log.')
    try:                                               # optional: PhysX solver settings live on this API
        if not roots[0].IsInstanceProxy() and not roots[0].HasAPI('PhysxArticulationAPI'):
            roots[0].ApplyAPI('PhysxArticulationAPI')
    except Exception as exc:  # noqa: BLE001
        print(f'[prepare_robot_prim] PhysxArticulationAPI not applied ({exc}); PhysX uses its defaults')
    bind_physics_material(prim_path)


def physics_scene_path():
    """Path of the PhysicsScene prim that SimulationManager.setup_simulation() made for the current stage."""
    stage = stage_utils.get_current_stage(backend='usd')
    for prim in stage.Traverse():
        if prim.GetTypeName() == 'PhysicsScene':
            return str(prim.GetPath())
    try:
        return SimulationManager.get_default_physics_scene() or None
    except Exception:  # noqa: BLE001
        return None


def filter_robot_collisions(robot_paths, ground_path='/World/ground', root='/World/Collisions'):
    """Lets many robots drive through the same spot without touching each other, while each still touches the ground.

    Why: robots spread over a big floor gave results that drifted with their distance from the world origin (the robot
    at the origin matched MuJoCo, robots 200 m away drove up to 19 % too fast). So all robots now start at the origin,
    like a single run, and must not collide with each other. Same recipe as Isaac Sim's own cloner
    (isaacsim.core.cloner, Cloner.filter_collisions): inverted collision-group filtering, one group per robot that may
    touch only itself and the ground group."""
    stage = stage_utils.get_current_stage(backend='usd')
    scene = physics_scene_path()
    if scene is None:
        raise SystemExit('No PhysicsScene on the stage: call new_scene() before making the robots.')
    sp = stage.GetPrimAtPath(scene)
    try:
        sp.ApplyAPI('PhysxSceneAPI')
    except Exception:  # noqa: BLE001  (plain USD without the PhysX schemas, e.g. in tests)
        pass
    sp.CreateAttribute('physxScene:invertCollisionGroupFilter', Sdf.ValueTypeNames.Bool).Set(True)
    UsdGeom.Scope.Define(stage, root)
    ground = UsdPhysics.CollisionGroup.Define(stage, f'{root}/ground')
    ground.GetCollidersCollectionAPI().CreateIncludesRel().AddTarget(ground_path)
    ground_filter = ground.CreateFilteredGroupsRel()
    ground_filter.AddTarget(ground.GetPath())          # inverted filtering: "filtered" groups are the ones it DOES touch
    for i, rp in enumerate(robot_paths):
        g = UsdPhysics.CollisionGroup.Define(stage, f'{root}/robot_{i:02d}')
        g.GetCollidersCollectionAPI().CreateIncludesRel().AddTarget(rp)
        f = g.CreateFilteredGroupsRel()
        f.AddTarget(g.GetPath()); f.AddTarget(ground.GetPath())
        ground_filter.AddTarget(g.GetPath())


def bind_physics_material(prim_path, material_path='/World/Physics/tyre_ground'):
    """Give every collision shape under prim_path (the wheels) the same friction material as the ground.
    Without this, PhysX uses its default material (friction 0.5) for the tyres and averages it with the ground's."""
    stage = stage_utils.get_current_stage(backend='usd')
    mat = UsdShade.Material(stage.GetPrimAtPath(material_path))
    prim = stage.GetPrimAtPath(prim_path)
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.strongerThanDescendants, 'physics')


def report_collision_materials(prim_path):
    """Print which friction material PhysX will use for each collision shape (the wheels) under prim_path."""
    stage = stage_utils.get_current_stage(backend='usd')
    for prim in Usd.PrimRange(stage.GetPrimAtPath(prim_path), Usd.TraverseInstanceProxies(Usd.PrimDefaultPredicate)):
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            mat, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial('physics')
            name = mat.GetPath() if mat else 'none -> PhysX default material (friction 0.5)'
            print(f'  {prim.GetName():16s} {prim.GetTypeName():10s} physics material: {name}')


def draw_path(path, offset=(0.0, 0.0), prim_path='/World/path', color=(1.0, 0.55, 0.1)):
    """Draw the reference path as an orange line slightly above the ground (visual only, no collision)."""
    stage = stage_utils.get_current_stage(backend='usd')
    curve = UsdGeom.BasisCurves.Define(stage, prim_path)
    k = max(1, len(path.x) // 600)
    pts = [Gf.Vec3f(float(x + offset[0]), float(y + offset[1]), 0.01) for x, y in zip(path.x[::k], path.y[::k])]
    curve.CreatePointsAttr(pts); curve.CreateCurveVertexCountsAttr([len(pts)])
    curve.CreateTypeAttr('linear'); curve.CreateWidthsAttr([0.05] * len(pts))
    curve.CreateDisplayColorAttr([Gf.Vec3f(*color)])


def look_at(eye, target):
    """Point the GUI camera. Ignored (with a message) if it fails, so it never stops a lesson."""
    try:
        from isaacsim.core.rendering_manager import ViewportManager
        ViewportManager.set_camera_view('/OmniverseKit_Persp', eye=list(eye), target=list(target))
    except Exception as exc:  # noqa: BLE001
        print('[look_at] could not move the camera:', exc)


def yaw_quat(yaw):
    return [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]          # w, x, y, z


def quat_to_yaw(q):
    w, x, y, z = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


# ----------------------------------------------------------------------------------------------------------------------
# Several copies of one robot, all driven in lock-step by one physics callback
# ----------------------------------------------------------------------------------------------------------------------
class Fleet:
    """N copies of one robot design. Each copy is controlled by its own Episode (steersim/episode.py), exactly as in MuJoCo:
    wheel speed PI loop every 2 ms (motor torque, limited to tau_max), path follower every 20 ms.

    Life cycle:
        fleet = Fleet(spec, usd_path, episodes, offsets)   # before play: adds the robots to the stage
        app_utils.play(); app_utils.update_app()           # physics starts, robots appear in PhysX
        fleet.configure()                                  # motors, springs, servos, friction
        fleet.start()                                      # registers the per-physics-step callback
        ... advance physics (simulation_app.update() in the GUI, SimulationManager.step(n) headless) ...
        rows = fleet.results()
    """

    def __init__(self, spec, usd_path, episodes, offsets, tau_max=None, root='/World/robot'):
        self.spec, self.eps = spec, episodes
        self.N = len(episodes)
        self.off = np.asarray(offsets, float).reshape(self.N, 2)
        self.tau = float(tau_max if tau_max is not None else spec['tau_max'])
        self.paths = [f'{root}_{i:02d}' for i in range(self.N)]
        for p in self.paths:
            stage_utils.add_reference_to_stage(usd_path, p)
            prepare_robot_prim(p)                      # physics variant on, articulation check, tyre friction
        if self.N > 1:
            filter_robot_collisions(self.paths)        # robots may share the same spot: they only touch the ground
        starts = np.array([ep.start_pose() for ep in episodes])            # chassis x, y, yaw in each path's own frame
        pos = np.c_[starts[:, 0] + self.off[:, 0], starts[:, 1] + self.off[:, 1], np.full(self.N, spec['spawn_height'])]
        quat = np.array([yaw_quat(y) for y in starts[:, 2]])
        self.art = Articulation(self.paths, positions=pos, orientations=quat, reset_xform_op_properties=True)
        self.cb = None

    # -- after play --------------------------------------------------------------------------------------------------
    def configure(self):
        s, art = self.spec, self.art
        idx = lambda names: art.get_dof_indices(names).numpy().astype(int)
        self.names = list(art.dof_names)
        self.wi = idx(s['wheels'])                                        # fL, fR, rL, rR
        self.si = idx(s['steering']['joints']) if s['steering']['joints'] else np.zeros(0, int)
        self.ai = idx([sp['joint'] for sp in s['springs']])
        self.pi = idx([s['pivot']['joint']]) if s['pivot'] else np.zeros(0, int)
        N, D = self.N, art.num_dofs
        K = np.zeros((N, D)); Dm = np.zeros((N, D)); Fmax = np.full((N, D), 1.0e4)
        tgt = np.zeros((N, D)); visc = np.zeros((N, D)); coul = np.zeros((N, D))
        if len(self.si):                                                  # steering servos (position drives)
            K[:, self.si] = s['steering']['kp']; Dm[:, self.si] = s['steering']['kv']; Fmax[:, self.si] = s['steering']['fmax']
            visc[:, self.si] = s['steering']['viscous']
        for j, sp in zip(self.ai, s['springs']):                          # suspension springs = position drives
            K[:, j] = sp['stiffness']; Dm[:, j] = sp['damping']; tgt[:, j] = sp['rest']
        visc[:, self.wi] = s['wheel_viscous']
        if len(self.pi):                                                  # passive pivot: friction only
            coul[:, self.pi] = s['pivot']['coulomb']; visc[:, self.pi] = s['pivot']['viscous']
        art.set_dof_gains(K, Dm)                                          # SI units: N m/rad and N m s/rad
        art.set_dof_max_efforts(Fmax)
        art.set_dof_position_targets(tgt)
        art.set_dof_friction_properties(static_frictions=coul, dynamic_frictions=coul, viscous_frictions=visc)
        art.set_sleep_thresholds(0.0)                                     # never let a standing robot fall asleep
        self.K, self.Dm, self.Fmax = K, Dm, Fmax
        self.steer_tgt = np.zeros((N, len(self.si))); self.f_steer = np.zeros((N, len(self.si)))
        self.I = np.zeros((N, 4)); self.w_ref = np.zeros((N, 4)); self.u = np.zeros((N, 4))
        self.acc = np.zeros((N, 6))                                       # energy, work, tau2, steer energy, steer work, peak
        self.running = np.ones(N, bool); self.k = 0; self.phase = 'settle'
        self.settle_steps = int(round(C.SETTLE_S / C.PHYS_DT)); self.nsub = int(round(C.CTRL_DT / C.PHYS_DT))

    def print_setup(self):
        """Read the motor settings back from PhysX, so you can check they arrived."""
        K, Dm = (a.numpy()[0] for a in self.art.get_dof_gains())
        F = self.art.get_dof_max_efforts().numpy()[0]
        print(f'{"DOF":12s} {"stiffness":>10s} {"damping":>9s} {"max effort":>10s}')
        for n, k, d, f in zip(self.names, K, Dm, F):
            print(f'{n:12s} {k:10.2f} {d:9.2f} {f:10.1f}')
        m = self.art.get_link_masses().numpy()[0]
        print(f'total mass in PhysX: {m.sum():.2f} kg (URDF/MuJoCo: {self.spec["total_mass_kg"]:.2f} kg)')

    def start(self):
        self.cb = SimulationManager.register_callback(self._on_physics_step, event=SimulationEvent.PHYSICS_PRE_STEP)

    def stop(self):
        if self.cb is not None:
            SimulationManager.deregister_callback(self.cb); self.cb = None

    @property
    def t(self):
        """Seconds since the robots started driving (after the settle phase)."""
        return max(self.k, 0) * C.PHYS_DT if self.phase == 'run' else 0.0

    @property
    def finished(self):
        """True when every robot has finished its path or run out of time (each Episode stops itself at t_max)."""
        return self.phase == 'run' and (not self.running.any() or self.t > self.eps[0].t_max + 1.0)

    # -- state -------------------------------------------------------------------------------------------------------
    def poses(self):
        """True chassis (x, y, yaw) of every robot in its own path frame."""
        p, q = self.art.get_world_poses()
        p, q = p.numpy(), q.numpy()
        return np.c_[p[:, 0] - self.off[:, 0], p[:, 1] - self.off[:, 1], quat_to_yaw(q)]

    def thetas(self, qpos):
        return qpos[:, self.pi[0]] if len(self.pi) else np.zeros(self.N)

    # -- the heart: called by PhysX before every 2 ms physics step ----------------------------------------------------
    def _on_physics_step(self, dt, context):
        art = self.art
        q = art.get_dof_positions().numpy(); qd = art.get_dof_velocities().numpy()
        w = qd[:, self.wi]
        live = self.running[:, None]
        if self.phase == 'run' and self.k > 0:                              # bookkeeping for the step that just ended
            P = self.u * w
            self.acc[:, 0] += np.where(live, np.maximum(P, 0), 0).sum(1) * C.PHYS_DT
            self.acc[:, 1] += np.where(live, P, 0).sum(1) * C.PHYS_DT
            self.acc[:, 2] += np.where(live, self.u ** 2, 0).sum(1) * C.PHYS_DT
            self.acc[:, 5] = np.maximum(self.acc[:, 5], np.where(live, np.abs(self.u), 0).max(1))
            if len(self.si):                                                # steering servo power: last step's servo torque x speed now
                Ps = self.f_steer * qd[:, self.si]
                self.acc[:, 3] += np.where(live, np.maximum(Ps, 0), 0).sum(1) * C.PHYS_DT
                self.acc[:, 4] += np.where(live, Ps, 0).sum(1) * C.PHYS_DT

        if self.phase == 'settle':                                          # stand still with wheels held at zero speed
            self.w_ref[:] = 0.0
            if self.k + 1 >= self.settle_steps:
                self.phase, self.k = 'run', -1; self.acc[:] = 0.0
        elif self.k % self.nsub == 0:                                       # 50 Hz: path follower for each robot
            poses = self.poses(); th = self.thetas(q)
            for i, ep in enumerate(self.eps):
                if not self.running[i]:
                    continue
                if self.k > 0:
                    ep.after_tick(tuple(poses[i]), float(th[i]), tuple(self.acc[i]))
                    if ep.done or ep.t >= ep.t_max:
                        self.running[i] = False; self.w_ref[i] = 0.0; continue
                wr, st = ep.control(tuple(poses[i]), float(th[i]))
                self.w_ref[i] = wr
                if st:
                    self.steer_tgt[i] = self._steer_targets(st)
            if len(self.si):
                art.set_dof_position_targets(self.steer_tgt, dof_indices=self.si)

        if len(self.si):                                                    # servo torque for this step (PhysX drive law, estimated)
            self.f_steer = np.clip(self.K[:, self.si] * (self.steer_tgt - q[:, self.si]) - self.Dm[:, self.si] * qd[:, self.si],
                                   -self.Fmax[:, self.si], self.Fmax[:, self.si])
        e = self.w_ref - w                                                  # 500 Hz: wheel speed PI -> motor torque
        self.I = np.clip(self.I + e * C.PHYS_DT, -self.tau / C.WHEEL_KI, self.tau / C.WHEEL_KI)
        self.u = np.clip(C.WHEEL_KP * e + C.WHEEL_KI * self.I, -self.tau, self.tau)
        art.set_dof_efforts(self.u, dof_indices=self.wi)
        self.k += 1

    def _steer_targets(self, st):
        joints = self.spec['steering']['joints']
        if 'steer_f' in st:                                                 # Ackermann: one command, exact geometry for the right wheel
            dL = st['steer_f']
            val = {'steer_fL_j': dL, 'steer_fR_j': ackermann_right_angle(dL, self.spec['track'][0], self.spec['wheelbase'])}
        else:                                                               # independent: one angle per wheel
            val = {f'{k}_j': v for k, v in st.items()}
        return np.array([val[j] for j in joints])

    def results(self, **extra):
        rows = []
        for ep in self.eps:
            if not hasattr(ep, 'totals'):
                continue
            r = ep.result(); r.update(extra); rows.append(r)
        return rows
