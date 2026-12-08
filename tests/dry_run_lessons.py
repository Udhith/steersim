"""Runs every Isaac Sim lesson script end to end WITHOUT Isaac Sim: Isaac Sim's modules are replaced by stand-ins whose
robots are MuJoCo models. This catches mistakes in the lesson code itself (wrong names, wrong array shapes, broken loops).
It cannot catch mistakes in how Isaac Sim's own functions are called; only running the lessons in Isaac Sim does that.

    python tests/dry_run_lessons.py
"""
import os, runpy, sys, tempfile, types
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import test_fleet_logic as T   # noqa: E402

LAST_USD = {}


class FakeArt(T.FakeArticulation):
    def __init__(self, paths, **kw):
        if isinstance(paths, str):
            paths = [paths]
        T.FakeArticulation.arch = os.path.basename(LAST_USD['path']).split('_load')[0]
        self._gains = None
        super().__init__(paths, **kw)
    def set_dof_gains(self, K, D): self._gains = (np.asarray(K), np.asarray(D))
    def get_dof_gains(self): return T._W(self._gains[0]), T._W(self._gains[1])
    def set_dof_max_efforts(self, F): self._F = np.asarray(F)
    def get_dof_max_efforts(self): return T._W(self._F)
    def get_link_masses(self): return T._W([r.m.body_mass[1:] for r in self.robots])


class FakeApp:
    def __init__(self, cfg=None, *a): self.playing = False
    def update(self):
        if FakeApp.playing: T.FakeSim.step(steps=8)
    calls = 0
    def is_running(self):
        FakeApp.calls += 1
        return FakeApp.calls < 20000
    def close(self): pass
FakeApp.playing = False


class Box:
    def __init__(self, *a, **k): self.z = 2.0
    def get_world_poses(self): return T._W([[0, 0, self.z]]), T._W([[1, 0, 0, 0]])


def install():
    T.install_stubs()
    def mod(name, **attrs):
        m = sys.modules.get(name) or types.ModuleType(name); m.__dict__.update(attrs); sys.modules[name] = m; return m
    noop = lambda *a, **k: None
    def play(*a, **k): FakeApp.playing = True
    def stop(*a, **k): FakeApp.playing = False
    def add_ref(usd_path, path, **k): LAST_USD['path'] = usd_path
    mod('isaacsim', SimulationApp=FakeApp)
    mod('isaacsim.core.experimental.utils.app', enable_extension=noop, play=play, stop=stop, update_app=noop)
    mod('isaacsim.core.experimental.utils.stage', add_reference_to_stage=add_ref, create_new_stage=noop, set_stage_up_axis=noop,
        set_stage_units=noop, get_current_stage=noop)
    class Ground:
        def __init__(self, *a, **k): pass
        def apply_physics_materials(self, *a, **k): pass
    mod('isaacsim.core.experimental.objects', GroundPlane=Ground, Cube=noop)
    mod('isaacsim.core.experimental.materials', RigidBodyMaterial=lambda *a, **k: None)
    mod('isaacsim.core.experimental.prims', Articulation=FakeArt, GeomPrim=noop, RigidPrim=Box)
    T.FakeSim.get_simulation_time = classmethod(lambda cls: 0.0)
    mod('isaacsim.core.rendering_manager', ViewportManager=types.SimpleNamespace(set_camera_view=noop))
    class Importer:
        def __init__(self, cfg): self.cfg = cfg
        def import_urdf(self):
            n = os.path.basename(self.cfg.urdf_path)[:-5]; return os.path.join(self.cfg.usd_path, n, n + '.usda')
    mod('isaacsim.asset', ); mod('isaacsim.asset.importer')
    mod('isaacsim.asset.importer.urdf', URDFImporter=Importer, URDFImporterConfig=lambda **k: types.SimpleNamespace(**k))


def run(script, *args):
    print(f'\n===== {script} {" ".join(args)}', flush=True)
    T.FakeSim.callbacks = []; FakeApp.playing = False; FakeApp.calls = 0; T.FakeArticulation.current = None
    sys.argv = [script, *args]
    for m in [k for k in sys.modules if k in ('common',)]:
        del sys.modules[m]
    import common as cm   # noqa: F401  (fresh import each time so the stand-ins are picked up)
    cm.bind_physics_material = lambda *a, **k: None
    cm.prepare_robot_prim = lambda *a, **k: None
    cm.filter_robot_collisions = lambda *a, **k: None
    cm.draw_path = lambda *a, **k: None
    cm.report_collision_materials = lambda *a, **k: print('  (stand-in: material report skipped)')
    runpy.run_path(os.path.join(ROOT, 'isaac', script), run_name='__main__')


if __name__ == '__main__':
    install()
    sys.path.insert(0, os.path.join(ROOT, 'isaac'))
    import common
    common.USD_DIR = tempfile.mkdtemp()            # never write into the real robots/usd folder from a dry run
    # lesson 4 writes its run log into results/isaac; a stand-in run must not leave a file that looks like an Isaac Sim result
    l4_log = os.path.join(ROOT, 'results', 'isaac', 'lesson04_ackermann_corner90_1000.csv')
    l4_existed = os.path.isfile(l4_log)
    run('lesson01_hello_world.py')
    run('lesson02_import_robot.py', '--arch', 'pivot', '--headless')
    run('lesson03_drive.py', '--arch', 'pivot', '--omega', '0.2', '--seconds', '6', '--headless')
    run('lesson04_follow_path.py', '--arch', 'ackermann', '--path', 'corner90', '--realtime', '0', '--headless')
    if not l4_existed and os.path.isfile(l4_log):
        os.remove(l4_log)
        print('(stand-in run log removed again)')
    out = os.path.join(tempfile.mkdtemp(), 'dry.csv')
    run('lesson05_run_experiment.py', '--configs', 'pivot', 'skid_relaxed', '--paths', 'straight', '--seeds', '2', '--out', out)
    print('\nlesson05 output rows:', sum(1 for _ in open(out)) - 1)
    run('lesson05_run_experiment.py', '--configs', 'pivot', 'skid_relaxed', '--paths', 'straight', '--seeds', '2', '--out', out, '--resume')
    print('\nDRY RUN FINISHED')
