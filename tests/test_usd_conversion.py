"""Converts each generated URDF to USD with NVIDIA's urdf-usd-converter (version 0.3.2 is the one Isaac Sim 6.2 bundles)
and checks the result without Isaac Sim: one articulation root on the chassis, every joint present with the right axis,
four wheel collision cylinders lying along the axle, and the same total mass.

Needs Python 3.12 and:  pip install --pre "urdf-usd-converter==0.3.2"
    python tests/test_usd_conversion.py

Note: the converter adds a fixed "root_joint" that bolts the chassis to the world. Isaac Sim's importer removes it when
fix_base=False, which isaac/common.py sets. If your robot will not move in Isaac Sim, check that setting first.
"""
import json, os, tempfile
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
try:
    import urdf_usd_converter
    from pxr import Gf, Usd, UsdGeom, UsdPhysics
except ImportError:
    raise SystemExit('needs Python 3.12 with:  pip install --pre "urdf-usd-converter==0.3.2"')

ok = True
for arch in ['pivot', 'skid', 'ackermann', 'independent']:
    name = f'{arch}_load100'
    urdf = os.path.join(ROOT, 'robots', 'generated', name, name + '.urdf')
    spec = json.load(open(urdf[:-5] + '.json'))
    asset = urdf_usd_converter.Converter(layer_structure=False, scene=False).convert(urdf, tempfile.mkdtemp())
    st = Usd.Stage.Open(asset.path)
    roots = [p for p in st.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    mass = sum((UsdPhysics.MassAPI(p).GetMassAttr().Get() or 0) for p in st.Traverse() if p.HasAPI(UsdPhysics.MassAPI))
    usd_joints = {p.GetName(): p for p in st.Traverse() if p.IsA(UsdPhysics.RevoluteJoint)}
    urdf_joints = {j.get('name'): j for j in ET.parse(urdf).getroot().findall('joint') if j.get('type') in ('revolute', 'continuous')}
    axes_ok = all(UsdPhysics.RevoluteJoint(usd_joints[n]).GetAxisAttr().Get() ==
                  'XYZ'[[abs(float(v)) for v in j.find('axis').get('xyz').split()].index(1.0)] for n, j in urdf_joints.items())
    wheels = []
    for p in st.Traverse():
        if p.HasAPI(UsdPhysics.CollisionAPI) and p.IsA(UsdGeom.Cylinder):
            d = UsdGeom.Xformable(p).ComputeLocalToWorldTransform(0).TransformDir(Gf.Vec3d(0, 0, 1))
            wheels.append(abs(d[1]) > 0.999)
    good = (len(roots) == 1 and roots[0].GetName() == 'chassis' and set(usd_joints) == set(urdf_joints) and axes_ok
            and len(wheels) == 4 and all(wheels) and abs(mass - spec['total_mass_kg']) < 1e-2)
    ok &= good
    print(f'{arch:12s} root {roots[0].GetName() if roots else None}, joints {len(usd_joints)}/{len(urdf_joints)} axes ok {axes_ok}, '
          f'wheel cylinders along the axle {sum(wheels)}/4, mass {mass:.3f} kg  -> {"ok" if good else "PROBLEM"}')
print('PASS' if ok else 'FAIL')
raise SystemExit(0 if ok else 1)
