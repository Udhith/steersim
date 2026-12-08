"""Checks that each generated URDF describes the same robot as the MuJoCo model it came from:
every body's mass, position, centre of mass and inertia, and every joint axis.

    python tests/test_urdf_matches_mujoco.py
"""
import os, sys
import numpy as np, mujoco
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, 'robots'))
import make_urdf
for arch in ['pivot', 'skid', 'ackermann', 'independent']:
    name, urdf, spec, m0 = make_urdf.build(arch)
    u = urdf.replace('<robot name="%s">' % name, '<robot name="%s"><mujoco><compiler fusestatic="false" discardvisual="true" strippath="false"/></mujoco>' % name)
    m1 = mujoco.MjModel.from_xml_string(u)
    d0 = mujoco.MjData(m0); d1 = mujoco.MjData(m1)
    # put chassis of the MJCF model at the world origin for comparison
    d0.qpos[:] = m0.qpos0; d0.qpos[0:3] = 0; d0.qpos[3:7] = [1, 0, 0, 0]; mujoco.mj_forward(m0, d0); mujoco.mj_forward(m1, d1)
    worst = 0
    for b in range(1, m0.nbody):
        n = mujoco.mj_id2name(m0, mujoco.mjtObj.mjOBJ_BODY, b); b1 = mujoco.mj_name2id(m1, mujoco.mjtObj.mjOBJ_BODY, n)
        dm = abs(m0.body_mass[b] - m1.body_mass[b1]); dp = np.abs(d0.xpos[b] - d1.xpos[b1]).max(); dc = np.abs(d0.xipos[b] - d1.xipos[b1]).max()
        # full world inertia about COM
        R0 = d0.ximat[b].reshape(3, 3); R1 = d1.ximat[b1].reshape(3, 3)
        I0 = R0 @ np.diag(m0.body_inertia[b]) @ R0.T; I1 = R1 @ np.diag(m1.body_inertia[b1]) @ R1.T
        worst = max(worst, dm, dp, dc, np.abs(I0 - I1).max())
    jt = {mujoco.mj_id2name(m1, mujoco.mjtObj.mjOBJ_JOINT, j): (int(m1.jnt_type[j]), np.round(m1.jnt_axis[j], 3).tolist(), np.round(m1.jnt_range[j], 4).tolist()) for j in range(m1.njnt)}
    ax_ok = all(np.allclose(m0.jnt_axis[mujoco.mj_name2id(m0, mujoco.mjtObj.mjOBJ_JOINT, k)], m1.jnt_axis[mujoco.mj_name2id(m1, mujoco.mjtObj.mjOBJ_JOINT, k)]) for k in jt)
    assert worst < 1e-3 and ax_ok, arch
    print(f'{arch:12s} total mass mjcf {sum(m0.body_mass):.4f} urdf {sum(m1.body_mass):.4f} | worst mass/pos/com/inertia diff {worst:.2e} | joints {len(jt)} axes equal {ax_ok}')
print('PASS')
