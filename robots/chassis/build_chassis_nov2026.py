"""Generate a MuJoCo model (MJCF) of the Nov-2026 chassis from chassis/cad/chassis_nov2026.json.

Frame (same as sim/build_model.py): x forward (toward the fixed front wheels), y left, z up.
The steering axis (pivot) is the vertical line through the origin; ground is z = 0.
CAD -> MuJoCo:  X = y_cad, Y = -x_cad, Z = z_cad (+ ground offset).

Usage:
    python chassis/build_chassis_nov2026.py                       # writes robots/pivot_bogie/model/chassis_nov2026.xml
    python chassis/build_chassis_nov2026.py --payload 60 --payload-pos 0.55 0 0.0
    python chassis/build_chassis_nov2026.py --lock-pivot          # pivot welded: 4WD skid-steer baseline
    python chassis/build_chassis_nov2026.py --rigid-arms          # rear suspension locked at rest pose

Everything not measured in the CAD is a labelled assumption below (search for ASSUMED).
"""
import argparse, json, os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
R_CAD2MJ = np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1.0]])   # v_mj = R v_cad

def tensor(I0):                       # (ixx,iyy,izz,ixy,iyz,ixz) -> 3x3 (Fusion returns tensor entries; verified)
    ixx, iyy, izz, ixy, iyz, ixz = I0
    return np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])

def group_mj(g, mass_scale=1.0):
    """mass, COM (m, MJ frame, relative to pivot-plane origin) and inertia about COM (kg m^2, MJ axes)."""
    m = g['m_kg']; c = np.array(g['com_cm']) / 100.0
    T0 = tensor(g['I0']) * 1e-4
    Ic = T0 - m * ((c @ c) * np.eye(3) - np.outer(c, c))
    return m * mass_scale, R_CAD2MJ @ c, (R_CAD2MJ @ Ic @ R_CAD2MJ.T) * mass_scale

def subtract(main, rems):
    """Return a group dict equal to `main` minus the listed parts (all in CAD frame, same conventions)."""
    m = main['m_kg']; mc = m * np.array(main['com_cm']); T = tensor(main['I0'])
    for r in rems:
        m -= r['m_kg']; mc = mc - r['m_kg'] * np.array(r['com_cm']); T = T - tensor(r['I0'])
    T6 = [T[0,0], T[1,1], T[2,2], T[0,1], T[1,2], T[0,2]]
    return {'m_kg': m, 'com_cm': (mc / m).tolist(), 'I0': T6}

def combine(parts):
    """parts: list of (m, com, I_about_own_com). Returns the combined (m, com, I_about_com)."""
    M = sum(p[0] for p in parts)
    com = sum(p[0] * p[1] for p in parts) / M
    I = np.zeros((3, 3))
    for m, c, Ic in parts:
        d = c - com
        I += Ic + m * ((d @ d) * np.eye(3) - np.outer(d, d))
    return M, com, I

def fullinertia(I):
    return f'{I[0,0]:.6g} {I[1,1]:.6g} {I[2,2]:.6g} {I[0,1]:.6g} {I[0,2]:.6g} {I[1,2]:.6g}'

def box_geom(b, ref, rgba, name):
    """CAD bbox (mm) -> MJ box geom expressed relative to the point `ref` (MJ metres)."""
    x0, y0, z0, x1, y1, z1 = b
    c_cad = np.array([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2]) / 1000.0
    h_cad = np.array([(x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2]) / 1000.0
    c = R_CAD2MJ @ c_cad - ref
    h = np.abs(R_CAD2MJ @ h_cad)
    n = name.replace(' ', '_')
    return (f'<geom name="v_{n}" type="box" pos="{c[0]:.5f} {c[1]:.5f} {c[2]:.5f}" '
            f'size="{h[0]:.5f} {h[1]:.5f} {h[2]:.5f}" rgba="{rgba}" contype="0" conaffinity="0" group="1"/>')

def build(a):
    d = json.load(open(os.path.join(HERE, 'cad', 'chassis_nov2026.json')))
    G = d['groups_cad_frame']; geo = d['geometry_mm']; sus = d['suspension_design_notes']
    r = geo['wheel_radius'] / 1000.0
    z0 = 0.2996                                               # height of the pivot-plane origin above ground (CAD: ground at z=-299.6 mm)
    z_axle = geo['wheel_centre_z'] / 1000.0                   # -0.1746 relative to the origin plane
    hw = a.tyre_halfwidth

    # ---- rotating wheel mass: datasheet hub-motor weight minus the stator (see JSON) ----
    stator = 0.631
    m_rot = d['hub_motor_total_kg']['value'] - stator
    wheel_scale = m_rot / G['wheel_RR']['m_kg']
    wheels = {}
    for k in ('RR', 'RL', 'FR', 'FL'):
        m, c, Ic = group_mj(G['wheel_' + k], wheel_scale)
        I_axis = Ic[1, 1]                                      # spin axis = MJ Y
        I_perp = 0.5 * (Ic[0, 0] + Ic[2, 2])
        wheels[k] = (m, I_axis, I_perp)

    # ---- main chassis (+ optional lumped payload) ----
    main_g = G['main']
    if a.no_battery:
        rem = d['removable_from_main']
        main_g = subtract(main_g, [rem['battery'], rem['enclosure_tray'], rem['enclosure_cover']])
    parts = [group_mj(main_g)]
    if a.payload > 0:
        s = a.payload_size
        Ip = a.payload / 12.0 * np.diag([s[1]**2 + s[2]**2, s[0]**2 + s[2]**2, s[0]**2 + s[1]**2])
        parts.append((a.payload, np.array(a.payload_pos, float), Ip))
    mc, cc, Ic = combine(parts)

    mb, cb, Ib = group_mj(G['bogie'])
    ma, ca, Ia = {}, {}, {}
    Ia_ = {}
    for k in ('R', 'L'):
        ma[k], ca[k], Ia_[k] = group_mj(G['arm_' + k])

    # ---- geometry in MJ frame ----
    pivot_ground = np.array([0.0, 0.0, 0.0])
    rear_y = {'R': -geo['rear_wheel_centre_x'][0] / 1000.0, 'L': -geo['rear_wheel_centre_x'][1] / 1000.0}
    arm_p = {'R': np.array([0.0, -geo['arm_pivot_x'][0] / 1000.0, geo['arm_pivot_z'] / 1000.0]),
             'L': np.array([0.0, -geo['arm_pivot_x'][1] / 1000.0, geo['arm_pivot_z'] / 1000.0])}
    wheel_rear_rel = {k: np.array([0.0, rear_y[k], z_axle]) - arm_p[k] for k in ('R', 'L')}
    fl = geo['front_wheel_centre_y'] / 1000.0
    fy = {'R': -geo['front_wheel_centre_x'][0] / 1000.0, 'L': -geo['front_wheel_centre_x'][1] / 1000.0}

    # ---- suspension (rear arms) ----
    k_sp = sus['spring_rate_N_per_mm'] * 1000.0
    lev = sus['lever_to_strut_mm'] / 1000.0
    k_th = k_sp * lev**2                                       # N m / rad  (about the arm pivot, small-angle)
    q_ref = -(sus['spring_compression_at_rest_mm'] / 1000.0) / lev   # spring free position (rad); q>0 = bump
    lo, hi = -np.radians(sus['droop_limit_deg']), np.radians(sus['bump_limit_deg'])
    if a.rigid_arms:
        lo, hi = -1e-4, 1e-4
    th = np.radians(a.theta_max_deg)
    if a.lock_pivot:
        th = np.radians(0.001)

    def wheel_xml(name, pos, key, mat_note=''):
        m, Ia_x, Ip = wheels[key]
        return f'''<body name="{name}" pos="{pos[0]:.5f} {pos[1]:.5f} {pos[2]:.5f}">
          <joint name="{name}_j" type="hinge" axis="0 1 0" damping="{a.wheel_damping}"/>
          <inertial pos="0 0 0" mass="{m:.5f}" diaginertia="{Ip:.6g} {Ia_x:.6g} {Ip:.6g}"/>
          <geom name="{name}_g" type="cylinder" size="{r} {hw}" euler="1.5707963 0 0"
                friction="0.1 0.005 0.0001" contype="1" conaffinity="1" condim="3" rgba="0.12 0.12 0.12 1"/>
          <geom name="{name}_hub" type="cylinder" size="0.07 {hw+0.002}" euler="1.5707963 0 0" contype="0" conaffinity="0" rgba="0.6 0.6 0.65 1"/>
        </body>'''

    def arm_xml(k):
        ax = '-1 0 0' if k == 'R' else '1 0 0'                 # q > 0 = bump (wheel up) for both sides
        wn = 'wheel_' + k
        wk = 'R' + k
        arm_vis = (f'<geom name="v_arm_{k}" type="box" pos="0 {wheel_rear_rel[k][1]/2:.5f} {wheel_rear_rel[k][2]/2:.5f}" '
                   f'size="0.015 {abs(wheel_rear_rel[k][1])/2:.5f} 0.015" rgba="0.75 0.75 0.78 1" contype="0" conaffinity="0" group="1"/>')
        return f'''<body name="arm_{k}" pos="{arm_p[k][0]:.5f} {arm_p[k][1]:.5f} {arm_p[k][2]:.5f}">
        <joint name="arm_{k}_j" type="hinge" axis="{ax}" limited="true" range="{lo:.6f} {hi:.6f}"
               stiffness="{k_th:.4f}" springref="{q_ref:.6f}" damping="{a.arm_damping}"/>
        <inertial pos="{(ca[k]-arm_p[k])[0]:.5f} {(ca[k]-arm_p[k])[1]:.5f} {(ca[k]-arm_p[k])[2]:.5f}" mass="{ma[k]:.5f}" fullinertia="{fullinertia(Ia_[k])}"/>
        {arm_vis}
        {wheel_xml(wn, wheel_rear_rel[k], wk)}
      </body>'''

    # visual geoms (no collision)
    skip = set(d['boxes_battery_group']) if a.no_battery else set()
    vis_main = '\n      '.join(box_geom(b, np.zeros(3), '0.62 0.64 0.67 1' if 'plate' not in n and 'sheet' not in n and 'enclosure' not in n and 'battery case' not in n
                                         else ('0.85 0.85 0.88 1' if 'plate' in n or 'sheet' in n else ('0.20 0.55 0.30 0.9' if 'battery case' in n else '0.25 0.25 0.28 0.55')), n)
                            for n, b in d['boxes_main_mm'].items() if n not in skip)
    if a.payload > 0:
        s_ = a.payload_size; p_ = a.payload_pos
        vis_main += (f'\n      <geom name="v_payload" type="box" pos="{p_[0]:.4f} {p_[1]:.4f} {p_[2]:.4f}" size="{s_[0]/2:.4f} {s_[1]/2:.4f} {s_[2]/2:.4f}" '
                     f'rgba="0.95 0.55 0.1 0.45" contype="0" conaffinity="0" group="1"/>')
    vis_bogie = '\n        '.join(box_geom(b, np.zeros(3), '0.62 0.64 0.67 1', n) for n, b in d['boxes_bogie_mm'].items())

    tau = a.tau_max
    xml = f'''<mujoco model="chassis_nov2026">
  <!-- Generated by tools/build_chassis_nov2026.py from chassis/cad/chassis_nov2026.json. Do not hand-edit; change the generator or its options. -->
  <compiler angle="radian"/>
  <option timestep="{a.dt}" integrator="implicitfast" cone="elliptic" impratio="10" gravity="{terrain_gravity(a)}"/>
  <visual><global offwidth="1280" offheight="720"/></visual>
  <worldbody>
    <light pos="2 -2 4" dir="-0.4 0.4 -1" diffuse="0.8 0.8 0.8"/>
    <geom name="ground" type="plane" size="40 40 0.1" friction="{a.mu} 0.005 0.0001" contype="1" conaffinity="1" condim="3" rgba="0.80 0.82 0.80 1"/>
{terrain_xml(a)}    <body name="chassis" pos="0 0 {z0 + 0.0005}">
      <freejoint name="root"/>
      <inertial pos="{cc[0]:.5f} {cc[1]:.5f} {cc[2]:.5f}" mass="{mc:.5f}" fullinertia="{fullinertia(Ic)}"/>
      {vis_main}
      <site name="pivot_site" pos="0 0 0" size="0.01" rgba="1 0 0 1"/>
      <site name="F" pos="{fl:.5f} 0 {z_axle:.5f}" size="0.01" rgba="0 0 1 1"/>
      <site name="imu" pos="0 0 0" size="0.005"/>
      {wheel_xml('front_L', np.array([fl, fy['L'], z_axle]), 'FL')}
      {wheel_xml('front_R', np.array([fl, fy['R'], z_axle]), 'FR')}
      <body name="bogie" pos="0 0 0">
        <joint name="pivot" type="hinge" axis="0 0 1" damping="{a.pivot_viscous}" frictionloss="{a.pivot_coulomb}"
               limited="true" range="{-th:.6f} {th:.6f}"/>
        <inertial pos="{cb[0]:.5f} {cb[1]:.5f} {cb[2]:.5f}" mass="{mb:.5f}" fullinertia="{fullinertia(Ib)}"/>
        {vis_bogie}
        {arm_xml('L')}
        {arm_xml('R')}
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor name="tau_fL" joint="front_L_j" ctrllimited="true" ctrlrange="-{tau} {tau}"/>
    <motor name="tau_fR" joint="front_R_j" ctrllimited="true" ctrlrange="-{tau} {tau}"/>
    <motor name="tau_L" joint="wheel_L_j" ctrllimited="true" ctrlrange="-{tau} {tau}"/>
    <motor name="tau_R" joint="wheel_R_j" ctrllimited="true" ctrlrange="-{tau} {tau}"/>
  </actuator>
  <sensor>
    <jointpos name="s_pivot" joint="pivot"/>
    <jointpos name="s_arm_L" joint="arm_L_j"/>
    <jointpos name="s_arm_R" joint="arm_R_j"/>
    <jointvel name="s_w_fL" joint="front_L_j"/>
    <jointvel name="s_w_fR" joint="front_R_j"/>
    <jointvel name="s_w_L" joint="wheel_L_j"/>
    <jointvel name="s_w_R" joint="wheel_R_j"/>
    <gyro name="s_gyro" site="imu"/>
    <accelerometer name="s_acc" site="imu"/>
    <framequat name="s_quat" objtype="site" objname="imu"/>
  </sensor>
</mujoco>
'''
    info = dict(total_mass=mc + mb + sum(ma.values()) + sum(w[0] for w in wheels.values()),
                chassis_mass=mc, bogie_mass=mb, arm_mass=ma, wheel_mass=m_rot, k_theta=k_th, q_ref=q_ref,
                wheelbase=fl, front_track=abs(fy['R'] - fy['L']), rear_track=abs(rear_y['R'] - rear_y['L']),
                tyre_half_width=hw, chassis_com=cc.tolist())
    return xml, info


ARCH_DIR = {'pivot': 'pivot_bogie', 'skid': 'skid_steer', 'ackermann': 'ackermann', 'independent': 'independent_steer'}

def ackermann_fit(c, d_in_max, n=400):
    """Fit q_right = poly(q_left) (degree 4) for the Ackermann relation cot(dR) - cot(dL) = c over the steering range.
    Left wheel angle dL in [-d_out_max, +d_in_max]. Returns (coef c0..c4, d_out_max, max_fit_err_deg)."""
    cot = lambda x: 1.0 / np.tan(x)
    d_out_max = np.arctan(1.0 / (cot(d_in_max) + c))         # outer wheel angle when the inner wheel is at its limit
    dL = np.linspace(-d_out_max, d_in_max, n)
    dL = dL[np.abs(dL) > 1e-9]
    dR = np.arctan2(1.0, 1.0 / np.tan(dL) + c)                # cot dR = cot dL + c
    dR = np.where(dL < 0, dR - np.pi, dR)                     # keep the branch continuous through 0
    dL = np.append(dL, 0.0); dR = np.append(dR, 0.0)
    coef = np.polynomial.polynomial.polyfit(dL, dR, 4)
    err = np.degrees(np.max(np.abs(np.polynomial.polynomial.polyval(dL, coef) - dR)))
    return coef, d_out_max, err

def build_conv(a):
    """Skid steer / Ackermann / independent steering on the same chassis. Rear wheels sit on the same swing-arm suspension as the
    pivot-bogie design; front wheels are rigid as built. The bogie frame mass is lumped into the chassis so total mass matches."""
    d = json.load(open(os.path.join(HERE, 'cad', 'chassis_nov2026.json')))
    G = d['groups_cad_frame']; geo = d['geometry_mm']; sus = d['suspension_design_notes']
    r = geo['wheel_radius'] / 1000.0; z0 = 0.2996; z_axle = geo['wheel_centre_z'] / 1000.0; hw = a.tyre_halfwidth
    T = a.track; yw = T / 2.0
    fl = geo['front_wheel_centre_y'] / 1000.0
    stator = 0.631; m_rot = d['hub_motor_total_kg']['value'] - stator
    ws = m_rot / G['wheel_RR']['m_kg']
    m_, c_, Iw = group_mj(G['wheel_RR'], ws)
    wh = (m_, Iw[1, 1], 0.5 * (Iw[0, 0] + Iw[2, 2]))
    main_g = G['main']
    if a.no_battery:
        rem = d['removable_from_main']
        main_g = subtract(main_g, [rem['battery'], rem['enclosure_tray'], rem['enclosure_cover']])
    parts = [group_mj(main_g), group_mj(G['bogie'])]          # bogie frame mass lumped into the chassis
    if a.payload > 0:
        s = a.payload_size
        Ip = a.payload / 12.0 * np.diag([s[1]**2 + s[2]**2, s[0]**2 + s[2]**2, s[0]**2 + s[1]**2])
        parts.append((a.payload, np.array(a.payload_pos, float), Ip))
    mc, cc, Ic = combine(parts)
    # rear arms: same arm group as the pivot design, moved outward to the wider track
    lever = (geo['rear_wheel_centre_x'][0] - geo['arm_pivot_x'][0]) / 1000.0        # 0.1377 m
    arm_p0 = {'R': np.array([0.0, -geo['arm_pivot_x'][0] / 1000.0, geo['arm_pivot_z'] / 1000.0]),
              'L': np.array([0.0, -geo['arm_pivot_x'][1] / 1000.0, geo['arm_pivot_z'] / 1000.0])}
    arm_p = {'R': np.array([0.0, -(yw - lever), geo['arm_pivot_z'] / 1000.0]), 'L': np.array([0.0, (yw - lever), geo['arm_pivot_z'] / 1000.0])}
    arm = {}
    for k in ('R', 'L'):
        m, c, I = group_mj(G['arm_' + k]); arm[k] = (m, c - arm_p0[k], I)
    wrel = {'R': np.array([0.0, -lever, z_axle - geo['arm_pivot_z'] / 1000.0]),
            'L': np.array([0.0, lever, z_axle - geo['arm_pivot_z'] / 1000.0])}
    k_sp = sus['spring_rate_N_per_mm'] * 1000.0; lev = sus['lever_to_strut_mm'] / 1000.0
    k_th = k_sp * lev**2; q_ref = -(sus['spring_compression_at_rest_mm'] / 1000.0) / lev
    lo, hi = -np.radians(sus['droop_limit_deg']), np.radians(sus['bump_limit_deg'])
    if a.rigid_arms: lo, hi = -1e-4, 1e-4
    arch = a.arch
    km, kI = a.knuckle_mass, a.knuckle_mass * 0.02**2 * 2    # small knuckle: ASSUMED mass, ~2 cm radius of gyration
    sk = a.steer_kp, a.steer_kv, a.steer_fmax
    ack_note = ''

    def wheel(name, pos, indent):
        m, Ia_x, Ip = wh
        return f'''<body name="{name}" pos="{pos[0]:.5f} {pos[1]:.5f} {pos[2]:.5f}">
{indent}  <joint name="{name}_j" type="hinge" axis="0 1 0" damping="{a.wheel_damping}"/>
{indent}  <inertial pos="0 0 0" mass="{m:.5f}" diaginertia="{Ip:.6g} {Ia_x:.6g} {Ip:.6g}"/>
{indent}  <geom name="{name}_g" type="cylinder" size="{r} {hw}" euler="1.5707963 0 0" friction="0.1 0.005 0.0001" contype="1" conaffinity="1" condim="3" rgba="0.12 0.12 0.12 1"/>
{indent}  <geom name="{name}_hub" type="cylinder" size="0.07 {hw+0.002}" euler="1.5707963 0 0" contype="0" conaffinity="0" rgba="0.6 0.6 0.65 1"/>
{indent}</body>'''

    def steered(sname, wname, pos, rng, indent):
        lo_, hi_ = rng
        return f'''<body name="{sname}" pos="{pos[0]:.5f} {pos[1]:.5f} {pos[2]:.5f}">
{indent}  <joint name="{sname}_j" type="hinge" axis="0 0 1" limited="true" range="{lo_:.6f} {hi_:.6f}" damping="0.5"/>
{indent}  <inertial pos="0 0 0" mass="{km}" diaginertia="{kI:.6g} {kI:.6g} {kI:.6g}"/>
{indent}  {wheel(wname, (0, 0, 0), indent + '  ')}
{indent}</body>'''

    # ---- steering ranges and equality constraint ----
    eq = ''; acts = ''; sens = ''
    d_in = np.radians(a.steer_deg)                           # max INNER wheel angle (Ackermann) / max angle (independent: a.steer_deg_ind)
    if arch == 'ackermann':
        coef, d_out, err = ackermann_fit(T / fl, d_in)
        rngL = (-d_out, d_in); rngR = (-d_in, d_out)
        eq = (f'<equality><joint joint1="steer_fR_j" joint2="steer_fL_j" polycoef="{coef[0]:.8g} {coef[1]:.8g} {coef[2]:.8g} {coef[3]:.8g} {coef[4]:.8g}" '
              f'solref="0.002 1"/></equality>')
        acts = (f'<position name="steer_f" joint="steer_fL_j" kp="{sk[0]}" kv="{sk[1]}" ctrllimited="true" ctrlrange="{rngL[0]:.6f} {rngL[1]:.6f}" '
                f'forcelimited="true" forcerange="-{sk[2]} {sk[2]}"/>')
        ack_note = f'Ackermann linkage fit error {err:.3f} deg; inner max {a.steer_deg} deg, outer {np.degrees(d_out):.1f} deg'
        front = steered('steer_fL', 'front_L', (fl, yw, z_axle), rngL, '      ') + '\n      ' + steered('steer_fR', 'front_R', (fl, -yw, z_axle), rngR, '      ')
        sens = '<jointpos name="s_steer_f" joint="steer_fL_j"/>'
    elif arch == 'independent':
        s_ = np.radians(a.steer_deg_ind)
        front = steered('steer_fL', 'front_L', (fl, yw, z_axle), (-s_, s_), '      ') + '\n      ' + steered('steer_fR', 'front_R', (fl, -yw, z_axle), (-s_, s_), '      ')
        acts = ''.join(f'<position name="steer_{n}" joint="steer_{n}_j" kp="{sk[0]}" kv="{sk[1]}" ctrllimited="true" ctrlrange="{-s_:.6f} {s_:.6f}" forcelimited="true" forcerange="-{sk[2]} {sk[2]}"/>'
                       for n in ('fL', 'fR', 'rL', 'rR'))
        sens = ''.join(f'<jointpos name="s_steer_{n}" joint="steer_{n}_j"/>' for n in ('fL', 'fR', 'rL', 'rR'))
    else:   # skid: rigid front
        front = wheel('front_L', (fl, yw, z_axle), '      ') + '\n      ' + wheel('front_R', (fl, -yw, z_axle), '      ')

    def arm_xml(k):
        ax = '-1 0 0' if k == 'R' else '1 0 0'
        m, cr, I = arm[k]
        if arch == 'independent':
            rear = steered('steer_r' + k, 'wheel_' + k, wrel[k], (-np.radians(a.steer_deg_ind), np.radians(a.steer_deg_ind)), '        ')
        else:
            rear = wheel('wheel_' + k, wrel[k], '        ')
        vis = (f'<geom name="v_arm_{k}" type="box" pos="0 {wrel[k][1]/2:.5f} {wrel[k][2]/2:.5f}" size="0.015 {abs(wrel[k][1])/2:.5f} 0.015" '
               f'rgba="0.75 0.75 0.78 1" contype="0" conaffinity="0" group="1"/>')
        return f'''<body name="arm_{k}" pos="{arm_p[k][0]:.5f} {arm_p[k][1]:.5f} {arm_p[k][2]:.5f}">
        <joint name="arm_{k}_j" type="hinge" axis="{ax}" limited="true" range="{lo:.6f} {hi:.6f}" stiffness="{k_th:.4f}" springref="{q_ref:.6f}" damping="{a.arm_damping}"/>
        <inertial pos="{cr[0]:.5f} {cr[1]:.5f} {cr[2]:.5f}" mass="{m:.5f}" fullinertia="{fullinertia(I)}"/>
        {vis}
        {rear}
      </body>'''

    skip = set(d['boxes_battery_group']) if a.no_battery else set()
    skipb = {'bearing plate', 'bearing'}                       # no slewing bearing on the conventional chassis
    vis_main = '\n      '.join(box_geom(b, np.zeros(3), '0.62 0.64 0.67 1' if not any(t in n for t in ('plate', 'sheet', 'enclosure', 'battery case')) else
                                         ('0.85 0.85 0.88 1' if ('plate' in n or 'sheet' in n) else ('0.20 0.55 0.30 0.9' if 'battery case' in n else '0.25 0.25 0.28 0.55')), n)
                            for n, b in d['boxes_main_mm'].items() if n not in skip and n not in skipb)
    if a.payload > 0:
        s_ = a.payload_size; p_ = a.payload_pos
        vis_main += (f'\n      <geom name="v_payload" type="box" pos="{p_[0]:.4f} {p_[1]:.4f} {p_[2]:.4f}" size="{s_[0]/2:.4f} {s_[1]/2:.4f} {s_[2]/2:.4f}" '
                     f'rgba="0.95 0.55 0.1 0.45" contype="0" conaffinity="0" group="1"/>')
    tau = a.tau_max
    xml = f'''<mujoco model="chassis_nov2026_{arch}">
  <!-- Generated by chassis/build_chassis_nov2026.py --arch {arch}. Do not hand-edit. {ack_note} -->
  <compiler angle="radian"/>
  <option timestep="{a.dt}" integrator="implicitfast" cone="elliptic" impratio="10" gravity="{terrain_gravity(a)}"/>
  <visual><global offwidth="1280" offheight="720"/></visual>
  <worldbody>
    <light pos="2 -2 4" dir="-0.4 0.4 -1" diffuse="0.8 0.8 0.8"/>
    <geom name="ground" type="plane" size="40 40 0.1" friction="{a.mu} 0.005 0.0001" contype="1" conaffinity="1" condim="3" rgba="0.80 0.82 0.80 1"/>
{terrain_xml(a)}    <body name="chassis" pos="0 0 {z0 + 0.0005}">
      <freejoint name="root"/>
      <inertial pos="{cc[0]:.5f} {cc[1]:.5f} {cc[2]:.5f}" mass="{mc:.5f}" fullinertia="{fullinertia(Ic)}"/>
      {vis_main}
      <site name="F" pos="{fl:.5f} 0 {z_axle:.5f}" size="0.01" rgba="0 0 1 1"/>
      <site name="R" pos="0 0 {z_axle:.5f}" size="0.01" rgba="0 1 0 1"/>
      <site name="imu" pos="0 0 0" size="0.005"/>
      {front}
      {arm_xml('L')}
      {arm_xml('R')}
    </body>
  </worldbody>
  {eq}
  <actuator>
    <motor name="tau_fL" joint="front_L_j" ctrllimited="true" ctrlrange="-{tau} {tau}"/>
    <motor name="tau_fR" joint="front_R_j" ctrllimited="true" ctrlrange="-{tau} {tau}"/>
    <motor name="tau_L" joint="wheel_L_j" ctrllimited="true" ctrlrange="-{tau} {tau}"/>
    <motor name="tau_R" joint="wheel_R_j" ctrllimited="true" ctrlrange="-{tau} {tau}"/>
    {acts}
  </actuator>
  <sensor>
    <jointpos name="s_arm_L" joint="arm_L_j"/>
    <jointpos name="s_arm_R" joint="arm_R_j"/>
    <jointvel name="s_w_fL" joint="front_L_j"/>
    <jointvel name="s_w_fR" joint="front_R_j"/>
    <jointvel name="s_w_L" joint="wheel_L_j"/>
    <jointvel name="s_w_R" joint="wheel_R_j"/>
    <gyro name="s_gyro" site="imu"/>
    <accelerometer name="s_acc" site="imu"/>
    <framequat name="s_quat" objtype="site" objname="imu"/>
    {sens}
  </sensor>
</mujoco>
'''
    info = dict(total_mass=mc + 2 * arm['R'][0] + 4 * wh[0] + (0 if arch in ('skid',) else (2 if arch == 'ackermann' else 4) * km),
                chassis_mass=mc, wheelbase=fl, track=T, tyre_half_width=hw, note=ack_note, chassis_com=cc.tolist())
    return xml, info

def terrain_gravity(a):
    """Slope is modelled by tilting gravity on a flat world (equivalent for rigid bodies): +long = uphill along +x, +cross = downhill toward +y."""
    gg = 9.81; al = np.arctan(a.slope_pct / 100.0); be = np.arctan(a.cross_pct / 100.0)
    return f"{-gg*np.sin(al):.5f} {gg*np.sin(be):.5f} {-gg*np.cos(al)*np.cos(be):.5f}"

def terrain_xml(a):
    """Static terrain geoms. --terrain takes a comma list: hump:X  kerb:X  lowmu:X:LEN:MU   (X = world x of the feature start, m).
    hump  = IRC:99 style: 0.10 m high, 3.7 m wide, 17 m radius cylinder-arc (modelled as a capsule of radius 17 m, axis along y).
    kerb  = 1:12 ramp up to a 0.15 m high footpath (IRC:103 limits) that continues 20 m.
    lowmu = a thin patch with its own friction coefficient (priority 1 so its friction replaces the ground's)."""
    out = []
    for item in [t for t in (a.terrain or '').split(',') if t]:
        k = item.split(':'); kind = k[0]; x0 = float(k[1])
        if kind == 'hump':
            R, h, w = 17.0, 0.10, 3.7
            out.append(f'    <geom name="hump" type="capsule" size="{R} 5" pos="{x0 + w/2:.4f} 0 {h - R:.4f}" euler="1.5707963 0 0" friction="{a.mu} 0.005 0.0001" contype="1" conaffinity="1" condim="3" rgba="0.55 0.55 0.55 1"/>')
        elif kind == 'kerb':
            H = 0.15; Lr = 12 * H; al = np.arctan(1 / 12); t = 0.1; ln = np.hypot(Lr, H)
            cx = x0 + Lr / 2 + t / 2 * np.sin(al); cz = H / 2 - t / 2 * np.cos(al)
            out.append(f'    <geom name="kerb_ramp" type="box" size="{ln/2:.4f} 5 {t/2}" pos="{cx:.4f} 0 {cz:.4f}" euler="0 {-al:.6f} 0" friction="{a.mu} 0.005 0.0001" contype="1" conaffinity="1" condim="3" rgba="0.6 0.55 0.5 1"/>')
            out.append(f'    <geom name="footpath" type="box" size="10 5 {H/2}" pos="{x0 + Lr + 10:.4f} 0 {H/2}" friction="{a.mu} 0.005 0.0001" contype="1" conaffinity="1" condim="3" rgba="0.6 0.55 0.5 1"/>')
        elif kind == 'lowmu':
            ln, mu = float(k[2]), float(k[3])
            out.append(f'    <geom name="lowmu_patch" type="box" size="{ln/2} 12 0.0005" pos="{x0 + ln/2:.4f} 0 0" friction="{mu} 0.005 0.0001" priority="1" contype="1" conaffinity="1" condim="3" rgba="0.5 0.7 0.9 1"/>')
        else:
            raise SystemExit(f'unknown terrain item {item!r}')
    return '\n'.join(out)

def parse(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=None)
    ap.add_argument('--dt', type=float, default=0.002)
    ap.add_argument('--mu', type=float, default=0.8)                         # carried over from params.yaml (ASSUMED)
    ap.add_argument('--tau-max', dest='tau_max', type=float, default=6.1)     # carried over from params.yaml (estimate P/omega, NOT datasheet)
    ap.add_argument('--theta-max-deg', dest='theta_max_deg', type=float, default=70.0)   # carried over (ASSUMED stop)
    ap.add_argument('--pivot-coulomb', dest='pivot_coulomb', type=float, default=0.5)    # carried over (ASSUMED)
    ap.add_argument('--pivot-viscous', dest='pivot_viscous', type=float, default=0.2)    # carried over (ASSUMED)
    ap.add_argument('--wheel-damping', dest='wheel_damping', type=float, default=0.01)
    ap.add_argument('--arm-damping', dest='arm_damping', type=float, default=5.0)        # ASSUMED: design has a spring but no damper
    ap.add_argument('--tyre-halfwidth', dest='tyre_halfwidth', type=float, default=0.027)  # ASSUMED from "10 x 2.125 in" designation (54 mm)
    ap.add_argument('--payload', type=float, default=0.0, help='extra lumped mass (kg): conveyor, brushes, bin, load - not in this CAD file')
    ap.add_argument('--payload-pos', dest='payload_pos', type=float, nargs=3, default=[0.55, 0.0, 0.0],
                    help='payload COM (m) in chassis frame: x forward of pivot, y left, z above pivot plane (negative = below)')
    ap.add_argument('--payload-size', dest='payload_size', type=float, nargs=3, default=[0.5, 0.4, 0.3])
    ap.add_argument('--no-battery', dest='no_battery', action='store_true', help='remove battery, enclosure tray and cover (mass, inertia, visuals); battery platform stays')
    ap.add_argument('--preset', choices=['bare100'], help='bare100: no battery/box + 100 kg uniform slab over pivot-to-front-axle, centred at mid-wheelbase')
    ap.add_argument('--arch', choices=['pivot', 'skid', 'ackermann', 'independent'], default='pivot')
    ap.add_argument('--track', type=float, default=0.86, help='track for skid/ackermann/independent (both axles)')
    ap.add_argument('--steer-deg', dest='steer_deg', type=float, default=35.0, help='Ackermann: max INNER wheel angle (ASSUMED)')
    ap.add_argument('--steer-deg-ind', dest='steer_deg_ind', type=float, default=90.0, help='independent steering: max wheel angle (ASSUMED)')
    ap.add_argument('--steer-kp', dest='steer_kp', type=float, default=1500.0)       # ASSUMED steering position-loop gains / torque limit
    ap.add_argument('--steer-kv', dest='steer_kv', type=float, default=150.0)
    ap.add_argument('--steer-fmax', dest='steer_fmax', type=float, default=60.0)
    ap.add_argument('--knuckle-mass', dest='knuckle_mass', type=float, default=0.3)  # ASSUMED, per steered wheel
    ap.add_argument('--terrain', default='', help='e.g. hump:10  kerb:10  lowmu:8:6:0.3 (comma list)')
    ap.add_argument('--slope-pct', dest='slope_pct', type=float, default=0.0)
    ap.add_argument('--cross-pct', dest='cross_pct', type=float, default=0.0)
    ap.add_argument('--load-kg', dest='load_kg', type=float, default=None, help='with --preset bare100: replace the 100 kg uniform load by this mass (same slab)')
    ap.add_argument('--lock-pivot', action='store_true')
    ap.add_argument('--rigid-arms', action='store_true')
    a = ap.parse_args(argv)
    if a.preset == 'bare100':
        wb = json.load(open(os.path.join(HERE, 'cad', 'chassis_nov2026.json')))['geometry_mm']['front_wheel_centre_y'] / 1000.0
        a.no_battery = True; a.payload = 100.0
        a.payload_size = [wb, 0.60, 0.10]                   # ASSUMED: slab length = wheelbase, width 0.60 m (between the rail outer faces ~0.61), 0.10 m thick
        a.payload_pos = [wb / 2, 0.0, -0.1615 + 0.05]       # centred at mid-wheelbase, sitting on the side-rail tops (CAD z = -161.5 mm)
        if a.load_kg is not None: a.payload = a.load_kg
    if a.out is None:
        a.out = os.path.join(ROOT, 'robots', ARCH_DIR[a.arch], 'model', 'chassis_nov2026' + ('_bare100' if a.preset == 'bare100' else '') + '.xml')
    return a

def main():
    a = parse()
    xml, info = (build(a) if a.arch == 'pivot' else build_conv(a))
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    open(a.out, 'w').write(xml)
    print('wrote', a.out)
    for k, v in info.items():
        print(f'  {k}: {v}')

if __name__ == '__main__':
    main()
