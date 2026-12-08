"""Path follower shared by all four robots, plus the per-architecture allocation layer.

Copied from the MuJoCo study (sim/controllers.py) with the geometry passed in instead of imported,
so that the same code drives the MuJoCo and the Isaac Sim robots.

Guidance law (Kanayama type, in path coordinates, evaluated at the robot's guidance point G):
    omega = kappa_path * v - v * (k_y * e_y + k_psi * sin(e_psi))
G is the front-axle midpoint for the pivot bogie, the rear-axle midpoint for Ackermann, and mid-wheelbase for skid / independent steering.
Speed: v_set limited by lateral acceleration, a start ramp and a braking ramp to the path end. Nothing is indexed by time."""
import numpy as np
from . import config as C


class Follower:
    def __init__(self, arch, v_set=0.5, ky=2.0, kpsi=3.0, ktheta=6.0, a_lat=0.5, a_acc=0.3, a_dec=0.4, v_min=0.15, dt=0.02,
                 L=C.L, R_w=C.R_W, track=None, guide_x=None, ackermann_max_deg=C.ACKERMANN_INNER_MAX_DEG,
                 independent_max_deg=C.INDEPENDENT_MAX_DEG):
        self.arch, self.v_set, self.ky, self.kpsi, self.kth = arch, v_set, ky, kpsi, ktheta
        self.a_lat, self.a_acc, self.a_dec, self.v_min, self.dt = a_lat, a_acc, a_dec, v_min, dt
        self.L, self.r = L, R_w
        self.Tf, self.Tr = track or C.TRACK[arch]
        self.gx = C.GUIDE_X[arch] if guide_x is None else guide_x
        self.idx = 0; self.v = 0.0; self.theta_d_prev = 0.0; self.th_dot_f = 0.0; self.tau_thd = 0.25
        self.max_steer = {'ackermann': np.radians(ackermann_max_deg), 'independent': np.radians(independent_max_deg)}.get(arch, 0.0)

    def guidance(self, pose_g, path):
        """pose_g = (x, y, yaw) of the guidance point (yaw = body yaw). Returns v, omega and diagnostics."""
        x, y, yaw = pose_g
        self.idx = path.nearest(x, y, self.idx)
        ey, epsi = path.errors(x, y, yaw, self.idx)
        kap = path.kappa[self.idx]
        remaining = path.L - path.s[self.idx]
        v_lim = min(self.v_set, np.sqrt(self.a_lat / max(abs(kap), 1e-6)))
        v_tgt = min(v_lim, np.sqrt(2 * self.a_dec * max(remaining - 0.05, 0.0)))
        v_tgt = v_tgt if remaining < 1.0 else max(v_tgt, self.v_min)
        self.v = float(np.clip(v_tgt, self.v - self.a_dec * self.dt, self.v + self.a_acc * self.dt))
        om = kap * self.v - self.v * (self.ky * ey + self.kpsi * np.sin(epsi))
        return self.v, om, dict(ey=ey, epsi=epsi, kappa=kap, remaining=remaining)

    def allocate(self, v, om, theta=0.0):
        """Returns (wheel speed references [fL, fR, rL, rR] in rad/s, steering command dict in rad)."""
        a = self.arch; r = self.r; L = self.L
        if a == 'skid':
            vl, vr = v - om * self.Tf / 2, v + om * self.Tf / 2
            return np.array([vl, vr, vl, vr]) / r, {}
        if a == 'ackermann':                                   # v = rear-axle midpoint speed, turn centre on the rear-axle line
            T = self.Tf
            if abs(om) < 1e-4 or abs(v) < 1e-3:
                return np.full(4, v / r), {'steer_f': 0.0}
            yc = v / om
            dL = float(np.arctan(L / (yc - T / 2))) if abs(yc - T / 2) > 1e-6 else np.pi / 2
            lo = -np.arctan(1.0 / (1 / np.tan(self.max_steer) + T / L)); hi = self.max_steer
            dL = float(np.clip(dL, lo, hi))
            dist = np.array([np.hypot(L, yc - T / 2), np.hypot(L, yc + T / 2), abs(yc - T / 2), abs(yc + T / 2)])
            sp = np.sign(v) * abs(om) * dist
            return sp / r, {'steer_f': dL}
        if a == 'independent':                                  # v = speed of mid-wheelbase point; each wheel gets its rigid-body velocity
            T = self.Tf; xm = L / 2
            pts = {'fL': (L, T / 2), 'fR': (L, -T / 2), 'rL': (0.0, T / 2), 'rR': (0.0, -T / 2)}
            w = []; st = {}
            for n, (xw, yw) in pts.items():
                vx, vy = v - om * yw, om * (xw - xm)
                ang = np.arctan2(vy, vx); sp = np.hypot(vx, vy)
                if ang > np.pi / 2: ang -= np.pi; sp = -sp
                if ang < -np.pi / 2: ang += np.pi; sp = -sp
                st['steer_' + n] = float(np.clip(ang, -self.max_steer, self.max_steer)); w.append(sp / r)
            return np.array(w), st
        if a == 'pivot':                                        # v = front-axle midpoint speed; alignment loop on the bogie angle
            vF = max(v, 0.05); kap = om / vF
            th_d = float(np.clip(np.arctan(-L * kap), -np.radians(60), np.radians(60)))
            th_raw = (th_d - self.theta_d_prev) / self.dt; self.theta_d_prev = th_d
            self.th_dot_f += (th_raw - self.th_dot_f) * self.dt / (self.tau_thd + self.dt); th_dot = self.th_dot_f
            om_b = om + th_dot + self.kth * (th_d - theta)
            vb = vF / max(np.cos(th_d), 0.5)
            wf = np.array([v - om * self.Tf / 2, v + om * self.Tf / 2]) / r
            wr = np.array([vb - om_b * self.Tr / 2, vb + om_b * self.Tr / 2]) / r
            return np.r_[wf, wr], {}
        raise ValueError(a)


def rate_limit(cmd, prev, dt, rate=np.radians(90.0)):
    """Limit how fast each steering command may change (90 deg/s)."""
    out = {}
    for k, v in cmd.items():
        p = prev.get(k, v); out[k] = float(p + np.clip(v - p, -rate * dt, rate * dt))
    return out


def ackermann_right_angle(d_left, track=C.TRACK['ackermann'][0], L=C.L):
    """Right front wheel angle that matches a left wheel angle under exact Ackermann geometry: cot(dR) = cot(dL) + T/L.
    The MuJoCo model couples the two wheels with a fitted polynomial; Isaac Sim drives each wheel to this angle."""
    if abs(d_left) < 1e-9:
        return 0.0
    return float(np.arctan(1.0 / (1.0 / np.tan(d_left) + track / L)))
