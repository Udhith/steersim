"""Path definitions. A Path is a densely sampled curve with arc length s, tangent angle th and curvature kappa.
The follower projects the robot onto the path (nearest point); nothing here is indexed by time."""
import numpy as np

class Path:
    def __init__(self, x, y, name='path', ds=0.02):
        x = np.asarray(x, float); y = np.asarray(y, float)
        seg = np.hypot(np.diff(x), np.diff(y)); s = np.r_[0, np.cumsum(seg)]
        n = int(s[-1] / ds) + 1; ss = np.linspace(0, s[-1], n)
        self.x = np.interp(ss, s, x); self.y = np.interp(ss, s, y); self.s = ss
        self.ds = ss[1] - ss[0]; self.name = name; self.L = ss[-1]
        dx = np.gradient(self.x, self.ds); dy = np.gradient(self.y, self.ds)
        self.th = np.unwrap(np.arctan2(dy, dx))
        k = np.gradient(self.th, self.ds); w = int(0.3 / self.ds)
        self.kappa = np.convolve(np.pad(k, w, mode='edge'), np.ones(2 * w + 1) / (2 * w + 1), mode='valid')
    def nearest(self, px, py, hint=0, window=500):
        i0 = max(0, hint - 50); i1 = min(len(self.x), hint + window)
        return i0 + int(np.argmin((self.x[i0:i1] - px) ** 2 + (self.y[i0:i1] - py) ** 2))
    def errors(self, px, py, yaw, i):
        tx, ty = np.cos(self.th[i]), np.sin(self.th[i])
        ey = -(px - self.x[i]) * ty + (py - self.y[i]) * tx          # + = robot left of the path
        return ey, (yaw - self.th[i] + np.pi) % (2 * np.pi) - np.pi

def _line(x0, y0, th, L, n=None):
    t = np.linspace(0, L, int(L / 0.02) + 2)
    return x0 + t * np.cos(th), y0 + t * np.sin(th)

def straight(L=20.0):
    x, y = _line(0, 0, 0, L); return Path(x, y, f'straight_{L:g}m')

def circle(R=5.0, laps=1.0, lead=2.0):
    x0, y0 = _line(0, 0, 0, lead)
    a = np.linspace(0, 2 * np.pi * laps, int(2 * np.pi * laps * R / 0.02) + 2)
    cx, cy = lead, R
    x = np.r_[x0, cx + R * np.sin(a)]; y = np.r_[y0, cy - R * np.cos(a)]
    return Path(x, y, f'circle_R{R:g}')

def scurve(W=3.5, L=15.0, lead=3.0, tail=3.0):
    t = np.linspace(0, L, int(L / 0.02) + 2)
    x = np.r_[np.linspace(0, lead, 150, endpoint=False), lead + t, lead + L + np.linspace(0.02, tail, 150)]
    y = np.r_[np.zeros(150), W / 2 * (1 - np.cos(np.pi * t / L)), np.full(150, W)]
    return Path(x, y, f'scurve_{W:g}x{L:g}')

def _arc(cx, cy, R, a0, a1, left=True):
    a = np.linspace(a0, a1, max(int(abs(a1 - a0) * R / 0.02), 2))
    return cx + R * np.cos(a), cy + R * np.sin(a)

def corner90(R=2.5, lead=6.0, tail=6.0):
    """Straight, 90 deg left turn of centre-line radius R, straight."""
    x0, y0 = _line(0, 0, 0, lead); ax, ay = _arc(lead, R, R, -np.pi / 2, 0.0)
    x2, y2 = _line(lead + R, R, np.pi / 2, tail)
    return Path(np.r_[x0, ax, x2], np.r_[y0, ay, y2], f'corner90_R{R:g}')

def uturn(R=2.0, lead=5.0, tail=5.0):
    """Straight, 180 deg left U-turn of centre-line radius R, straight back (lane centres 2R apart)."""
    x0, y0 = _line(0, 0, 0, lead); ax, ay = _arc(lead, R, R, -np.pi / 2, np.pi / 2)
    x2, y2 = _line(lead, 2 * R, np.pi, tail)
    return Path(np.r_[x0, ax, x2], np.r_[y0, ay, y2], f'uturn_R{R:g}')

def slalom(A=1.0, lam=8.0, n=3, lead=3.0, tail=3.0):
    t = np.linspace(0, n * lam, int(n * lam / 0.02) + 2)
    x = np.r_[np.linspace(0, lead, 150, endpoint=False), lead + t, lead + n * lam + np.linspace(0.02, tail, 150)]
    y = np.r_[np.zeros(150), A * np.sin(2 * np.pi * t / lam), np.zeros(150)]
    return Path(x, y, f'slalom_A{A:g}_L{lam:g}')

def figure8(a=6.0):
    t = np.linspace(0, 2 * np.pi, int(2 * np.pi * a * 2 / 0.02))
    return Path(a * np.sin(t), a * np.sin(t) * np.cos(t), f'figure8_a{a:g}')

REGISTRY = {'straight': straight, 'circle5': lambda: circle(5.0), 'circle3': lambda: circle(3.0), 'scurve': scurve, 'corner90': corner90, 'uturn1.5': lambda: uturn(1.5), 'uturn2': lambda: uturn(2.0), 'uturn3': lambda: uturn(3.0),
            'uturn5': lambda: uturn(5.0), 'slalom': slalom, 'figure8': figure8}
