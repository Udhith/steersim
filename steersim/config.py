"""Shared numbers for the steering study. Every value here is used identically by the MuJoCo and the Isaac Sim versions.

Values marked ASSUMED are not measured on the real robot. Keep them labelled when you write about them.
"""
import numpy as np

# ---- chassis geometry (from the CAD model of the Nov-2026 chassis) ----
L = 1.1089            # wheelbase, m (rear axle to front axle)
R_W = 0.125           # wheel radius, m
TRACK = {             # (front, rear) track width in m, measured between wheel centres
    'pivot': (0.860, 0.3254),
    'skid': (0.86, 0.86),
    'ackermann': (0.86, 0.86),
    'independent': (0.86, 0.86),
}
# Guidance point: where on the robot the path-following error is measured (x forward of the rear axle, m).
GUIDE_X = {'pivot': L, 'ackermann': 0.0, 'skid': L / 2, 'independent': L / 2}

# Robot outline used for the road-width envelope: (x forward of the rear axle, y left), m.
FOOT = np.array([(-0.125, -0.468), (-0.125, 0.468), (0.55, -0.468), (0.55, 0.468),
                 (1.30, -0.468), (1.30, 0.468), (1.30, 0.0), (-0.125, 0.0)])

# ---- actuators and contact (ASSUMED unless stated) ----
TAU_MAX = 6.1         # wheel motor torque limit, N m (ASSUMED: estimate from 36 V / 350 W, not a datasheet value)
MU = 0.8              # tyre-ground friction coefficient (ASSUMED)
WHEEL_KP, WHEEL_KI = 3.0, 10.0   # wheel speed PI loop, torque per (rad/s) and per rad
STEER_KP, STEER_KV, STEER_FMAX = 1500.0, 150.0, 60.0   # steering servo (ASSUMED)
ACKERMANN_INNER_MAX_DEG = 35.0   # ASSUMED
INDEPENDENT_MAX_DEG = 90.0       # ASSUMED

# ---- timing and noise ----
PHYS_DT = 0.002       # physics step, s (500 Hz); the wheel PI loop runs at this rate
CTRL_DT = 0.02        # path follower, s (50 Hz)
SETTLE_S = 1.0        # robot stands still this long before driving (lets the suspension settle)
POSE_NOISE_M = 0.02   # standard deviation of the measured position, m (ASSUMED)
YAW_NOISE_RAD = 0.01  # standard deviation of the measured heading, rad (about 0.57 deg, ASSUMED)
THETA_NOISE_RAD = np.radians(0.3)   # bogie angle sensor noise (ASSUMED)
DELAY_STEPS = 2       # pose measurement delay in control steps (2 x 20 ms = 40 ms, ASSUMED)
START_OFFSET_M = 0.3  # random lateral start offset, uniform in +-this
START_HEADING_DEG = 10.0   # random heading offset, uniform in +-this

# ---- metrics ----
METRIC_START_S = 8.0  # errors, energy and torque are counted after this time (start-up transient excluded)
SUCCESS_MAX_ERR = 0.30
SUCCESS_MAX_THETA_DEG = 69.0
SEEDS = list(range(1000, 1030))
PATHS = ['straight', 'circle5', 'circle3', 'scurve', 'corner90', 'uturn3', 'uturn1.5', 'slalom', 'figure8']
CONFIGS = {   # name: (architecture, changes from the defaults)
    'pivot': ('pivot', {}),
    'ackermann': ('ackermann', {}),
    'independent': ('independent', {}),
    # Skid steer starts exactly on the path, pointing along it (decision of 6 Dec 2026): it cannot correct even a 2 degree
    # heading error, so with the random start it failed the straight path too. Sensor noise and delay stay on.
    'skid': ('skid', {'start_offset': False}),
    'skid_relaxed': ('skid', {'tau_max': 48.0, 'mu': 0.5, 'start_offset': False}),
}
