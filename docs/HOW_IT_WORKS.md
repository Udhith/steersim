# How the simulation works, step by step

This is the long version of the README's "How it works". It follows the order we built things in: the paths, the
chassis, the MuJoCo model, the Isaac Sim robot, contacts, the controller, scoring and the experiment.
Values marked **(A)** are assumptions, not measurements.

```mermaid
flowchart TD
    P["Path (Step 1)<br/>x, y points every 2 cm"] --> C
    D["Chassis and parameters (Step 2)<br/>CAD shapes + config.py"] --> M["MuJoCo model (Step 3)"]
    M --> U["URDF + JSON (Step 4)"]
    M --> E1["MuJoCo 3.16.0"]
    U --> E2["Isaac Sim 6.2 / PhysX"]
    C["Controller (Step 6)"] <--> E1
    C <--> E2
    E1 --> S["Scoring (Steps 7 and 8)"]
    E2 --> S
```

---

## Step 1: Making and entering a path

A path is a list of (x, y) points in metres. The code resamples it every 2 cm and works out, at each point, the
distance along the path, the direction of travel and the curvature (how sharply it bends). All of this lives in
`steersim/paths.py`, in the `Path` class. The curvature is averaged over 0.3 m on each side, so the controller does
not jerk where two pieces of a path meet.

We designed nine test paths by hand from simple geometric pieces, and chose the turn sizes around one number:
Ackermann's tightest turn, about 2.0 m radius (wheelbase ÷ tan 35° + half the track).

| Name | How it is built | Length | Tightest turn radius | What it checks |
|---|---|---|---|---|
| `straight` | One 20 m line | 20.0 m | none | Holding a line from a random start, with sensor noise |
| `circle5` | 2 m straight, then a full circle of radius 5 m | 33.4 m | 5.0 m | A steady, gentle turn |
| `circle3` | Same, radius 3 m | 20.9 m | 3.0 m | A steady, tighter turn |
| `scurve` | 3 m straight, half a cosine wave moving 3.5 m sideways over 15 m, 3 m straight | 21.5 m | 13.1 m | A lane change |
| `corner90` | 6 m straight, quarter circle of radius 2.5 m, 6 m straight | 15.9 m | 2.5 m | A street corner |
| `uturn3` | 5 m straight, half circle of radius 3 m, 5 m straight back | 19.4 m | 3.0 m | A U-turn Ackermann can make |
| `uturn1.5` | Same, radius 1.5 m | 14.7 m | 1.5 m | A U-turn tighter than Ackermann's limit |
| `slalom` | 3 m straight, three sine waves (±1.0 m, 8 m long each), 3 m straight | 33.4 m | 1.6 m in the waves | Repeated left–right changes |
| `figure8` | x = 6 sin t, y = 6 sin t cos t, one loop each way | 36.6 m | 1.3 m | Both turn directions and a self-crossing |

All paths start at the origin heading along +x, except the figure-8, which starts at its crossing at 45°. Most begin
with a straight, so the robot can correct its random start before the first curve. A dictionary called `REGISTRY`
maps each name to its function; scripts pick one with `--path`.

**Adding your own path:** write a function that returns `Path(x, y, 'name')`, add it to `REGISTRY`, and run any
script with `--path <name>`. Example that reads a CSV file with an `x,y` header:

```python
def from_csv(file='my_path.csv'):
    x, y = np.loadtxt(file, delimiter=',', skiprows=1, unpack=True)
    return Path(x, y, 'my_path')

REGISTRY['mypath'] = from_csv
```

**Keep joins smooth.** The slalom's sine wave starts at its steepest point, so the path turns about 37° within 4 cm
where it meets the straight. Even after averaging, that join is the tightest spot of any path (about 0.87 m radius),
and it is where the pivot bogie swings the most.

The follower searches for the nearest path point only near where it was last time, from about 1 m behind to 10 m
ahead. That is why the figure-8 works even though it crosses itself.

---

## Step 2: Describing the chassis and the four steering designs

Every shared number sits in `steersim/config.py`, which both physics engines read.

| Parameter | Value |
|---|---|
| Wheelbase (rear axle to front axle) | 1.109 m |
| Wheel radius | 0.125 m |
| Track (skid, Ackermann, independent) | 0.86 m |
| Track (pivot bogie) front / rear | 0.860 m / 0.325 m |
| Bare chassis mass + load | 32.2 kg + 100 kg = 132.2 kg |
| Motor torque limit per wheel (A) | 6.1 N m, estimated from a 36 V, 350 W hub motor |
| Tyre–ground friction coefficient (A) | 0.8 |
| Ackermann inner-wheel limit (A) | 35° |
| Independent steering range (A) | ±90° |
| Steering servo (A) | 1500 N m/rad stiffness, 150 N m s/rad damping, 60 N m limit |
| Pivot friction, dry / viscous (A) | 0.5 N m / 0.2 |
| Pivot stop | 70° |

**Where the masses come from.** The shapes come from our Fusion 360 CAD model, read through the Fusion API on
12 Nov 2026 and stored in `robots/chassis/cad/chassis_nov2026.json`. The CAD gives each part's volume, position and
inertia shape. Every part in the CAD file was set to steel, so its masses were not usable; masses come from assumed
densities per material instead (A): aluminium 2.7 g/cm³, ABS 1.05, printed clamps 1.2. The hub motor weight
(2.96 kg each) is a datasheet value; the battery (about 15.5 kg, a 36 V 50 Ah LiFePO4 pack) is assumed; the
suspension springs are our design values.

![Top views of the four steering designs](images/four_designs.svg)

All four designs use the same chassis and four drive motors; only the steering differs.

* **Skid steer:** four fixed wheels, no steering joints. It turns by driving the left and right wheels at different speeds.
* **Ackermann:** the front wheels steer like a car, about a turning centre on the rear-axle line, inner wheel limited to 35°.
* **Independent four-wheel steering:** each wheel has its own steering joint and turns to its own angle, up to ±90°.
* **Passive pivot bogie:** the front wheels are fixed to the chassis. The rear axle sits on a vertical pivot with no
  motor. The bogie angle is measured and steered only through the speeds of the two rear wheels.

---

## Step 3: Building the robot model in MuJoCo

A generator script, `robots/chassis/build_chassis_nov2026.py`, writes the MuJoCo model (MJCF, an XML format) from the
CAD data and `config.py`. The model file is never edited by hand; to change the robot, change the generator or its
options.

1. **Chassis:** a free-floating body. The 100 kg load is added to it as a box spread over the platform.
2. **Front wheels:** attached by spin joints. In Ackermann and independent steering, a steering knuckle (a vertical
   hinge with limits) sits just above each steered wheel.
3. **Rear suspension:** each rear wheel sits on a swing arm. The arm's hinge has a torsion spring (stiffness = spring
   rate × lever arm²), damping, a preload at rest, and bump and droop limits.
4. **Pivot bogie only:** the two rear arms hang from a bogie body that turns on a vertical hinge called `pivot`,
   limited to ±70°, with dry and viscous friction and no motor.

For Ackermann, the two front knuckles are linked by a fitted polynomial that stands in for the steering linkage, and
one position servo drives the left one. Independent steering has four knuckles, each with its own servo.

* One torque motor per wheel, limited to ±6.1 N m.
* Sensors read the wheel speeds, the pivot angle, the suspension arm angles and the steering angles.
* Time step 2 ms; implicit-fast integrator; elliptic friction cone with one friction coefficient.

MuJoCo is pinned to version 3.16.0. With that version the code reproduces the paper's MuJoCo results exactly
(`tests/test_mujoco_reference.py` checks this).

---

## Step 4: URDF modelling and importing the robot into Isaac Sim

Isaac Sim loads robots from URDF, so `robots/make_urdf.py` writes one URDF per design **from the compiled MuJoCo
model**. Both engines therefore get the same masses, centres of mass, inertias, joint axes and limits;
`tests/test_urdf_matches_mujoco.py` checks this body by body.

| MuJoCo model | URDF |
|---|---|
| Each body | A `<link>` with its mass, centre of mass and inertia |
| Each shape | A `<visual>`; shapes that touch the ground (the wheels) also get a `<collision>` |
| Steering, pivot and suspension hinges | `revolute` joints with their limits |
| Wheel spin joints | `continuous` joints |
| Chassis free joint | Nothing: the chassis is the floating base |

URDF cannot describe springs, motor limits, servo gains or joint friction. Those go into a small JSON file next to the
URDF, and the Isaac Sim scripts apply them after loading. Commands: `.venv-mujoco/bin/python robots/make_urdf.py --all`
for all four robots, or `--arch pivot` for one.

Importing into Isaac Sim (`isaac/common.py`):

1. Convert the URDF to USD once with Isaac Sim's URDF importer, with `fix_base=False` (a mobile robot must not be
   bolted to the world) and `robot_type='Wheeled'`.
2. Select the physics variant. In Isaac Sim 6.2 the importer leaves the file's "Physics" variant unselected; until it
   is set to `physx`, the robot has no rigid bodies and nothing drives.
3. Check that the robot has exactly one articulation root, the chassis.
4. Apply the JSON values as PhysX joint settings: steering servos and suspension springs become position drives, the
   pivot gets joint friction only, and the wheels get no drive (their torque is set every 2 ms by the speed loop).
5. Turn off sleeping, so a robot standing still is never frozen by PhysX.

The scene is a ground plane, Z up, in metres, with physics stepping every 2 ms on the CPU. One modelling difference:
in Isaac Sim, Ackermann drives each front wheel to its exact Ackermann angle with its own servo, instead of MuJoCo's
fitted linkage.

---

## Step 5: Contacts and collisions

Only the four wheels touch anything, and the only thing they touch is the ground. The frame, battery box, load,
suspension arms and wheel hubs are visual shapes with no collision, in both engines.

| Contact setting | MuJoCo | Isaac Sim (PhysX) |
|---|---|---|
| Wheel collision shape | Cylinder, radius 0.125 m | Same cylinder, from the URDF |
| Ground | Plane | Ground plane |
| Tyre–ground friction (A) | 0.8 on the ground; MuJoCo uses the larger of the two shapes' values | One material, static = dynamic = 0.8, no bounce, on the ground and on every wheel |
| Friction direction | Same in every direction | Same in every direction |

In Isaac Sim the friction material must be bound to the wheels as well as the ground. Without it, PhysX gives the
tyres its default friction of 0.5 and averages that with the ground's 0.8.

**Many robots in one scene that ignore each other.** The Isaac Sim experiment runs the 30 seeds of one design and
path as 30 robots at once, all starting at the world origin, on top of each other:

1. The physics scene uses inverted collision-group filtering: a group touches only the groups listed against it.
2. Each robot's group lists only itself and the ground.
3. The ground's group lists the ground and every robot.

So each robot drives as if it were alone. This is the same method as Isaac Sim's own cloner tool. We first placed
the robots 40 m apart instead, but the results changed with distance from the origin (robots 200 m out finished the
straight path up to 7 s early), so we discarded that layout.

---

## Step 6: The controller

One controller drives all four designs in both engines (`steersim/controller.py`, `steersim/episode.py`). Only the
last stage, which turns a speed and a turn rate into wheel commands, differs by design.

**Every 20 ms (50 Hz):**

1. **Measure.** Take the robot's pose from the physics engine, 40 ms old, with noise added: 2 cm on position,
   0.01 rad on heading, 0.3° on the bogie angle (all A).
2. **Find the robot on the path.** Locate the path point nearest the guidance point (Step 7) and work out the
   sideways error e_y, the heading error e_ψ and the path curvature κ there.
3. **Choose a speed.** Aim for 0.5 m/s, slower on tight curves so sideways acceleration stays under 0.5 m/s².
   Speed up at 0.3 m/s², brake at 0.4 m/s² to stop at the end, and never go below 0.15 m/s until the last metre.
4. **Choose a turn rate** with a Kanayama-type guidance law:

   ω = κ v − v (k_y e_y + k_ψ sin e_ψ),  with k_y = 2.0 per metre and k_ψ = 3.0

   The first term follows the path's own curve; the second pulls the robot back onto the path and lines it up.
5. **Allocate** speed and turn rate to wheel speeds and steering angles. Steering angles change by at most 90° per second.

| Design | How speed v and turn rate ω become wheel commands |
|---|---|
| Skid steer | Left wheels at v − ωT/2, right wheels at v + ωT/2 (T = track) |
| Ackermann | Turning centre on the rear-axle line at distance v/ω; front wheel angles from that geometry, inner wheel limited to 35°; each wheel's speed in proportion to its distance from the centre |
| Independent | Each wheel is turned to the direction its own point on the chassis is moving, at that point's speed (within ±90°; beyond that the wheel turns the other way and runs backwards) |
| Pivot bogie | Front wheels as skid steer. A target bogie angle comes from the curvature being asked for, ω ÷ v (limited to ±60°), and the difference between the two rear wheel speeds swings the bogie toward it |

**Every 2 ms (500 Hz):** each wheel's speed loop sets motor torque = 3.0 × speed error + 10.0 × its running sum,
capped at ±6.1 N m (the running sum is capped too, so it cannot wind up). The steering servos hold their angles.

---

## Step 7: The guidance point and the tracking error

The point compared with the path depends on the design. All three candidate points lie on the robot's centre line.

![The three reference points and the tracking error](images/guidance_point.svg)

| Design | Guidance point | Distance ahead of the rear axle | Why that point |
|---|---|---|---|
| Pivot bogie | Front-axle midpoint (F) | 1.109 m | The front wheels are fixed to the chassis, so this point can only move along the chassis heading. The bogie follows behind. |
| Ackermann | Rear-axle midpoint (R) | 0 m | The turning centre lies on the rear-axle line, so this point also moves only along the heading, like a car's rear axle. |
| Skid steer | Chassis midpoint (M) | 0.554 m | The middle of the four wheels, which a skid-steer robot turns about. |
| Independent | Chassis midpoint (M) | 0.554 m | All four wheels steer, so the middle point can be steered directly. |

How the error is measured:

1. Take the guidance point on the robot.
2. Find the nearest point on the path (stored every 2 cm).
3. Measure the distance between them at right angles to the path. Positive = robot left of the path.

The controller steers on a measured value that is noisy and 40 ms old. The score uses the true value from the
physics engine. In the terminal, `error at the guidance point` (every 5 s) is the error at that moment, and
`max_F`, `max_M`, `max_R` are the largest errors after the 8th second at the three points. Only the design's own
guidance point decides success: at most 0.30 m.

---

## Step 8: Running a test and scoring it

A test is one robot on one path with one random seed, recorded from the moment it starts driving until it reaches the
end of the path. Nothing after the finish is recorded.

1. **Place the robot.** The guidance point goes on the first path point. Pivot bogie, Ackermann and independent
   steering start off the path by a random amount: up to ±0.3 m sideways and ±10° in heading, set by the seed. Skid
   steer starts exactly on the path, because it could not correct even a 2° heading error. Sensor noise and delay
   stay on for every design.
2. **Settle.** The robot stands still for 1 s with its wheels held at zero speed while the suspension settles.
3. **Drive.** The controller runs every 20 ms and the physics every 2 ms.
4. **Finish.** The run ends when less than 0.1 m of path is left and the robot has slowed below 0.12 m/s, or when
   time runs out: path length ÷ 0.25 m/s + 20 s. Closing the Isaac Sim window ends a run early, with partial numbers.
5. **Score.** Errors, energy and torque count from the 8th second, so the first correction does not count.

| Metric | Meaning |
|---|---|
| `ok` | Reached the end, guidance-point error never over 0.30 m, bogie angle always under 69° (the stop is at 70°) |
| `completed` | Reached the end of the path, whatever the error |
| `t_end` | Time from the start of driving to the finish, s |
| `env_width` | Road width the robot sweeps: the furthest its outline reaches left and right of the path, added together, m. The outline runs from 0.125 m behind the rear axle to 1.30 m ahead of it, 0.936 m wide |
| `energy_J_per_m` | Wheel motor power (torque × wheel speed, positive part only) over the run, divided by distance, J/m |
| `steer_energy_J_per_m` | The same for the steering servos, J/m |
| `tau2_per_m` | Motor torque squared over time, divided by distance; a measure of how hard the motors work |
| `max_theta_deg` | Largest bogie angle, pivot bogie only |

The paper's energy column is the total of wheel and steering energy; the terminal's `energy_J_per_m` is the wheel
part only.

---

## Step 9: The full experiment and the check between the engines

The main experiment is 5 configurations × 9 paths × 30 seeds = 1,350 runs at 0.5 m/s, once in MuJoCo and once in
Isaac Sim. The configurations are the four designs plus a "relaxed" skid steer with 48 N m motors on friction 0.5.

| | MuJoCo | Isaac Sim 6.2 |
|---|---|---|
| Seeds | 1000 to 1029 | Same |
| How runs are grouped | One robot at a time | The 30 seeds of a design and path as 30 robots in one scene |
| Hardware | Runs on the CPU, no GPU needed | 395 min on a laptop with a Ryzen 9 8940HX, an RTX 5070 Ti Laptop GPU and 16 GB of RAM |

* The engines agreed on pass or fail in 1,290 of 1,350 runs (95.6 %), and on the pass count for 43 of the 45
  design–path pairs.
* The two exceptions were already close to a limit in MuJoCo: the pivot bogie reached 65.3° on the slalom in MuJoCo
  but hit its 70° stop in every Isaac Sim run, and the relaxed skid steer passed the S-curve in MuJoCo but not in Isaac Sim.
* For runs that passed in both, the swept road width differed by 0.003 m in the median.
* Energy differed most: Isaac Sim's mean was 0.65 to 2.27 times MuJoCo's, depending on design and path.

Runs are repeatable: the same run made with the Isaac Sim window open and without it gave the same finish time, road
width and energy to three decimals (checked on the figure-8 for the pivot bogie, Ackermann and independent steering).
