# steersim 🛞 — which steering system should your robot have?

![The robot following a figure-8 path in NVIDIA Isaac Sim](docs/images/isaac_figure8.png)

![Python 3.12](https://img.shields.io/badge/Python-3.12-3776AB)
![MuJoCo 3.16.0](https://img.shields.io/badge/MuJoCo-3.16.0-0072B2)
![Isaac Sim 6.2](https://img.shields.io/badge/NVIDIA%20Isaac%20Sim-6.2-76B900)
![Ubuntu 24.04](https://img.shields.io/badge/tested%20on-Ubuntu%2024.04-E95420)
![License: MIT](https://img.shields.io/badge/license-MIT-lightgrey)

We had one robot chassis and four ways to steer it. Instead of arguing about it over chai, we built a simulator,
put all four steering designs on the same chassis, and made them race the same nine paths. Thirty times each.
In two different physics engines.

This repository is that simulator. Everything we used for our paper is in here: the robot models, the paths, the
controller, the scripts that ran 2,700 simulated test drives, and the results they produced.

> **TL;DR**
> * 4 steering designs × 9 paths × 30 random starts = **1,350 runs**, done once in **MuJoCo** and once in **NVIDIA Isaac Sim**.
> * The full Isaac Sim experiment runs **in the terminal, no window, in about 6 to 7 hours** on a gaming laptop.
>   You can also **watch any single run live** in a 3D window (commands below).
> * No NVIDIA GPU? The MuJoCo side runs on any CPU, and a single test drive takes about 2 seconds.
> * Simulation only: nothing here was measured on a physical robot. The assumptions are listed further down.

---

## Contents

1. [Meet the four contenders](#-meet-the-four-contenders)
2. [The results in one minute](#-the-results-in-one-minute)
3. [What you need](#-what-you-need)
4. [Quick start: no GPU, five minutes](#-quick-start-no-gpu-five-minutes)
5. [Installing Isaac Sim 6.2](#-installing-isaac-sim-62)
6. [The full experiment, step by step (the 6–7 hour one)](#-the-full-experiment-step-by-step)
7. [Watching the robots](#-watching-the-robots-the-fun-part)
8. [How it works](#-how-it-works)
9. [Learn Isaac Sim with lessons 1 to 6](#-learn-isaac-sim-with-lessons-1-to-6)
10. [Make it your own](#-make-it-your-own)
11. [What is in the box](#-what-is-in-the-box)
12. [Checks without Isaac Sim](#-checks-without-isaac-sim)
13. [Troubleshooting](#-troubleshooting-problems-we-actually-hit)
14. [FAQ](#-faq)
15. [Assumptions and limitations](#-assumptions-and-limitations)
16. [Roadmap](#-roadmap)
17. [Citing, licence and credits](#-citing-licence-and-credits)

---

## 🚗 Meet the four contenders

Same chassis, same four hub motors, same 100 kg of load, same controller. Only the steering changes.

![Top views of the four steering designs](docs/images/four_designs.svg)

| Design | How it turns | Personality |
|---|---|---|
| **Skid steer** | No steering joints at all. The left wheels slow down, the right ones speed up, and the tyres scrub sideways. | The simplest build, but it has to drag its tyres sideways to turn. |
| **Ackermann** | The front wheels steer like a car, the inner one more than the outer (limit 35°). | Smooth and familiar, but it cannot turn tighter than about 2.0 m radius. |
| **Independent four-wheel steering** | Every wheel has its own steering joint and turns to its own angle (up to ±90°). | Can do almost anything, at the price of four extra steering motors. |
| **Passive pivot bogie** | Front wheels are fixed to the chassis. The rear axle sits on a vertical pivot with **no motor**: the two rear wheel speeds swing it. | The clever one: it steers without a steering motor. |

The chassis is a campus waste-collection robot: wheelbase 1.109 m, wheel radius 0.125 m, 32.2 kg bare,
132.2 kg with its 100 kg load.

---

## 🏁 The results in one minute

A run **passes** if the robot reaches the end of the path, never strays more than **0.30 m** from it (after the
first 8 seconds), and, for the pivot bogie, keeps the bogie under 69° (the mechanical stop is at 70°).

| Design | Passed in MuJoCo | Passed in Isaac Sim | Paths it could not do | Mean road width swept, MuJoCo / Isaac Sim |
|---|---|---|---|---|
| Passive pivot bogie | 100 % | 88.9 % | Isaac Sim only: the slalom | 1.29 m / 1.35 m |
| Independent four-wheel steering | 100 % | 100 % | none | 1.10 m / 1.12 m |
| Ackermann | 66.7 % | 66.7 % | U-turn 1.5 m, slalom, figure-8 | 2.04 m / 2.05 m |
| Skid steer | 11.1 % | 11.1 % | every curve (straight line only) | 14.76 m / 5.66 m |
| Skid steer, "relaxed" (48 N m motors, friction 0.5) | 22.2 % | 11.1 % | every curve except the S-curve (MuJoCo); every curve (Isaac Sim) | 2.13 m / 2.19 m |

*Pass rates are out of 270 runs per design (9 paths × 30 seeds). Road width is the mean over all 270 runs.*

What we take from it:

* **Independent steering and the pivot bogie** handled everything in MuJoCo. The pivot bogie lost only the slalom
  in Isaac Sim, where it hits its 70° stop at one sharp joint in the path (see the [FAQ](#-faq)).
* **Ackermann failed exactly the three paths that are tighter than its ~2.0 m turning radius.** Geometry wins.
* **Skid steer cannot turn this chassis** with the assumed 6.1 N m motors. It drove the straight line perfectly and
  nothing else. Even with about eight times the motor torque on slippery ground, it only added the gentle S-curve,
  and only in MuJoCo.
* **The two engines agreed on pass or fail in 1,290 of 1,350 runs (95.6 %)**, and on the pass count for 43 of the
  45 design–path pairs. For runs that passed in both, road widths differed by 0.003 m (median). Energy did **not** carry over between engines
  (Isaac Sim's mean was 0.65 to 2.27 times MuJoCo's), so we only compare energy within one engine.

![Pass counts and road width in both engines](docs/images/two_engines.png)

Where the robots actually drove (seed 1000). Solid lines are MuJoCo, dashed lines are Isaac Sim; where you cannot see
a dashed line, it is hiding under the solid one:

![Robot tracks on four paths in both engines](docs/images/tracks.png)

![Tracking error over time on the S-curve and the slalom](docs/images/error_vs_time.png)

---

## 🧰 What you need

| For | You need |
|---|---|
| The MuJoCo side (checks, quick runs, the MuJoCo viewer, the figures) | Linux with Python 3 and `venv` (`sudo apt install python3-venv`). No GPU. We used Ubuntu 24.04. |
| The Isaac Sim side (the 6–7 hour experiment, the 3D window) | Linux (Ubuntu 22.04 or 24.04), an **NVIDIA RTX GPU** with a working driver, and **Isaac Sim 6.2** unpacked at `~/apps/isaac-sim` |
| Uploading results, cloning | `git` (`sudo apt install git`) |

The machine every result in this repo came from:

| Part | What we had |
|---|---|
| Laptop | ASUS ROG Strix |
| CPU | AMD Ryzen 9 8940HX (16 cores, 32 threads) |
| GPU | NVIDIA GeForce RTX 5070 Ti Laptop GPU, 12 GB, driver 580.178.04 (later 580.196.07) |
| RAM | 16 GB. NVIDIA's compatibility checker asks for 32 GB and flagged this, but everything ran fine. |
| OS | Ubuntu 24.04.5 LTS |

---

## 🚀 Quick start: no GPU, five minutes

Clone the repo and set up the MuJoCo side. You need an internet connection for the setup step.

```bash
git clone https://github.com/Udhith/steersim.git
cd steersim
bash run_paper.sh setup      # makes a Python venv (.venv-mujoco) with numpy, mujoco 3.16.0 and matplotlib
bash run_paper.sh check      # about a minute: checks everything except Isaac Sim itself
```

Now drive the pivot bogie through the slalom. It takes about 2 seconds and prints one result per line:

```bash
.venv-mujoco/bin/python mujoco/backend_mujoco.py --arch pivot --path slalom --seed 1000
```

Look for `ok   True` at the bottom. Want to *see* it? Open MuJoCo's own 3D viewer (needs a screen, not a GPU):

```bash
.venv-mujoco/bin/python mujoco/watch.py --config pivot --path slalom
```

The orange line is the path. Left-drag rotates the view, right-drag moves it, scroll zooms. When the run ends the
robot stays where it finished and the results are printed in the terminal; close the window to quit.

---

## 💻 Installing Isaac Sim 6.2

We used the zip ("standalone") build of Isaac Sim 6.2. NVIDIA's documentation lives at
[docs.isaacsim.omniverse.nvidia.com/6.2.0](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/); its installation
section has the download.

1. **Download and unpack** it so that `~/apps/isaac-sim/python.sh` exists:

   ```bash
   mkdir -p ~/apps/isaac-sim
   unzip ~/Downloads/isaac-sim-*.zip -d ~/apps/isaac-sim     # use the actual name of the file you downloaded
   ls ~/apps/isaac-sim/python.sh                            # should print the path back
   ```

2. **Check your computer** with NVIDIA's own checker:

   ```bash
   cd ~/apps/isaac-sim && ./isaac-sim.compatibility_check.sh
   ```

   It may complain about RAM if you have less than 32 GB. Ours did, and it still worked.

3. **Check the GPU driver** is alive:

   ```bash
   nvidia-smi
   ```

   You should see your GPU listed. If you see `couldn't communicate with the NVIDIA driver`, jump to
   [Troubleshooting](#-troubleshooting-problems-we-actually-hit).

4. **Optional: warm up the shader cache.** The very first Isaac Sim window can sit black for 5–10 minutes while it
   compiles shaders. You can do that once in advance:

   ```bash
   cd ~/apps/isaac-sim && ./warmup.sh
   ```

   On a laptop with two GPUs (like an AMD integrated GPU plus an NVIDIA one) you do not need to pick one: Isaac Sim
   uses the NVIDIA GPU by itself.

Isaac Sim somewhere else? Put `ISAAC_SIM_DIR=/path/to/isaac-sim` in front of any `run_paper.sh` command.
Installed with pip instead? Activate that venv and use `ISAAC_SIM_DIR=pip`.

---

## 🧪 The full experiment, step by step

Everything goes through one script, `run_paper.sh`, one stage at a time. **It all runs in the terminal.** The long
stages open no window at all; you watch progress lines scroll by, and you can
[watch single runs in 3D](#-watching-the-robots-the-fun-part) whenever you like.

| Step | Command | Time on our laptop | What happens |
|---|---|---|---|
| 0 | `bash run_paper.sh setup` | a couple of minutes | Python venv for the MuJoCo side (once) |
| 1 | `bash run_paper.sh check` | about 1 minute | Tests without Isaac Sim |
| 2 | `bash run_paper.sh smoke` | several minutes (not timed) | A few short Isaac Sim runs: do the robots load, drive and match MuJoCo? |
| 3 | `bash run_paper.sh verify` | about 20 minutes | 30 robots at once on two paths, checked robot by robot against MuJoCo |
| 4 | `bash run_paper.sh full` | **6 to 7 hours** (ours: 395 min) | The whole experiment: 5 configurations × 9 paths × 30 seeds, no window |
| 5 | `bash run_paper.sh compare` | seconds | Your Isaac Sim results against MuJoCo, seed by seed: a table and a figure |
| 6 | `bash run_paper.sh tracks` | about 15 minutes | 15 single runs for the path figures (3 designs × 5 paths, seed 1000) |
| 7 | `bash run_paper.sh pack` | seconds | Everything from `results/isaac/` in one `.tar.gz` in your home folder |

Or let it do steps 2 to 5 in one go: `bash run_paper.sh all`.

### Before you start the 6–7 hour run

* **Keep the laptop plugged in and the lid open.** The script asks Ubuntu not to sleep while it runs, but a flat
  battery wins every argument.
* **Ctrl+C stops it safely.** Run the same command again later and it carries on where it stopped; finished
  design–path pairs are kept.
* **Use Ctrl+C, never Ctrl+Z.** Ctrl+Z only pauses Isaac Sim in the background, and the paused copy jams every later
  launch (see [Troubleshooting](#-troubleshooting-problems-we-actually-hit)).

### What you will see

The experiment works through 45 batches. Each batch is one design on one path, with its 30 seeds running as 30
robots in the same scene. Real lines from our run:

```text
[1/45] pivot         straight   ok 30/30      351 s   (total    351 s)
[2/45] ackermann     straight   ok 30/30      386 s   (total    737 s)
[3/45] independent   straight   ok 30/30      481 s   (total   1218 s)
[4/45] skid          straight   ok 30/30      306 s   (total   1524 s)
[5/45] skid_relaxed  straight   ok 30/30      307 s   (total   1831 s)
[6/45] pivot         circle5    ok 30/30      570 s   (total   2401 s)
...
Done. 1350 runs in results/isaac/main_isaac.csv
```

`ok 30/30` means all 30 robots in that batch passed. Expect to see `ok 0/30` too: that is skid steer meeting a curve.

### Where the results go

| File | What is in it |
|---|---|
| `results/isaac/main_isaac.csv` | One row per run: pass or fail, finish time, errors, road width, energy, torque |
| `results/isaac/compare_isaac_mujoco.csv`, `fig_isaac_vs_mujoco.png` | From `compare` |
| `results/isaac/lesson04_<design>_<path>_1000.csv` | From `tracks`: the robot's position every 20 ms |
| `results/isaac/logs/` | A log for every stage, plus `hardware.txt` |

`results/isaac/` is yours and is not uploaded to git. The results we used in the paper are kept separately in
`results/isaac_reference/` and `results/mujoco/`.

---

## 👀 Watching the robots (the fun part)

### In Isaac Sim's 3D window

Any design, any path, any seed, at real speed:

```bash
cd ~/steersim
~/apps/isaac-sim/python.sh isaac/lesson04_follow_path.py --arch pivot --path slalom --seed 1000 --realtime 1
```

![The Isaac Sim window during a run](docs/images/isaac_window.png)

* The window takes a minute or two to open (longer the very first time). If Ubuntu asks whether to
  **Force Quit** or **Wait**, click **Wait**.
* The orange line is the path. Camera: scroll to zoom, **Alt + left-drag** to orbit, **right-click + W A S D** to fly.
* The terminal prints the error every 5 seconds, then a table comparing this run with MuJoCo's run of the same seed:

![What lesson 4 prints in the terminal](docs/images/terminal_lesson4.png)

* To finish, **close the window** (or press Ctrl+C in the terminal).

> ⚠️ **After the finish line the robot may wander off on its own.** Data is recorded only from the moment the robot
> starts driving until it reaches the end of the path (or runs out of time). After that the script stops controlling
> it and the wheels keep their last motor torque, so in the window it may drive away in a random direction. This does
> not affect any result: the metrics and the run log were already saved at the finish.
>
> **Do not press Isaac Sim's Stop and Play buttons** while a script is running. The script cannot be restarted that
> way and Isaac Sim may crash.

Some runs worth watching:

| Command flags | What you will see |
|---|---|
| `--arch pivot --path slalom` | The bogie swinging hard at the sharp joints where the slalom starts and ends |
| `--arch ackermann --path uturn1.5` | Ackermann running wide: the U-turn is tighter than it can steer |
| `--arch independent --path figure8` | Neat and boring, in the best way |
| `--arch skid --path straight` | Skid steer doing the one thing it does well |
| `--arch skid --path circle3` | Skid steer trying its best to turn, and sliding off the path |
| add `--realtime 2` | Twice as fast. `--realtime 0` is as fast as your computer goes |

![Close-up of a robot taking the U-turn in Isaac Sim](docs/images/isaac_uturn_closeup.png)

### In MuJoCo's 3D viewer (no NVIDIA GPU needed)

```bash
.venv-mujoco/bin/python mujoco/watch.py --config ackermann --path uturn1.5
.venv-mujoco/bin/python mujoco/watch.py --config independent --path figure8 --speedup 4
```

Same controller, same noise, same metrics as the MuJoCo results. Here the robot does stay put after the finish:
the viewer simply stops the simulation.

### As plots

```bash
.venv-mujoco/bin/python isaac/check_batch.py results/isaac_reference/main_isaac.csv          # robot-by-robot table
.venv-mujoco/bin/python isaac/paper_figure_crosscheck.py --out results/isaac                # pass counts + road width figure
.venv-mujoco/bin/python isaac/paper_figure_tracks.py --out results/isaac                    # tracks + error-over-time figures
```

The two figure scripts draw the paper's figures from the results in this repo and write PNG and PDF files to the
folder you give with `--out`.

---

## 🧠 How it works

The short version is below. The long version, with every number, is in [docs/HOW_IT_WORKS.md](docs/HOW_IT_WORKS.md).

```mermaid
flowchart TD
    P["Path<br/>x, y points every 2 cm"] --> C
    D["Chassis and parameters<br/>CAD shapes + config.py"] --> M["MuJoCo model<br/>bodies, joints, springs, 4 motors"]
    M --> U["URDF + JSON<br/>imported into Isaac Sim"]
    M --> E1["MuJoCo 3.16.0<br/>one robot per run"]
    U --> E2["Isaac Sim 6.2 / PhysX<br/>30 robots at one spot"]
    C["Controller<br/>50 Hz path follower + 500 Hz wheel loop"] <--> E1
    C <--> E2
    E1 --> S["Scoring<br/>guidance-point error, road width, energy"]
    E2 --> S
```

### 1. The paths

Every path is a list of (x, y) points, built from simple pieces (straight lines, circular arcs, a cosine, a sine wave
and a figure-8 curve) and resampled every 2 cm. The turn sizes were chosen around Ackermann's tightest turn of about
2.0 m: some paths stay above it, some go below.

| Name | Shape | Length | Tightest turn |
|---|---|---|---|
| `straight` | 20 m straight line | 20.0 m | none |
| `circle5` | 2 m lead-in, one full circle of radius 5 m | 33.4 m | 5.0 m |
| `circle3` | Same, radius 3 m | 20.9 m | 3.0 m |
| `scurve` | 3 m lead-in, 3.5 m sideways shift over 15 m (cosine), 3 m run-out | 21.5 m | 13.1 m |
| `corner90` | 6 m, a 90° left turn of radius 2.5 m, 6 m | 15.9 m | 2.5 m |
| `uturn3` | 5 m, a 180° left turn of radius 3 m, 5 m back | 19.4 m | 3.0 m |
| `uturn1.5` | Same, radius 1.5 m | 14.7 m | 1.5 m |
| `slalom` | 3 m lead-in, three sine waves of ±1.0 m and 8 m length, 3 m run-out | 33.4 m | 1.6 m in the waves |
| `figure8` | x = 6 sin t, y = 6 sin t cos t | 36.6 m | 1.3 m |

### 2. The robots

The chassis shapes come from our Fusion 360 CAD model. A generator script builds a MuJoCo model of each design
(chassis, sprung rear suspension arms, wheels, steering joints or the pivot, four wheel motors), and
`robots/make_urdf.py` copies that model into URDF for Isaac Sim, so both engines get the same masses, inertias and
joint limits. Only the wheels touch the ground, and only the ground: friction 0.8, the same in every direction.

### 3. The controller

The same Python code drives the robot in both engines:

* **Every 20 ms**, it measures the robot's pose (40 ms late, with a little noise, like a real sensor), finds the
  nearest point on the path, and picks a speed (0.5 m/s, slower in tight curves) and a turn rate.
* **The allocation layer** turns speed and turn rate into wheel speeds and steering angles. This is the only part
  that differs between the four designs.
* **Every 2 ms**, a speed loop on each wheel sets the motor torque, capped at 6.1 N m.

Nothing is pre-recorded: every command comes from where the robot actually is.

### 4. The guidance point: where the error is measured

Each design is judged at one point on its centre line. The error is the sideways distance from that point to the
nearest point of the path:

![The three reference points and the tracking error](docs/images/guidance_point.svg)

| Design | Guidance point | Why there |
|---|---|---|
| Pivot bogie | Front-axle midpoint (F) | The front wheels are fixed, so this point only moves along the chassis heading |
| Ackermann | Rear-axle midpoint (R) | The turning centre lies on the rear-axle line, like a car's rear axle |
| Skid steer, independent | Chassis midpoint (M) | The middle of the four wheels |

In the terminal table, `max_F`, `max_M` and `max_R` are the largest errors at the three points. Only the design's own
guidance point decides pass or fail.

### 5. One run, start to finish

1. The robot is placed at the start, up to 0.3 m off the path and up to 10° off its direction (random, set by the seed).
   Skid steer starts exactly on the path, because it could not correct even a 2° error.
2. It stands still for 1 second while the suspension settles.
3. It drives until less than 0.1 m of path is left and it has slowed down, or until time runs out.
4. It is scored from the 8th second on, so the first correction from the random start does not count.

---

## 🎓 Learn Isaac Sim with lessons 1 to 6

New to Isaac Sim? So were we. The `isaac/` folder is written as six short, commented lessons that build up to the
full experiment. Run them from the repo folder with Isaac Sim's own Python:

| Lesson | Command | What it teaches |
|---|---|---|
| 1 | `~/apps/isaac-sim/python.sh isaac/lesson01_hello_world.py` | Start Isaac Sim from Python; drop a box and watch gravity work |
| 2 | `~/apps/isaac-sim/python.sh isaac/lesson02_import_robot.py --arch pivot` | Import the URDF robot; joints, motors, springs, friction |
| 3 | `~/apps/isaac-sim/python.sh isaac/lesson03_drive.py --arch pivot --omega 0.2` | Drive with a fixed speed and turn rate; the wheel speed loop |
| 4 | `~/apps/isaac-sim/python.sh isaac/lesson04_follow_path.py --arch pivot --path slalom` | The full closed loop on one robot, next to the MuJoCo result |
| 5 | `~/apps/isaac-sim/python.sh isaac/lesson05_run_experiment.py` | The whole experiment, 30 robots at a time, no window |
| 6 | `.venv-mujoco/bin/python isaac/lesson06_compare.py` | Isaac Sim against MuJoCo, seed by seed |

Add `--headless` to lessons 2 to 4 to run them without a window. Try this one in lesson 3, it is a good laugh:
`--arch skid --omega 0.2` asks skid steer for a 2.5 m circle and shows the motors maxing out while the robot barely
turns.

---

## 🎨 Make it your own

### Add your own path

Write a function in `steersim/paths.py` that returns `Path(x, y, 'name')` and register it. For example, a path read
from a CSV file with an `x,y` header:

```python
def from_csv(file='my_path.csv'):
    x, y = np.loadtxt(file, delimiter=',', skiprows=1, unpack=True)
    return Path(x, y, 'my_path')

REGISTRY['mypath'] = from_csv
```

Then use `--path mypath` with any script. Two tips: keep the joins between pieces smooth (the slalom's sharp joint
taught us that), and remember the robot starts at your first point, facing along the path.

### Try a different motor or floor

Configurations live in `CONFIGS` in `steersim/config.py`. Add one with a different motor torque limit (`tau_max`, in
N m) or tyre friction (`mu`):

```python
CONFIGS['skid_strong'] = ('skid', {'tau_max': 20.0, 'start_offset': False})
```

Then run it:

```bash
# watch one run in MuJoCo
.venv-mujoco/bin/python mujoco/watch.py --config skid_strong --path circle5

# all 9 paths x 30 seeds in MuJoCo, into a file of its own
.venv-mujoco/bin/python mujoco/run_experiment.py --configs skid_strong --base '' --out results/mujoco/skid_strong.csv

# the same in Isaac Sim (hours, no window), into a file of its own
~/apps/isaac-sim/python.sh isaac/lesson05_run_experiment.py --configs skid_strong --out results/isaac/skid_strong.csv
```

Always give `--out` a new file name here: without it, these scripts write to the main results files and replace
what is there.

What you can change today: motor torque, friction, speed, paths and seeds. The load, the track width and the steering
limits are options of the model builder (`robots/chassis/build_chassis_nov2026.py`, `robots/make_urdf.py
--load-kg`), but they are not yet wired through the experiment scripts. The wheelbase and wheel size come from our
CAD file. Making all of these simple inputs is the top item on the [Roadmap](#-roadmap).

---

## 📁 What is in the box

```text
steersim/
├── run_paper.sh               one script for every stage: setup, check, smoke, verify, full, compare, tracks, pack
├── requirements-mujoco.txt    numpy, mujoco==3.16.0, matplotlib
├── steersim/                  the engine-independent core
│   ├── config.py              every shared number (assumptions are marked ASSUMED)
│   ├── paths.py               the nine test paths
│   ├── controller.py          path follower + allocation for the four designs
│   ├── episode.py             one run: start, noise, delay, finish, metrics
│   └── results.py             finds the right results files
├── robots/
│   ├── chassis/               CAD data and the MuJoCo model generator
│   ├── make_urdf.py           MuJoCo model -> URDF + JSON for Isaac Sim
│   └── generated/             the four URDF robots
├── mujoco/
│   ├── backend_mujoco.py      one run in MuJoCo (about 2 s)
│   ├── run_experiment.py      many runs in parallel on all CPU cores
│   └── watch.py               one run in MuJoCo's 3D viewer
├── isaac/
│   ├── lesson01 ... lesson06  the Isaac Sim lessons
│   ├── common.py              shared Isaac Sim helpers: import, scene, collisions, the robot fleet
│   ├── check_batch.py         Isaac Sim vs MuJoCo, robot by robot
│   └── paper_figure_*.py      the paper's figures
├── results/
│   ├── mujoco_reference/      the paper's original MuJoCo results (never changed)
│   ├── mujoco/                current MuJoCo results (skid steer rerun from an on-path start)
│   └── isaac_reference/       the Isaac Sim results used in the paper, the run log, hardware, figures, tracks/
├── tests/                     checks that need no Isaac Sim, and a stand-in for Isaac Sim
└── docs/                      HOW_IT_WORKS.md and the pictures in this README
```

---

## ✅ Checks without Isaac Sim

`bash run_paper.sh check` runs these, and GitHub runs them on every push (`.github/workflows/checks.yml`):

```bash
.venv-mujoco/bin/python tests/test_mujoco_reference.py    # your MuJoCo reproduces the paper's MuJoCo results
.venv-mujoco/bin/python tests/test_urdf_matches_mujoco.py  # URDF robots = MuJoCo robots, body by body
.venv-mujoco/bin/python tests/test_fleet_logic.py          # the Isaac Sim control loop, driven by MuJoCo physics
.venv-mujoco/bin/python tests/dry_run_lessons.py           # every lesson runs end to end with stand-ins for Isaac Sim
ISAAC_SIM_DIR=$PWD/tests/fake_isaac bash run_paper.sh smoke   # the whole run script, with the Isaac Sim stand-in
```

`tests/fake_isaac/` stands in for Isaac Sim so the scripts can be tested on any computer. Its runs use MuJoCo
physics: they are not Isaac Sim results. `tests/test_usd_conversion.py` additionally checks the URDF-to-USD
conversion; it needs `urdf-usd-converter` 0.3.2 and Python 3.12.

---

## 🩺 Troubleshooting (problems we actually hit)

<details>
<summary><b><code>nvidia-smi</code> says "couldn't communicate with the NVIDIA driver"</b> (often after an Ubuntu update)</summary>

Ubuntu installed a new kernel, but the NVIDIA driver package was only built for the old one. Install the driver
module for the kernel you are running now, then restart:

```bash
sudo apt update && sudo apt install "linux-modules-nvidia-580-open-$(uname -r)" linux-modules-nvidia-580-open-generic-hwe-24.04
```

This is for Ubuntu's `nvidia-driver-580-open`; change `580` if you use another driver series. If apt says
`Unable to locate package`, Ubuntu has not published it yet: restart, hold **Shift** (or tap **Esc**) for the boot
menu, choose **Advanced options for Ubuntu**, and boot the previous kernel until it is out.

Good to know: the simulation's physics runs on the CPU, so headless results are not affected. The 3D window does need
the driver.
</details>

<details>
<summary><b>Isaac Sim hangs at startup, printing <code>OmniHub ... Trying to reconnect to Hub</code> every 5 seconds</b></summary>

An earlier Isaac Sim was paused with **Ctrl+Z** and is still holding on to its helper service. You may also have seen
`There are stopped jobs` when you typed `exit`. Clear them out:

```bash
pkill -9 -f 'apps/isaac-sim'; pkill -9 -f -- '--write-config'
```

Then start again. From now on, stop things with **Ctrl+C**.
</details>

<details>
<summary><b>The window stays black or grey for minutes, or Ubuntu says "not responding"</b></summary>

Isaac Sim is compiling shaders, which happens the first time and again after a driver update. Click **Wait**. To do it
ahead of time: `cd ~/apps/isaac-sim && ./warmup.sh`.
</details>

<details>
<summary><b>Isaac Sim crashed after I pressed Stop and then Play</b></summary>

The lesson scripts control the simulation themselves and cannot be restarted from the toolbar. Close the window and
run the command again.
</details>

<details>
<summary><b>The robot drives off by itself after the run</b></summary>

Expected in the Isaac Sim window (see [Watching the robots](#-watching-the-robots-the-fun-part)). Nothing after the
finish is recorded.
</details>

<details>
<summary><b><code>setup</code> fails with a venv error</b></summary>

`sudo apt install python3-venv`, then run `bash run_paper.sh setup` again.
</details>

<details>
<summary><b>The laptop went to sleep during <code>full</code></b></summary>

Run `bash run_paper.sh full` again: it continues from where it stopped. Keep the laptop plugged in with the lid open.
</details>

<details>
<summary><b>A stage printed OK but something looks wrong</b></summary>

Every stage writes its log to `results/isaac/logs/`. Search it for `Traceback`. One known small bug: if you interrupt
a stage with Ctrl+C, it can still print OK, because Isaac Sim exits cleanly.
</details>

---

## ❓ FAQ

**Do I need an NVIDIA GPU?** Only for Isaac Sim. Everything on the MuJoCo side runs on a normal CPU.

**Why two physics engines?** To make sure the answer is about the robots and not about one engine's quirks. Pass or
fail and road width carried over well; energy did not.

**Was this tested on a real robot?** No. This is a simulation study. The motor torque, tyre friction, sensor noise and
a few other values are assumptions (listed below).

**Did you use a dataset?** No external dataset. Everything is generated by the simulation from our CAD model, the
parameters in `config.py` and the random seeds 1000 to 1029.

**Why can't skid steer turn?** To turn, it has to scrub its tyres sideways. Our rough estimate: the four 6.1 N m
motors can make about 84 N m of turning moment, while scrubbing the tyres at friction 0.8 needs around 575 N m.

**Why does the pivot bogie fail the slalom only in Isaac Sim?** The slalom's sine wave starts at its steepest point,
so the path turns about 37° within 4 cm where it starts and ends. The bogie swings hardest there: to 65° in MuJoCo,
onto its 70° stop in Isaac Sim. Elsewhere on the slalom the engines agree within about 3°.

**Why does Isaac Sim run 30 robots on top of each other?** Speed. Each robot is in its own collision group, so it only
touches the ground and drives as if it were alone. We first spread the robots 40 m apart, but results then changed
with distance from the world origin (robots 200 m out finished the straight up to 7 s early), so we dropped that.

**Can I use this for my own robot?** Partly, today. See [Make it your own](#-make-it-your-own).

---

## 📏 Assumptions and limitations

* **Assumed, not measured:** motor torque limit 6.1 N m (estimated from a 36 V, 350 W hub motor), tyre friction 0.8,
  steering limits (35° Ackermann inner wheel, ±90° independent), steering servo gains, pivot friction (0.5 N m dry,
  0.2 viscous), sensor noise (2 cm, 0.01 rad, 0.3°) and the 40 ms delay. They are marked ASSUMED in
  `steersim/config.py`.
* **Masses:** shapes and positions come from CAD, but the CAD had every part set to steel, so masses use assumed
  material densities.
* **Friction is the same in every direction.** Real tyres grip differently along and across. Skid steer depends most
  on sideways sliding, so read its numbers as indicative.
* **Skid steer starts on the path,** while the others start up to 0.3 m and 10° off. It had the easier start.
* **Ackermann:** Isaac Sim drives each front wheel to its exact Ackermann angle with its own servo; MuJoCo uses one
  servo and a fitted linkage. Steering energy therefore differs between the engines for Ackermann.
* **Energy:** wheel energy counts positive motor power only, and it differs between engines by up to about 2×. Compare
  energy within one engine. Steering energy also depends strongly on how it is sampled; treat it as indicative.
* **Not in this repo yet:** the paper's sensitivity sweeps (speed, load, torque, friction, slope) were run with our
  earlier MuJoCo study code.

---

## 🧭 Roadmap

1. One "my robot" input: wheelbase, track width, wheel radius, mass and load position, motor torque and speed.
2. Build the four robots from those inputs (the URDF generator already writes any chassis MuJoCo can build).
3. Run all the paths in MuJoCo or Isaac Sim and print a recommendation with the trade-offs behind it.
4. Bring the sensitivity sweeps into this repo.

Ideas, bug reports and pull requests are welcome. Open an issue and tell us what your robot looks like.

---

## 📜 Citing, licence and credits

If this helps your work, please cite it. GitHub's **"Cite this repository"** button (from `CITATION.cff`) gives you
the reference. The paper that goes with this code will be linked here once it is published.

Released under the [MIT licence](LICENSE).

**Authors:** Udhith Narayan, Amit and Advika, Department of Robotics and AI, Nitte Meenakshi Institute of Technology,
Bengaluru, India.

**Built with:** [MuJoCo](https://mujoco.org) by Google DeepMind, [NVIDIA Isaac Sim](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/)
and PhysX, NumPy and Matplotlib. Robot CAD in Autodesk Fusion 360.
