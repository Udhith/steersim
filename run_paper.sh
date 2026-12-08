#!/usr/bin/env bash
# run_paper.sh: runs the Isaac Sim part of the steering study, one stage at a time.
#
#   bash run_paper.sh setup      once: a Python venv with mujoco, numpy and matplotlib (needs internet)
#   bash run_paper.sh check      checks that need no Isaac Sim: MuJoCo reproduces the paper, URDF robots = MuJoCo
#                                robots, Isaac control loop = MuJoCo runs, every lesson runs with stand-ins
#   bash run_paper.sh smoke      short Isaac Sim runs: import each robot, three single runs, one small batch
#   bash run_paper.sh verify     30 robots at once on two paths, checked robot by robot against MuJoCo (about 20 min)
#   bash run_paper.sh full       the paper's experiment in Isaac Sim (5 configurations x 9 paths x 30 seeds), no window
#   bash run_paper.sh compare    Isaac Sim against MuJoCo, seed by seed: table and figure
#   bash run_paper.sh tracks     15 single Isaac Sim runs (seed 1000) whose robot tracks go into the paper's path figures
#   bash run_paper.sh mujoco     reruns in MuJoCo the configurations whose settings changed (skid, skid_relaxed),
#                                writing results/mujoco/main_mujoco.csv
#   bash run_paper.sh pack       puts all results and logs into one file in your home folder, to send back
#   bash run_paper.sh all        smoke, verify, full, compare, pack
#
# "full" can be stopped with Ctrl+C and started again with the same command: it skips the configuration/path pairs
# already in results/isaac/main_isaac.csv. Extra words after "full" are passed to isaac/lesson05_run_experiment.py,
# for example:  bash run_paper.sh full --configs pivot --paths straight --seeds 3
#
# Settings (environment variables, all optional):
#   ISAAC_SIM_DIR   where Isaac Sim is unpacked (default ~/apps/isaac-sim). If you installed it with pip instead,
#                   activate that venv and use ISAAC_SIM_DIR=pip
#   STEERSIM_PY     Python used for the checks and the comparison (default: the venv made by "setup")
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SELF="$HERE/$(basename "${BASH_SOURCE[0]}")"
cd "$HERE" || exit 1
ISAAC_SIM_DIR="${ISAAC_SIM_DIR:-$HOME/apps/isaac-sim}"
VENV="$HERE/.venv-mujoco"
PY="${STEERSIM_PY:-$VENV/bin/python}"
OUT="$HERE/results/isaac"
LOGS="$OUT/logs"
SUMMARY="$LOGS/summary.txt"
mkdir -p "$LOGS"

say()  { printf '\n\033[1m== %s\033[0m\n' "$*"; }
fail() { printf '\n\033[31mSTOPPED: %s\033[0m\n' "$*" >&2; exit 1; }

# Keep the laptop from going to sleep during long runs (only if the system allows it; otherwise runs as usual).
STAGE="${1:-help}"
if { [ "$STAGE" = "full" ] || [ "$STAGE" = "all" ]; } && [ -z "${STEERSIM_AWAKE:-}" ] \
   && command -v systemd-inhibit >/dev/null 2>&1 \
   && systemd-inhibit --what=sleep:idle --who=steersim --why=check true >/dev/null 2>&1; then
  export STEERSIM_AWAKE=1
  exec systemd-inhibit --what=sleep:idle --who=steersim --why="Isaac Sim experiment running" bash "$SELF" "$@"
fi

isaac_python() {   # prints the command that runs Python inside Isaac Sim
  if [ "$ISAAC_SIM_DIR" = "pip" ]; then
    if command -v python >/dev/null 2>&1 && python -c "import isaacsim" 2>/dev/null; then echo python; return 0; fi
    fail "ISAAC_SIM_DIR=pip, but 'python' here cannot import isaacsim. Activate the venv you installed Isaac Sim into."
  fi
  if [ -x "$ISAAC_SIM_DIR/python.sh" ]; then echo "$ISAAC_SIM_DIR/python.sh"; return 0; fi
  fail "Isaac Sim not found at $ISAAC_SIM_DIR (no python.sh there). Run again with ISAAC_SIM_DIR=/path/to/isaac-sim in front."
}

need_py() {
  if [ -x "$PY" ] || command -v "$PY" >/dev/null 2>&1; then return 0; fi
  fail "No Python for the checks yet. Run first:  bash run_paper.sh setup"
}

hardware() {   # what the runs were done on, for the paper
  {
    echo "date: $(date -Is)"
    echo "isaac sim: $(cat "$ISAAC_SIM_DIR/VERSION" 2>/dev/null || echo "version file not found")"
    echo "gpu: $(nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv,noheader 2>/dev/null || echo "nvidia-smi not available")"
    echo "cpu: $(lscpu 2>/dev/null | grep -m1 'Model name' | sed 's/Model name:[[:space:]]*//')"
    echo "ram: $(free -h 2>/dev/null | awk '/^Mem:/ {print $2}')"
    echo "os: $(. /etc/os-release 2>/dev/null && echo "$PRETTY_NAME") $(uname -r)"
  } > "$LOGS/hardware.txt"
}

# Runs one lesson with Isaac Sim's Python. The whole output goes to a log file; the terminal leaves out
# Isaac Sim's long list of "[ext: ...] startup" lines.
run_isaac() {
  local name="$1"; shift
  local log="$LOGS/$name.log"
  echo ">> $name   (full log: ${log#"$HERE"/})"
  "$ISAAC_PY" "$@" 2>&1 | tee "$log" | grep --line-buffered -v -E '\[ext: |^[[:space:]]*$'
  local status=${PIPESTATUS[0]}
  if [ "$status" -ne 0 ] || grep -q "Traceback (most recent call last)" "$log"; then
    echo "   !! $name: something went wrong (exit code $status). See ${log#"$HERE"/}"
    echo "FAIL $name (exit code $status)" >> "$SUMMARY"
    return 1
  fi
  echo "OK   $name" >> "$SUMMARY"
  return 0
}

stage_setup() {
  say "Making a Python venv for the MuJoCo checks and the comparison figure"
  command -v python3 >/dev/null 2>&1 || fail "python3 is not installed."
  if [ ! -x "$VENV/bin/pip" ]; then
    rm -rf "$VENV"
    python3 -m venv "$VENV" || { rm -rf "$VENV"; fail "Could not make the venv. On Ubuntu run:  sudo apt install python3-venv   then run setup again."; }
  fi
  "$VENV/bin/python" -m pip install --upgrade pip >/dev/null || fail "pip could not run (internet connection?)."
  "$VENV/bin/python" -m pip install -r requirements-mujoco.txt || fail "pip install failed (internet connection?)."
  echo "Ready: ${VENV#"$HERE"/}. Next:  bash run_paper.sh check"
}

stage_check() {
  need_py
  say "Checks without Isaac Sim"
  local bad=0
  "$PY" tests/test_mujoco_reference.py || bad=1
  "$PY" tests/test_urdf_matches_mujoco.py || bad=1
  "$PY" tests/test_fleet_logic.py || bad=1
  echo "running every lesson with stand-ins for Isaac Sim ..."
  if "$PY" tests/dry_run_lessons.py > "$LOGS/check_dry_run.log" 2>&1 && grep -q "DRY RUN FINISHED" "$LOGS/check_dry_run.log"; then
    echo "DRY RUN FINISHED"
  else
    bad=1; echo "dry run failed, see results/isaac/logs/check_dry_run.log"
  fi
  [ "$bad" -eq 0 ] || fail "A check failed (see above)."
  echo "All checks passed. Next:  bash run_paper.sh smoke"
}

stage_smoke() {
  ISAAC_PY="$(isaac_python)" || exit 1
  SUMMARY="$LOGS/smoke_summary.txt"; : > "$SUMMARY"
  hardware
  say "Smoke test 1/3: import the four robots and let each one settle on its springs (lesson 2)"
  for a in pivot skid ackermann independent; do
    run_isaac "smoke_import_$a" isaac/lesson02_import_robot.py --arch "$a" --headless
  done
  say "Smoke test 2/3: three single runs, printed next to the MuJoCo result for the same seed (lesson 4)"
  run_isaac smoke_follow_pivot_slalom      isaac/lesson04_follow_path.py --arch pivot     --path slalom   --seed 1000 --realtime 0 --headless
  run_isaac smoke_follow_ackermann_uturn15 isaac/lesson04_follow_path.py --arch ackermann --path uturn1.5 --seed 1000 --realtime 0 --headless
  run_isaac smoke_follow_skid_straight     isaac/lesson04_follow_path.py --arch skid      --path straight --seed 1000 --realtime 0 --headless
  say "Smoke test 3/3: one small batch, 3 robots in one scene (lesson 5)"
  run_isaac smoke_batch isaac/lesson05_run_experiment.py --configs pivot skid --paths straight --seeds 3 --out results/isaac/smoke_batch.csv
  if [ -f "$OUT/smoke_batch.csv" ] && { [ -x "$PY" ] || command -v "$PY" >/dev/null 2>&1; }; then
    "$PY" isaac/lesson06_compare.py --isaac "$OUT/smoke_batch.csv" --out "$OUT/smoke_compare" > "$LOGS/smoke_compare.log" 2>&1; \
      sed -n "1,4p" "$LOGS/smoke_compare.log"
  fi
  say "Smoke test summary"
  cat "$SUMMARY"
  if grep -q '^FAIL' "$SUMMARY"; then
    echo "Some smoke runs had problems. Run:  bash run_paper.sh pack   and send the file it makes."
    return 1
  fi
  echo "All smoke runs finished. Next:  bash run_paper.sh verify"
}

stage_verify() {
  ISAAC_PY="$(isaac_python)" || exit 1
  SUMMARY="$LOGS/verify_summary.txt"; : > "$SUMMARY"
  hardware
  say "Verify: 30 pivot robots at once on the straight path and the 5 m circle, robot by robot against MuJoCo"
  run_isaac verify_batch isaac/lesson05_run_experiment.py --configs pivot --paths straight circle5 --out results/isaac/verify.csv || return 1
  local CHECK_PY="$PY"
  if ! { [ -x "$PY" ] || command -v "$PY" >/dev/null 2>&1; }; then CHECK_PY=python3; fi
  "$CHECK_PY" isaac/check_batch.py "$OUT/verify.csv" 2>&1 | tee "$LOGS/verify_check.log"
  local status=${PIPESTATUS[0]}
  [ "$status" -eq 0 ] && echo "Next:  bash run_paper.sh full" || echo "Send the file from:  bash run_paper.sh pack"
  return "$status"
}

stage_tracks() {
  ISAAC_PY="$(isaac_python)" || exit 1
  SUMMARY="$LOGS/tracks_summary.txt"; : > "$SUMMARY"
  hardware
  say "Robot tracks for the paper's path figures: 3 designs x 5 paths, seed 1000, one robot at a time, no window"
  local p a
  for p in uturn1.5 slalom figure8 corner90 scurve; do
    for a in pivot ackermann independent; do
      run_isaac "track_${a}_${p}" isaac/lesson04_follow_path.py --arch "$a" --path "$p" --seed 1000 --realtime 0 --headless
    done
  done
  say "Tracks summary"; cat "$SUMMARY"
  echo "The track logs are results/isaac/lesson04_*_1000.csv. Next:  bash run_paper.sh pack   and send the file."
}

stage_full() {
  ISAAC_PY="$(isaac_python)" || exit 1
  SUMMARY="$LOGS/full_summary.txt"
  hardware
  say "The paper's experiment in Isaac Sim, no window (Ctrl+C stops it; the same command continues it)"
  local t0; t0=$(date +%s)
  run_isaac "full_$(date +%Y%m%d_%H%M%S)" isaac/lesson05_run_experiment.py --resume "$@"
  local status=$?
  echo "wall time of this session: $(( ($(date +%s) - t0) / 60 )) min" | tee -a "$LOGS/full_summary.txt"
  [ "$status" -eq 0 ] && echo "Next:  bash run_paper.sh compare"
  return $status
}

stage_compare() {
  need_py
  [ -f "$OUT/main_isaac.csv" ] || fail "No Isaac Sim results yet (results/isaac/main_isaac.csv). Run:  bash run_paper.sh full"
  say "Isaac Sim against MuJoCo"
  "$PY" isaac/lesson06_compare.py 2>&1 | tee "$LOGS/compare.log"
  return "${PIPESTATUS[0]}"
}

stage_mujoco() {
  need_py
  say "MuJoCo runs for the configurations whose settings changed since the paper's MuJoCo results"
  "$PY" mujoco/run_experiment.py "$@" 2>&1 | tee "$LOGS/mujoco_rerun.log"
  return "${PIPESTATUS[0]}"
}

stage_pack() {
  local f; f="$HOME/steersim_results_$(date +%Y%m%d_%H%M).tar.gz"
  tar czf "$f" -C "$HERE" results/isaac || fail "Could not write $f"
  say "Packed"
  echo "Send this file: $f ($(du -h "$f" | cut -f1))"
}

case "$STAGE" in
  setup)   stage_setup ;;
  check)   stage_check ;;
  smoke)   stage_smoke ;;
  verify)  stage_verify ;;
  tracks)  stage_tracks ;;
  full)    shift; stage_full "$@" ;;
  compare) stage_compare ;;
  mujoco)  shift; stage_mujoco "$@" ;;
  pack)    stage_pack ;;
  all)
    if stage_smoke && stage_verify && stage_full; then
      if [ -x "$PY" ]; then stage_compare; else echo "(compare skipped: run  bash run_paper.sh setup  then  compare)"; fi
    fi
    stage_pack ;;
  *) awk 'NR > 1 && /^#/ {print; next} NR > 1 {exit}' "$SELF"; exit 0 ;;
esac
