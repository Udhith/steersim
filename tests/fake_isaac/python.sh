#!/usr/bin/env bash
# Stand-in for Isaac Sim's python.sh, for testing run_paper.sh without Isaac Sim or a GPU.
# The lessons run with MuJoCo physics behind Isaac-like stand-ins. Never use its results in the paper.
#   ISAAC_SIM_DIR=$PWD/tests/fake_isaac bash run_paper.sh smoke
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VENV_PY="$HERE/../../.venv-mujoco/bin/python"
[ -x "$VENV_PY" ] || VENV_PY=python3
exec "${STEERSIM_PY:-$VENV_PY}" "$HERE/../run_with_stubs.py" "$@"
