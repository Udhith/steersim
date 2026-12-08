"""Where the MuJoCo results live, and whether two result rows are comparable."""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PAPER_MUJOCO = os.path.join(ROOT, 'results', 'mujoco_reference', 'main.csv')    # the paper's original MuJoCo results
CURRENT_MUJOCO = os.path.join(ROOT, 'results', 'mujoco', 'main_mujoco.csv')     # with configurations rerun since


def mujoco_results_file():
    """The MuJoCo results to compare against: the updated file if it exists, otherwise the paper's original."""
    return CURRENT_MUJOCO if os.path.isfile(CURRENT_MUJOCO) else PAPER_MUJOCO


def random_start(row):
    """Rows made before the start_offset column existed all used the random start."""
    return str(row.get('start_offset') or 'True') == 'True'


def same_start(a, b):
    return random_start(a) == random_start(b)
