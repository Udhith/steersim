"""Runs ONE lesson script with Isaac Sim replaced by stand-ins whose robots are MuJoCo models.

Used by tests/fake_isaac/python.sh, which takes the place of Isaac Sim's python.sh, so that run_paper.sh can be tested
from start to finish on a computer without Isaac Sim or a GPU (for example in GitHub Actions).
Results produced this way are MuJoCo results, not Isaac Sim results: never use them in the paper.

    python tests/run_with_stubs.py isaac/lesson04_follow_path.py --arch pivot --path straight --realtime 0 --headless
"""
import os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import dry_run_lessons as D   # noqa: E402

if len(sys.argv) < 2:
    raise SystemExit(__doc__)
D.install()
sys.path.insert(0, os.path.join(D.ROOT, 'isaac'))
D.run(os.path.basename(sys.argv[1]), *sys.argv[2:])
