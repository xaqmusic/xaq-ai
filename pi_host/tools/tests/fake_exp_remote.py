"""A stand-in for `ssh robot exp_session.py` in the mission tests: the real Session loop over a fake robot."""
import json
import sys
import threading
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import dash_run  # noqa: E402
import exp_session  # noqa: E402
from test_dash_run import cfg  # noqa: E402
from test_exp_session import Robot  # noqa: E402

tmp = Path(sys.argv[1])
dash_run.LOG_DIR = tmp
exp_session.END_FILE = tmp / "crawl_end_run"
lock = threading.Lock()


def emit(d):
    try:
        with lock:
            sys.stdout.write(json.dumps(d, default=str) + "\n")
            sys.stdout.flush()
        return True
    except (BrokenPipeError, OSError):
        return False


c = cfg()
s = exp_session.Session(Robot(tmp), emit, {c.file: c}.get, max_s=60.0, ready_extra_s=0.0, poll_s=0.01)
sys.exit(exp_session.serve(s, sys.stdin))
