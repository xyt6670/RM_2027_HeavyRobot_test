from pathlib import Path
import subprocess
import sys

runner = Path(__file__).with_name("run_tests.py")
raise SystemExit(subprocess.call([sys.executable, str(runner), "--target", "chassis"]))
