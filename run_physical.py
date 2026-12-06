import subprocess
import sys
from pathlib import Path

root = Path(__file__).resolve().parent

gui = subprocess.Popen(
    [sys.executable, str(root / "control_panel.py"), "--physical"],
    cwd=root
)

mode = "preview" if "--preview" in sys.argv else ("log" if "--log" in sys.argv else "")

try:
    subprocess.call([
        "ssh", "-t", "c312@192.168.4.1",
        "cd ~/Self-Balancing-Robot && bash run_physical.sh " + mode
    ])
except KeyboardInterrupt:
    pass
finally:
    if gui.poll() is None:
        gui.terminate()
        gui.wait()
