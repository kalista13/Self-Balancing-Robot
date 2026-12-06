import argparse
import subprocess
import sys
from pathlib import Path

root = Path(__file__).resolve().parent

parser = argparse.ArgumentParser(description="Launch the physical BalanceBot panel and Pi controller.")
modes = parser.add_mutually_exclusive_group()
modes.add_argument("--preview", action="store_true", help="stream the Pi camera with motors off")
modes.add_argument("--enable-voice", action="store_true", help="enable supervised physical voice movement")
modes.add_argument("--voice-dry-run", action="store_true", help="test speech locally without connecting to the Pi")
args = parser.parse_args()
panel = [sys.executable, str(root / "control_panel.py"), "--physical"]
if args.voice_dry_run:
    sys.exit(subprocess.call(panel + ["--voice-dry-run"], cwd=root))
if args.enable_voice:
    panel.append("--enable-voice")

gui = subprocess.Popen(
    panel,
    cwd=root
)

mode = "preview" if args.preview else "voice" if args.enable_voice else ""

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
