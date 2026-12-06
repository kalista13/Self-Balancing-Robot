import argparse
from pathlib import Path
import re
import shlex
import subprocess
import sys


ROOT = Path(__file__).resolve().parent
PI = "c312@192.168.4.1"
CONTROLLER_FILES = ("run_physical.sh", "robot_io.py")


def stage_voice_controller(distance, angle, demo, forward_hold):
    """Copy the Mac's controller into a fresh Pi directory, keeping Pi calibration."""
    prepare = (
        'if ! test -r "$HOME/Self-Balancing-Robot/robot.json"; then '
        'echo "Missing or unreadable Pi calibration: ~/Self-Balancing-Robot/robot.json" >&2; exit 1; fi; '
        'mktemp -d /tmp/balancebot-voice.XXXXXXXX'
    )
    result = subprocess.run(["ssh", PI, prepare], check=True, stdout=subprocess.PIPE, text=True)
    directory = result.stdout.strip()
    if not re.fullmatch(r"/tmp/balancebot-voice\.[A-Za-z0-9]{8}", directory):
        raise ValueError("Pi did not return a valid staging directory")

    files = " ".join(shlex.quote(f"{directory}/{name}") for name in (*CONTROLLER_FILES, "robot.json"))
    cleanup = f"rm -f -- {files}; rmdir -- {shlex.quote(directory)}"
    try:
        print("Uploading this Mac's voice-enabled controller to the Pi…", flush=True)
        subprocess.run(
            ["scp", *(str(ROOT / name) for name in CONTROLLER_FILES), f"{PI}:{directory}/"],
            check=True,
        )
    except (OSError, subprocess.CalledProcessError, KeyboardInterrupt):
        subprocess.run(["ssh", PI, cleanup], check=False)
        raise

    # Use the existing calibrated robot.json in place. Never upload or replace it.
    return (
        f"trap {shlex.quote(cleanup)} EXIT; "
        f'ln -s -- "$HOME/Self-Balancing-Robot/robot.json" {directory}/robot.json && '
        f"bash {directory}/run_physical.sh {'voice-demo' if demo else 'voice'} {distance} {angle} {forward_hold}"
    )


def main():
    parser = argparse.ArgumentParser(description="Launch the physical BalanceBot panel and Pi controller.")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--preview", action="store_true", help="stream the Pi camera with motors off")
    modes.add_argument("--enable-voice", action="store_true", help="deploy and enable supervised physical voice movement")
    modes.add_argument("--voice-dry-run", action="store_true", help="test speech locally without connecting to the Pi")
    parser.add_argument("--log", action="store_true", help="record a CSV log on the Pi (normal driving mode)")
    parser.add_argument("--voice-demo", action="store_true", help="allow larger targets after validating smaller physical moves")
    parser.add_argument("--voice-distance", type=float, help="voice travel target in metres")
    parser.add_argument("--voice-angle", type=float, help="voice turn target in degrees")
    parser.add_argument("--voice-hold", "--voice-forward-hold", dest="voice_forward_hold", type=float,
                        help="initial Forward and Backward duration in seconds (default 1.0; up to 5.0 in the panel)")
    args = parser.parse_args()
    if not args.enable_voice and (args.voice_demo or args.voice_distance is not None or args.voice_angle is not None
                                  or args.voice_forward_hold is not None):
        parser.error("voice targets require --enable-voice")
    forward_hold = 1.0 if args.voice_forward_hold is None else args.voice_forward_hold
    if not 0.25 <= forward_hold <= 2.0:
        parser.error("--voice-forward-hold must be between 0.25 and 2 seconds")
    max_distance, max_angle = (0.25, 60.0) if args.voice_demo else (0.08, 20.0)
    distance = max_distance if args.voice_distance is None else args.voice_distance
    angle = max_angle if args.voice_angle is None else args.voice_angle
    if not (0.02 <= distance <= max_distance and 5 <= angle <= max_angle):
        parser.error("voice target exceeds the selected profile or is too small")
    panel = [sys.executable, str(ROOT / "control_panel.py"), "--physical"]
    if args.voice_dry_run:
        return subprocess.call(panel + ["--voice-dry-run"], cwd=ROOT)

    gui = None
    try:
        if args.enable_voice:
            remote_command = stage_voice_controller(distance, angle, args.voice_demo, forward_hold)
            panel.extend(("--enable-voice", f"--voice-hold-default={forward_hold}"))
        else:
            remote_command = "cd ~/Self-Balancing-Robot && bash run_physical.sh"
            if args.preview:
                remote_command += " preview"
            elif args.log:
                remote_command += " log"
            if not args.preview:
                # Voice Control is always offered; the Pi enables it with the safe profile.
                panel.extend(("--enable-voice", "--voice-hold-default=1.0"))
        gui = subprocess.Popen(panel, cwd=ROOT)
        return subprocess.call(["ssh", "-t", PI, remote_command])
    except KeyboardInterrupt:
        return 130
    except (OSError, subprocess.CalledProcessError, ValueError) as error:
        print(f"Could not launch BalanceBot: {error}", file=sys.stderr)
        return 1
    finally:
        if gui is not None and gui.poll() is None:
            gui.terminate()
            gui.wait()


if __name__ == "__main__":
    sys.exit(main())
