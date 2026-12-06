"""Launch the Tkinter controls and the separate MuJoCo viewer."""

import os
from pathlib import Path
import socket
import subprocess
import sys
import threading
import time
import tkinter as tk

from voice_controller import MOVEMENT, PULSE_SECONDS, VoiceWorker, speech_command


def tracking_rates(target, desired_width=0.25):
    """Use normalized image error and apparent width to set motion references."""
    if not target["detected"]:
        return 0.0, 0.0
    frame_width = target["frame_width"]
    horizontal = 2 * target["center_x"] / frame_width - 1
    size_error = desired_width - target["width"] / frame_width
    # The preview is unmirrored. Image left is negative, but robot left yaw is positive.
    yaw = 0.0 if abs(horizontal) < 0.06 else -0.85 * horizontal
    speed = 0.0 if abs(size_error) < 0.03 else 0.8 * size_error
    return max(-0.20, min(0.20, speed)), max(-0.65, min(0.65, yaw))


class CameraWorker:
    def __init__(self, source=0):
        self.source = source
        self.stop = threading.Event()
        self.latest = (None, None)
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def publish(self, frame, error):
        self.latest = (frame, error)

    def run(self):
        try:
            from target_detector import camera_frames
            camera_frames(self.stop, self.publish, self.source)
        except ImportError:
            self.publish(None, "Camera dependencies missing. Install the project requirements.")
        except Exception as error:
            self.publish(None, f"Camera error: {error}")


class ControlPanel:
    def __init__(self, root):
        self.root = root
        self.physical = "--physical" in sys.argv
        self.voice_dry_run = self.physical and "--voice-dry-run" in sys.argv
        self.voice_enabled = not self.physical or self.voice_dry_run or "--enable-voice" in sys.argv
        self.voice_ticket = None
        self.command = "release"
        self.shutdown_requested = False
        self.sim_address = None
        self.last_status = None
        self.gamepad = None
        self.mode = tk.StringVar(value="manual")
        self.voice_worker = None
        self.voice_deadline = None
        self.voice_ack_deadline = None
        self.voice_ready_at = 0.0
        self.last_voice_action = None
        self.tracking = False
        self.track_rates = (0.0, 0.0)
        self.camera = None
        self.preview_time = None
        self.link = None
        if not self.voice_dry_run:
            self.link = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.link.bind(("0.0.0.0", 5005) if self.physical else ("127.0.0.1", 0))
            self.link.setblocking(False)

        root.title("BalanceBot Control — Manual & Visual")
        root.columnconfigure(0, weight=1)
        tk.Label(root, text="BalanceBot", font=("TkDefaultFont", 22, "bold")).grid(
            row=0, column=0, sticky="w", padx=20, pady=(16, 8)
        )
        # Use the same Tk widget family for the entire panel, including status text.
        modes = tk.LabelFrame(root, text="Control mode", padx=12, pady=8)
        modes.grid(row=1, column=0, sticky="ew", padx=20)
        choices = [("Manual Control", "manual"), ("Visual Tracking", "visual")]
        if self.voice_enabled:
            choices.append(("Voice Control", "voice"))
        for column, (label, value) in enumerate(choices):
            tk.Radiobutton(modes, text=label, value=value, variable=self.mode,
                           command=self.change_mode, font=("TkDefaultFont", 14, "bold")).grid(
                row=0, column=column, sticky="w", padx=(0, 12)
            )
        panel = tk.Frame(root)
        panel.grid(row=2, column=0, sticky="nw", padx=20, pady=(14, 20))
        self.direction_buttons = []
        for label, row, column in (
            ("Forward", 2, 1), ("Left", 3, 0), ("Stop", 3, 1),
            ("Right", 3, 2), ("Backward", 4, 1),
        ):
            button = tk.Button(panel, text=label.upper(), width=10, height=2,
                               font=("TkDefaultFont", 14, "bold"), takefocus=False)
            button.grid(row=row, column=column, padx=3, pady=3, sticky="nsew")
            button.bind("<ButtonPress-1>", self.press_button)
            if label != "Stop":
                self.direction_buttons.append(button)
        root.bind("<ButtonRelease-1>", lambda event: self.release())
        root.bind("<FocusOut>", lambda event: self.release())
        root.protocol("WM_DELETE_WINDOW", self.close)

        self.status = tk.StringVar(value="Starting MuJoCo…")
        self.movement = tk.StringVar(value="Stopped")
        self.pitch = tk.StringVar(value="—")
        self.speed = tk.StringVar(value="—")
        self.yaw = tk.StringVar(value="—")
        tk.Frame(panel, height=2, borderwidth=1, relief="sunken").grid(
            row=5, column=0, columnspan=3, sticky="ew", pady=14
        )
        tk.Label(panel, textvariable=self.status).grid(row=6, columnspan=3, sticky="w")
        for row, (label, value) in enumerate((
            ("Command", self.movement), ("Estimated pitch", self.pitch),
            ("Forward velocity", self.speed), ("Yaw rate", self.yaw),
        ), start=7):
            tk.Label(panel, text=label).grid(row=row, column=0, columnspan=2, sticky="w", pady=3)
            tk.Label(panel, textvariable=value).grid(row=row, column=2, sticky="e")

        if self.physical and not self.voice_dry_run:
            self.shutdown_button = tk.Button(
                panel, text="SHUT DOWN MOTORS",
                command=self.shutdown_motors,
                fg="white", bg="#b91c1c",
                font=("TkDefaultFont", 12, "bold")
            )
            self.shutdown_button.grid(
                row=11, column=0, columnspan=3,
                sticky="ew", pady=12
            )

        self.visual = tk.Frame(panel)
        self.visual.grid(row=0, column=3, rowspan=11, padx=(20, 0), sticky="n")
        self.preview = tk.Label(self.visual)
        self.preview.pack()
        self.target_status = tk.StringVar()
        tk.Label(self.visual, textvariable=self.target_status, wraplength=480).pack(pady=6)
        self.start_tracking = tk.Button(self.visual, text="Start Tracking", command=self.arm_tracking)
        self.start_tracking.pack()
        self.visual.grid_remove()
        if self.voice_enabled:
            self.voice_panel = tk.LabelFrame(panel, text="Voice Control", padx=12, pady=8)
            self.voice_panel.grid(row=0, column=3, rowspan=11, padx=(20, 0), sticky="n")
            self.microphone = tk.StringVar(value="Paused")
            self.last_phrase = tk.StringVar(value="—")
            self.voice_command = tk.StringVar(value="Stopped")
            self.voice_motion = tk.StringVar(value="Stopped")
            for row, (label, value) in enumerate((
                ("Microphone", self.microphone), ("Last phrase", self.last_phrase),
                ("Accepted command", self.voice_command),
                ("Movement", self.voice_motion),
            )):
                tk.Label(self.voice_panel, text=label).grid(row=row, column=0, sticky="nw", padx=(0, 8))
                tk.Label(self.voice_panel, textvariable=value, wraplength=265, justify="left").grid(
                    row=row, column=1, sticky="w"
                )
            tk.Button(self.voice_panel, text="Start Listening", command=self.start_listening).grid(
                row=4, column=0, sticky="w", pady=(8, 0)
            )
            tk.Button(self.voice_panel, text="Stop Listening", command=lambda: self.press("stop")).grid(
                row=4, column=1, sticky="w", pady=(8, 0)
            )
            if self.physical:
                initial = next((arg.split("=", 1)[1] for arg in sys.argv
                                if arg.startswith("--voice-hold-default=")), "1.0")
                self.voice_hold = tk.StringVar(value=initial)
                self.confirmed_short_holds = tk.BooleanVar(value=False)
                tk.Label(self.voice_panel, text="Forward / Backward hold (s)").grid(row=5, column=0, sticky="w")
                longer_holds = ("3.0", "4.0", "5.0")
                options = sorted({initial, "0.5", "1.0", "1.5", "2.0", *longer_holds}, key=float)
                hold_menu = tk.OptionMenu(self.voice_panel, self.voice_hold, *options)
                hold_menu.grid(row=5, column=1, sticky="w")
                def update_hold_options():
                    verified = self.confirmed_short_holds.get()
                    for option in longer_holds:
                        hold_menu["menu"].entryconfigure(option, state="normal" if verified else "disabled")
                    if not verified and self.voice_hold.get() in longer_holds:
                        self.voice_hold.set("2.0")

                update_hold_options()
                tk.Checkbutton(self.voice_panel, text="Shorter physical holds tested successfully",
                               variable=self.confirmed_short_holds, command=update_hold_options).grid(
                    row=6, column=0, columnspan=2, sticky="w"
                )
            self.voice_panel.grid_remove()
        if not self.voice_dry_run:
            try:
                from gamepad_control import GamepadDriver
                self.gamepad = GamepadDriver(self)
            except Exception as error:  # A missing controller must not prevent GUI startup.
                print(f"Xbox controller disabled: {error}", flush=True)
        root.update_idletasks()
        root.minsize(root.winfo_reqwidth(), root.winfo_reqheight())
        root.after(50, self.update_camera)

        if self.physical:
            self.simulator = None
            self.status.set("Voice dry run · no robot connection" if self.voice_dry_run
                            else "Waiting for Raspberry Pi...")
            if self.voice_dry_run:
                self.mode.set("voice")
                self.change_mode()
            self.refresh()
            return

        interpreter = Path(sys.executable)
        viewer_python = interpreter.with_name("mjpython") if sys.platform == "darwin" else interpreter
        if sys.platform == "darwin":
            # The panel can use a newer Tk interpreter while MuJoCo stays in .venv.
            project_viewer = Path(__file__).resolve().parent / ".venv" / "bin" / "mjpython"
            if project_viewer.is_file():
                viewer_python = project_viewer
        try:
            self.simulator = subprocess.Popen([
                str(viewer_python), str(Path(__file__).with_name("robot_io.py").resolve()),
                "--sim", "--view", "--duration", "inf",
                "--control-port", str(self.link.getsockname()[1]),
            ])
        except OSError as error:
            self.simulator = None
            self.status.set(f"Could not start MuJoCo: {error.strerror}")
        if self.simulator is not None:
            self.refresh()

    def shutdown_motors(self):
        if self.sim_address is None:
            self.status.set("Robot not connected")
            return

        self.shutdown_requested = True
        self.stop_listening()
        self.tracking = False
        self.track_rates = (0.0, 0.0)
        self.shutdown_button.configure(
            text="Shutdown requested...",
            state="disabled"
        )

        self.send_command()

    def send_command(self):
        if not self.shutdown_requested and self.command.startswith("pv ") and not self.physical_voice_ready():
            print("Voice cancelled by panel: missing fresh Pi authorization", file=sys.stderr)
            self.press("stop")
            return
        now = time.monotonic()
        deadline_expired = self.voice_deadline is not None and now >= self.voice_deadline
        ack_expired = self.voice_ack_deadline is not None and now >= self.voice_ack_deadline
        if deadline_expired or ack_expired:
            if self.command.startswith("pv "):
                reason = "Pi did not acknowledge the request" if ack_expired else "panel backup deadline"
                print(f"Voice cancelled by panel: {reason}", file=sys.stderr)
            self.finish_voice_movement("release")
        if self.link is not None and self.sim_address is not None:
            try:
                self.link.sendto(
                    b"shutdown" if self.shutdown_requested else self.command.encode(),
                    self.sim_address
                )
            except (BlockingIOError, ConnectionRefusedError):
                pass  # The simulator's timeout also covers missed packets.

    def press(self, command):
        if self.shutdown_requested:
            return
        if command == "stop":
            if self.gamepad is not None:
                self.gamepad.wait_for_centre = True
                self.gamepad.driving = False
            self.stop_listening()
            self.tracking = False
            self.track_rates = (0.0, 0.0)
        elif self.mode.get() != "manual" or self.sim_address is None:
            return
        self.command = command
        self.send_command()

    def press_button(self, event):
        self.press(event.widget.cget("text").lower())
        # Handle the press ourselves so native button tracking cannot delay heartbeats.
        return "break"

    def release(self):
        if self.mode.get() == "manual" and self.command != "stop":
            self.command = "release"
            self.send_command()

    def change_mode(self):
        if not self.voice_enabled and self.mode.get() == "voice":
            self.mode.set("manual")
        self.press("stop")
        visual = self.mode.get() == "visual"
        for button in self.direction_buttons:
            button.configure(state="normal" if self.mode.get() == "manual" else "disabled")
        if self.voice_enabled:
            if self.mode.get() == "voice":
                self.voice_panel.grid()
            else:
                self.voice_panel.grid_remove()
        if visual:
            if self.physical and self.camera is not None and not self.camera.thread.is_alive():
                self.camera.stop.set()
            self.visual.grid()
        else:
            if self.camera is not None and (not self.physical or not self.camera.thread.is_alive()):
                self.camera.stop.set()
            self.visual.grid_remove()
            self.clear_preview()

    def start_listening(self):
        if not self.voice_enabled or self.shutdown_requested or self.mode.get() != "voice":
            return
        if not self.voice_dry_run:
            if self.sim_address is None:
                self.microphone.set("Paused · waiting for robot connection")
                return
            if self.physical and self.voice_ticket is None:
                self.microphone.set("Paused · Pi has not enabled voice")
                return
        if self.voice_worker is not None and self.voice_worker.thread.is_alive():
            return
        self.last_phrase.set("—")
        self.microphone.set("Opening microphone…")
        self.voice_ready_at = time.monotonic()
        self.last_voice_action = None
        self.voice_worker = VoiceWorker()

    def physical_voice_ready(self):
        return (self.physical and self.voice_enabled and not self.shutdown_requested
                and self.mode.get() == "voice" and self.sim_address is not None
                and self.voice_worker is not None and not self.voice_worker.stop.is_set()
                and self.voice_ticket is not None and self.last_status is not None
                and time.monotonic() - self.last_status <= 0.30)

    def stop_listening(self):
        if not self.voice_enabled:
            return
        if self.voice_worker is not None:
            self.voice_worker.stop.set()
            self.voice_worker.events.clear()
        self.voice_deadline = None
        self.voice_ack_deadline = None
        self.voice_command.set("Stopped")
        self.voice_motion.set("Stopped")
        self.microphone.set("Paused")

    def finish_voice_movement(self, command):
        self.voice_deadline = None
        self.voice_ack_deadline = None
        self.voice_ready_at = time.monotonic()
        self.voice_motion.set("Stopped")
        self.command = command

    def poll_voice(self):
        worker = self.voice_worker
        if not self.voice_enabled or self.mode.get() != "voice" or worker is None or worker.stop.is_set():
            return
        now = time.monotonic()
        candidates = []
        for _ in range(16):
            try:
                kind, value, recognized_at = worker.events.popleft()
            except IndexError:
                break
            if kind == "error":
                self.press("stop")
                self.microphone.set(f"Error · {value}")
                return
            if kind == "status":
                self.microphone.set(value)
                continue
            self.last_phrase.set(value)
            action = speech_command(value)
            if kind == "uncertain":
                self.reject_voice(value, "low recognition confidence")
            elif kind != "phrase":
                self.reject_voice(value, "not a complete recognition result")
            elif action is None:
                self.reject_voice(value, "not a supported command")
            elif not 0 <= now - recognized_at <= 0.30:
                self.reject_voice(value, "recognition result expired")
            else:
                candidates.append((action, recognized_at))

        # Process at most one action per poll. A stop supersedes movement in the batch.
        if any(action == "pause listening" for action, _ in candidates):
            self.press("stop")
            self.voice_command.set("Pause Listening")
        elif any(action == "stop" for action, _ in candidates):
            self.last_voice_action = None
            self.voice_command.set("Stop")
            self.finish_voice_movement("stop")
            self.send_command()
        elif candidates:
            action, recognized_at = candidates[-1]
            if action in ("follow", "manual"):
                self.mode.set("visual" if action == "follow" else "manual")
                self.change_mode()
            elif action in MOVEMENT and self.voice_dry_run:
                self.voice_command.set(f"Would move: {action}")
            else:
                self.start_voice_movement(action, recognized_at)

    @staticmethod
    def reject_voice(phrase, reason):
        print(f"Voice rejected {phrase!r}: {reason}", file=sys.stderr, flush=True)

    def start_voice_movement(self, action, recognized_at):
        if self.sim_address is None or (self.physical and not self.physical_voice_ready()):
            self.reject_voice(action, "robot disconnected or voice authorization unavailable")
            return
        if self.physical and self.command == "stop":
            self.reject_voice(action, "waiting for the Pi to acknowledge STOP")
            return
        if self.voice_deadline is not None or recognized_at < self.voice_ready_at:
            self.reject_voice(action, "movement was busy; command was not queued")
            return
        if action == self.last_voice_action and recognized_at < self.voice_ready_at + 0.25:
            self.reject_voice(action, "duplicate within cooldown")
            return
        hold = None
        if self.physical and action in ("forward", "backward"):
            hold = float(self.voice_hold.get())
            if hold > 2.0 and not self.confirmed_short_holds.get():
                self.reject_voice(action, "confirm shorter physical holds before using more than 2 seconds")
                return
        now = time.monotonic()
        # The Pi owns the target and its deadline. The Mac bounds its heartbeat
        # and stops sending if the Pi never acknowledges the move.
        duration = (hold + 0.5 if hold is not None else 8.25) if self.physical else min(PULSE_SECONDS, 1.0)
        self.voice_deadline = now + duration
        self.voice_ack_deadline = now + 0.30 if self.physical else None
        self.voice_ready_at = self.voice_deadline
        self.last_voice_action = action
        self.voice_command.set(action.title())
        self.voice_motion.set("Active")
        self.command = (f"pv {action} {self.voice_ticket}" if self.physical
                        else f"voice {action} {self.voice_deadline:.4f}")
        if hold is not None:
            self.command += f" {hold:.3f}"
        self.send_command()

    def visual_rates(self, target):
        if self.physical:
            speed, yaw = tracking_rates(target, desired_width=0.75)
            # The robot scales driving speed by 1.5 (manual driving is 3x the original). Visual
            # tracking is halved here so it approaches at 1.5x the original (max 0.12 m/s), and
            # halved again on the final approach (target wider than 55% of the frame).
            speed *= 0.5
            if target["detected"] and target["width"] / target["frame_width"] > 0.55:
                speed *= 0.5
            return max(-0.08, min(0.08, speed)), max(-0.55, min(0.55, yaw))
        return tracking_rates(target)

    def arm_tracking(self):
        if self.shutdown_requested:
            return
        if self.mode.get() == "visual" and self.sim_address is not None:
            self.tracking = True

    def clear_preview(self):
        self.preview.configure(image="")
        self.preview.image = None
        self.preview_time = None

    def update_camera(self):
        if self.mode.get() == "visual" and not self.voice_dry_run:
            if self.camera is None or (self.camera.stop.is_set() and not self.camera.thread.is_alive()):
                self.camera = CameraWorker("http://192.168.4.1:8080/camera.mjpg" if self.physical else 0)
            frame, error = self.camera.latest if not self.camera.stop.is_set() else (None, None)
            fresh = frame is not None and time.monotonic() - frame[0] <= 0.25
            detected = fresh and frame[1]["detected"]
            if fresh:
                captured, target, preview = frame
                if captured != self.preview_time:
                    self.preview.image = tk.PhotoImage(data=preview, format="PPM")
                    self.preview.configure(image=self.preview.image)
                    self.preview_time = captured
            else:
                self.clear_preview()
            if self.physical and self.tracking and not fresh:
                self.press("stop")

            self.target_status.set(error or ("Target: Detected" if detected else "Target: Not Detected"))
            self.start_tracking.configure(
                text="Tracking enabled" if self.tracking else "Start Tracking",
                state="disabled" if self.tracking or self.sim_address is None or (self.physical and not detected) else "normal",
            )
            if self.tracking and self.sim_address is not None:
                if detected:
                    # Smooth visual commands here; the simulator also limits acceleration.
                    self.track_rates = tuple(old + 0.35 * (new - old) for old, new in
                                             zip(self.track_rates, self.visual_rates(target)))
                    speed, yaw = self.track_rates
                    self.command = f"track {speed:.4f} {yaw:.4f}"
                else:
                    self.track_rates = (0.0, 0.0)
                    self.command = "release"
                self.send_command()
        self.root.after(50, self.update_camera)

    def refresh(self):
        if self.voice_dry_run:
            self.poll_voice()
            self.root.after(50, self.refresh)
            return
        while True:
            try:
                packet, address = self.link.recvfrom(128)
            except BlockingIOError:
                break
            if self.physical and address[0] != "192.168.4.1":
                continue
            try:
                fields = packet.decode().split()
                command, pitch, speed, yaw = fields[:4]
                self.voice_ticket = int(fields[4]) if self.physical and len(fields) == 5 else None
            except ValueError:
                continue
            self.sim_address = address
            self.last_status = time.monotonic()
            if self.physical and self.command.startswith("pv "):
                if command == "voice":
                    self.voice_ack_deadline = None
                elif self.voice_ack_deadline is None:
                    self.finish_voice_movement("release")
            if (self.physical and self.mode.get() == "voice" and command == "stop"
                    and self.command == "stop" and self.voice_ticket is not None):
                # Wait for the Pi to acknowledge STOP before using a new pulse ticket.
                self.command = "release"
            if command == "voice" and self.mode.get() == "voice" and self.voice_enabled:
                self.movement.set(self.voice_command.get())
            elif command != "tracking":
                self.movement.set("Stopped" if command in ("stop", "release") else command.title())
            else:
                speed_ref, yaw_ref = self.track_rates
                labels = []
                if abs(speed_ref) > 0.005:
                    labels.append("Forward" if speed_ref > 0 else "Backward")
                if abs(yaw_ref) > 0.005:
                    labels.append("Left" if yaw_ref > 0 else "Right")
                self.movement.set(" + ".join(labels) or "Stopped")
            self.pitch.set(f"{pitch}°")
            self.speed.set(f"{speed} m/s")
            self.yaw.set(f"{yaw} rad/s")

        if self.simulator is not None and self.simulator.poll() is not None:
            self.status.set("Simulation ended")
            self.clear_status()
            return
        if self.last_status is not None and time.monotonic() - self.last_status > 0.5:
            if self.command.startswith("pv "):
                print("Voice cancelled by panel: Pi telemetry lost", file=sys.stderr)
            self.status.set("Connection lost")
            self.clear_status()
        elif self.sim_address is not None:
            self.status.set("Connected to Raspberry Pi" if self.physical else "Connected · MuJoCo running")
            # Visual heartbeats are sent only after checking frame freshness.
            if not self.tracking:
                self.send_command()  # Also expires any voice pulse before polling new results.
                self.poll_voice()
        self.root.after(50, self.refresh)

    def clear_status(self):
        self.stop_listening()
        self.sim_address = None
        self.voice_ticket = None
        self.command = "release"
        self.tracking = False
        self.track_rates = (0.0, 0.0)
        self.movement.set("Stopped")
        for value in (self.pitch, self.speed, self.yaw):
            value.set("—")

    def close(self):
        if self.physical and self.sim_address is not None:
            self.shutdown_motors()
        else:
            self.press("stop")
        if self.camera is not None:
            self.camera.stop.set()
        if self.link is not None:
            self.link.close()
        # Leave the viewer running so the robot can settle. Close it to end physics.
        self.root.destroy()


def print_layout(window):
    print(f"Panel source: {Path(__file__).resolve()}", flush=True)
    print(f"Python: {sys.executable} | Tk: {window.tk.call('info', 'patchlevel')} | PID: {os.getpid()}", flush=True)

    def show(widget, depth=0):
        text = widget.cget("text") if "text" in widget.keys() else ""
        print(f"{'  ' * depth}{widget.winfo_class()} {text!s} [{widget.winfo_manager() or 'root'}]")
        for child in widget.winfo_children():
            if child.winfo_ismapped():
                show(child, depth + 1)

    show(window)
    sys.stdout.flush()


if __name__ == "__main__":
    gui_python = Path(__file__).resolve().parent / ".venv" / "gui" / "bin" / "python"
    if sys.platform == "darwin" and tk.TkVersion < 8.6 and gui_python.is_file():
        if Path(sys.executable) != gui_python:
            os.execv(str(gui_python), [str(gui_python), str(Path(__file__).resolve()), *sys.argv[1:]])
    window = tk.Tk()
    ControlPanel(window)
    if "--diagnose-layout" in sys.argv:
        window.after(150, print_layout, window)
    window.mainloop()
