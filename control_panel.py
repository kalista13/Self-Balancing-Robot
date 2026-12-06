"""Launch the Tkinter controls and the separate MuJoCo viewer."""

import os
from pathlib import Path
import socket
import subprocess
import sys
import threading
import time
import tkinter as tk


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
        self.command = "release"
        self.shutdown_requested = False
        self.sim_address = None
        self.last_status = None
        self.mode = tk.StringVar(value="manual")
        self.tracking = False
        self.track_rates = (0.0, 0.0)
        self.camera = None
        self.preview_time = None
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
        for column, (label, value) in enumerate((("Manual Control", "manual"), ("Visual Tracking", "visual"))):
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

        if self.physical:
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
        try:
            from gamepad_control import GamepadDriver
            self.gamepad = GamepadDriver(self)
        except Exception as error:  # no controller support: the GUI works as before
            print(f"Xbox controller disabled: {error}", flush=True)
            self.gamepad = None
        root.update_idletasks()
        root.minsize(root.winfo_reqwidth(), root.winfo_reqheight())
        root.after(50, self.update_camera)

        if self.physical:
            self.simulator = None
            self.status.set("Waiting for Raspberry Pi...")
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
        self.tracking = False
        self.track_rates = (0.0, 0.0)
        self.shutdown_button.configure(
            text="Shutdown requested...",
            state="disabled"
        )

        self.send_command()

    def send_command(self):
        if self.sim_address is not None:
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
        self.press("stop")
        visual = self.mode.get() == "visual"
        for button in self.direction_buttons:
            button.configure(state="disabled" if visual else "normal")
        if visual:
            if self.physical and self.camera is not None and not self.camera.thread.is_alive():
                self.camera.stop.set()
            self.visual.grid()
        else:
            if self.camera is not None and (not self.physical or not self.camera.thread.is_alive()):
                self.camera.stop.set()
            self.visual.grid_remove()
            self.clear_preview()

    def visual_rates(self, target):
        if self.physical:
            speed, yaw = tracking_rates(target, desired_width=0.75)
            return max(-0.16, min(0.16, speed)), max(-0.55, min(0.55, yaw))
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
        if self.mode.get() == "visual":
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
        while True:
            try:
                packet, address = self.link.recvfrom(128)
            except BlockingIOError:
                break
            if self.physical and address[0] != "192.168.4.1":
                continue
            try:
                command, pitch, speed, yaw = packet.decode().split()
            except ValueError:
                continue
            self.sim_address = address
            self.last_status = time.monotonic()
            if command != "tracking":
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
            self.status.set("Connection lost")
            self.clear_status()
        elif self.sim_address is not None:
            self.status.set("Connected to Raspberry Pi" if self.physical else "Connected · MuJoCo running")
            # Visual heartbeats are sent only after checking frame freshness.
            if not self.tracking:
                self.send_command()
        self.root.after(50, self.refresh)

    def clear_status(self):
        self.sim_address = None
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
