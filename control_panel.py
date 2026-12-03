"""Launch the Tkinter controls and the separate MuJoCo viewer."""

from pathlib import Path
import socket
import subprocess
import sys
import time
import tkinter as tk
from tkinter import ttk


class ControlPanel:
    def __init__(self, root):
        self.root = root
        self.command = "release"
        self.sim_address = None
        self.last_status = None
        self.link = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.link.bind(("127.0.0.1", 0))
        self.link.setblocking(False)

        root.title("BalanceBot Control")
        root.resizable(False, False)
        panel = ttk.Frame(root, padding=20)
        panel.grid()
        ttk.Label(panel, text="BalanceBot", font=("TkDefaultFont", 22, "bold")).grid(
            row=0, column=0, columnspan=3, sticky="w"
        )
        ttk.Label(panel, text="Hold a direction to move. Release to stop.").grid(
            row=1, column=0, columnspan=3, sticky="w", pady=(2, 14)
        )
        for label, row, column in (
            ("Forward", 2, 1), ("Left", 3, 0), ("Stop", 3, 1),
            ("Right", 3, 2), ("Backward", 4, 1),
        ):
            button = tk.Button(panel, text=label.upper(), width=10, height=2,
                               font=("TkDefaultFont", 14, "bold"), takefocus=False)
            button.grid(row=row, column=column, padx=3, pady=3, sticky="nsew")
            button.bind("<ButtonPress-1>", self.press_button)
        root.bind("<ButtonRelease-1>", lambda event: self.release())
        root.bind("<FocusOut>", lambda event: self.release())
        root.protocol("WM_DELETE_WINDOW", self.close)

        self.status = tk.StringVar(value="Starting MuJoCo…")
        self.movement = tk.StringVar(value="Stopped")
        self.pitch = tk.StringVar(value="—")
        self.speed = tk.StringVar(value="—")
        self.yaw = tk.StringVar(value="—")
        ttk.Separator(panel).grid(row=5, column=0, columnspan=3, sticky="ew", pady=14)
        ttk.Label(panel, textvariable=self.status).grid(row=6, columnspan=3, sticky="w")
        for row, (label, value) in enumerate((
            ("Command", self.movement), ("Estimated pitch", self.pitch),
            ("Forward velocity", self.speed), ("Yaw rate", self.yaw),
        ), start=7):
            ttk.Label(panel, text=label).grid(row=row, column=0, columnspan=2, sticky="w", pady=3)
            ttk.Label(panel, textvariable=value).grid(row=row, column=2, sticky="e")

        interpreter = Path(sys.executable)
        viewer_python = interpreter.with_name("mjpython") if sys.platform == "darwin" else interpreter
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

    def send_command(self):
        if self.sim_address is not None:
            try:
                self.link.sendto(self.command.encode(), self.sim_address)
            except (BlockingIOError, ConnectionRefusedError):
                pass  # The simulator's timeout also covers missed packets.

    def press(self, command):
        if self.sim_address is not None:
            self.command = command
            self.send_command()

    def press_button(self, event):
        self.press(event.widget.cget("text").lower())
        # Handle the press ourselves so native button tracking cannot delay heartbeats.
        return "break"

    def release(self):
        if self.command != "stop":
            self.command = "release"
            self.send_command()

    def refresh(self):
        while True:
            try:
                packet, address = self.link.recvfrom(128)
            except BlockingIOError:
                break
            command, pitch, speed, yaw = packet.decode().split()
            self.sim_address = address
            self.last_status = time.monotonic()
            self.movement.set("Stopped" if command in ("stop", "release") else command.title())
            self.pitch.set(f"{pitch}°")
            self.speed.set(f"{speed} m/s")
            self.yaw.set(f"{yaw} rad/s")

        if self.simulator.poll() is not None:
            self.status.set("Simulation ended")
            self.clear_status()
            return
        if self.last_status is not None and time.monotonic() - self.last_status > 0.5:
            self.status.set("Connection lost")
            self.clear_status()
        elif self.sim_address is not None:
            self.status.set("Connected · MuJoCo running")
            self.send_command()
        self.root.after(50, self.refresh)

    def clear_status(self):
        self.sim_address = None
        self.command = "release"
        self.movement.set("Stopped")
        for value in (self.pitch, self.speed, self.yaw):
            value.set("—")

    def close(self):
        self.press("stop")
        self.link.close()
        # Leave the viewer running so the robot can settle. Close it to end physics.
        self.root.destroy()


if __name__ == "__main__":
    window = tk.Tk()
    ControlPanel(window)
    window.mainloop()
