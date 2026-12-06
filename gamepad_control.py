"""Xbox controller input for control_panel.py (laptop side only, Windows XInput).

The controller sends the same UDP commands the GUI already sends, so nothing changes
on the Raspberry Pi:
  "track <speed> <yaw>" while a stick is pushed, "release" when it returns to centre,
  "stop" for B, and "shutdown" only after the deliberate View + Menu hold.
The robot clamps and scales these exactly as it does for the GUI buttons, so a full stick
gives the same top speed as holding FORWARD (0.08 m/s) or LEFT (0.33 rad/s) in the GUI.

Mapping
  Left stick up/down       forward / backward, faster the further it is pushed
  Right stick left/right   turn left / right, faster the further it is pushed
  LB (hold)                precision: half speed and half turn rate
  B                        STOP (keeps balancing, cancels visual tracking)
  Y                        cycle Manual -> Visual -> Voice (when available) -> Manual
  A                        Start Tracking (Visual mode, when the target is detected)
  View + Menu, hold 1 s    SHUT DOWN MOTORS (physical robot only)

After B, Y, or plugging the controller in, the sticks are ignored until both are let go
to centre, so a stick that is already pushed never makes the robot lurch.
With no controller the panel works exactly as before; plugging one in later is detected.
"""

import ctypes
import math
import sys
import time
import tkinter as tk

MAX_SPEED = 0.16       # what the GUI's FORWARD button sends; the robot halves it -> 0.08 m/s
MAX_YAW = 0.55         # what the GUI's LEFT button sends; the robot scales it by 0.6 -> 0.33 rad/s
DEADZONE = 0.20        # fraction of stick travel ignored around centre (sticks drift)
SLOW_FACTOR = 0.5      # LB precision mode
SHUTDOWN_HOLD = 1.0    # seconds View + Menu must be held together
POLL_MS = 40           # 25 Hz; the robot drops movement after 0.30 s without a command
RESCAN_S = 1.0         # how often to look for a controller while none is connected

HELP = ("Left stick: drive  |  Right stick: turn  |  LB: slow  |  B: STOP  |  Y: switch mode  |  "
        "A: start tracking  |  hold View+Menu 1 s: shut down motors")


def shape(value, deadzone=DEADZONE):
    """Map a raw stick value (-1..1) to -1..1, zero inside the dead zone and rising from 0 past it."""
    if not math.isfinite(value) or abs(value) <= deadzone:
        return 0.0
    return math.copysign(min(1.0, (abs(value) - deadzone) / (1.0 - deadzone)), value)


def stick_rates(left_y, right_x, slow=False):
    """Stick positions -> (forward speed, left-positive yaw rate) as the GUI's track command."""
    scale = SLOW_FACTOR if slow else 1.0
    speed = shape(left_y) * MAX_SPEED * scale
    yaw = -shape(right_x) * MAX_YAW * scale     # stick right is +x, robot yaw is left-positive
    return speed + 0.0, yaw + 0.0           # + 0.0 turns -0.0 into 0.0


class _XGamepad(ctypes.Structure):
    _fields_ = [("wButtons", ctypes.c_ushort), ("bLeftTrigger", ctypes.c_ubyte),
                ("bRightTrigger", ctypes.c_ubyte), ("sThumbLX", ctypes.c_short),
                ("sThumbLY", ctypes.c_short), ("sThumbRX", ctypes.c_short),
                ("sThumbRY", ctypes.c_short)]


class _XState(ctypes.Structure):
    _fields_ = [("dwPacketNumber", ctypes.c_uint), ("Gamepad", _XGamepad)]


class XInputPad:
    """Reads the first connected Xbox controller through Windows' built-in XInput."""

    name = "Xbox controller"
    buttons = {"MENU": 0x0010, "VIEW": 0x0020, "LB": 0x0100, "RB": 0x0200,
               "A": 0x1000, "B": 0x2000, "X": 0x4000, "Y": 0x8000}

    def __init__(self):
        for library in ("xinput1_4", "xinput1_3", "xinput9_1_0"):
            try:
                self.dll = ctypes.WinDLL(library)
                break
            except OSError:
                continue
        else:
            raise OSError("XInput is not available")
        self.index = None

    def read(self):
        """Return (left_x, left_y, right_x, right_y, pressed button names), or None."""
        state = _XState()
        for index in ([self.index] if self.index is not None else range(4)):
            if self.dll.XInputGetState(index, ctypes.byref(state)) == 0:
                self.index = index
                pad = state.Gamepad
                held = {name for name, mask in self.buttons.items() if pad.wButtons & mask}
                axes = (pad.sThumbLX, pad.sThumbLY, pad.sThumbRX, pad.sThumbRY)
                return tuple(max(-1.0, value / 32767.0) for value in axes) + (held,)
        self.index = None
        return None


def open_pad():
    if sys.platform != "win32":
        return None
    try:
        return XInputPad()
    except OSError:
        return None


class GamepadDriver:
    """Polls the controller from the Tk loop and drives the ControlPanel's own methods."""

    def __init__(self, panel, pad="auto"):
        self.panel = panel
        self.pad = open_pad() if pad == "auto" else pad
        self.connected = False
        self.driving = False
        self.wait_for_centre = True
        self.previous = set()
        self.shutdown_since = None
        self.next_scan = 0.0
        self.text = tk.StringVar(master=panel.root)
        frame = tk.LabelFrame(panel.root, text="Xbox controller", padx=12, pady=6)
        frame.grid(row=3, column=0, sticky="ew", padx=20, pady=(0, 16))
        tk.Label(frame, textvariable=self.text, anchor="w", justify="left").pack(anchor="w")
        tk.Label(frame, text=HELP, anchor="w", justify="left", wraplength=560,
                 fg="#555555").pack(anchor="w")
        self.set_text("Not found: GUI buttons still work. Plug in or pair the controller."
                      if self.pad is not None else
                      "Not supported on this computer (needs Windows XInput): GUI buttons still work.")
        panel.root.after(POLL_MS, self.poll)

    def set_text(self, text):
        if self.text.get() != text:
            self.text.set(text)

    def poll(self):
        try:
            self.step(time.monotonic())
        except Exception as error:      # the controller must never take the GUI down
            self.stop_driving()
            self.set_text(f"Controller disabled after an error: {error}. GUI buttons still work.")
            return
        self.panel.root.after(POLL_MS, self.poll)

    def step(self, now):
        state = None
        if self.pad is not None and (self.connected or now >= self.next_scan):
            state = self.pad.read()
            if state is None:
                self.next_scan = now + RESCAN_S
        if state is None:
            if self.connected:
                self.stop_driving()
                self.set_text("Disconnected: movement released. GUI buttons still work.")
            self.connected = False
            self.wait_for_centre = True
            self.previous = set()
            self.shutdown_since = None
            return
        self.connected = True
        _, left_y, right_x, _, held = state
        pressed = held - self.previous
        self.previous = held
        panel = self.panel

        if "B" in pressed:
            self.wait_for_centre = True
            self.driving = False
            panel.press("stop")
        if "Y" in pressed and not panel.shutdown_requested:
            self.wait_for_centre = True
            self.driving = False            # change_mode() below sends STOP
            order = ["manual", "visual"] + (["voice"] if getattr(panel, "voice_enabled", False) else [])
            current = panel.mode.get()
            panel.mode.set(order[(order.index(current) + 1) % len(order)] if current in order else "manual")
            panel.change_mode()
        if ("A" in pressed and panel.mode.get() == "visual"
                and str(panel.start_tracking.cget("state")) == "normal"):
            panel.arm_tracking()

        message = None
        if panel.physical and {"VIEW", "MENU"} <= held and not panel.shutdown_requested:
            if self.shutdown_since is None:
                self.shutdown_since = now
            if now - self.shutdown_since >= SHUTDOWN_HOLD:
                self.wait_for_centre = True
                self.stop_driving()
                panel.shutdown_motors()
            else:
                message = "Keep holding View + Menu to SHUT DOWN MOTORS..."
        else:
            self.shutdown_since = None

        self.drive(*stick_rates(left_y, right_x, "LB" in held))
        if message is None:
            if panel.shutdown_requested:
                message = "Connected. Motors shut down."
            elif panel.mode.get() == "visual":
                message = "Connected. Visual mode: A starts tracking, B stops, Y next mode."
            elif panel.mode.get() == "voice":
                message = "Connected. Voice mode: speak a command, B stops, Y back to manual."
            elif self.wait_for_centre and not self.driving:
                message = "Connected. Let both sticks return to centre to drive."
            else:
                message = "Connected. Ready to drive."
        self.set_text(message)

    def drive(self, speed, yaw):
        panel = self.panel
        active = speed != 0.0 or yaw != 0.0
        if not active:
            self.wait_for_centre = False
        allowed = (panel.mode.get() == "manual" and panel.sim_address is not None
                   and not panel.shutdown_requested and not panel.tracking
                   and not self.wait_for_centre)
        if active and allowed:
            self.driving = True
            panel.track_rates = (speed, yaw)     # lets the panel label the motion
            panel.command = f"track {speed:.4f} {yaw:.4f}"
            panel.send_command()
        else:
            self.stop_driving()

    def stop_driving(self):
        """Return to zero once, without overwriting a STOP or the GUI's own commands."""
        if not self.driving:
            return
        self.driving = False
        panel = self.panel
        if not panel.tracking:
            panel.track_rates = (0.0, 0.0)
        if panel.command.startswith("track"):
            panel.command = "release"
            panel.send_command()
