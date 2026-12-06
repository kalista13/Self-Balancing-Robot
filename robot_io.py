"""How to talk to BalanceBot: read the IMU and wheels, send wheel torques, run at a fixed rate,
stop safely. There is no controller in here: that is yours to write, in controller().

    python3 robot_io.py --sim                  # against the MuJoCo model
    mjpython robot_io.py --sim --view          # same, with a 3D view (macOS)
    sudo python3 robot_io.py --read            # robot: print the sensors, motors off
    sudo python3 robot_io.py --wheel-test      # robot: nudge each wheel (lift it first)
    sudo python3 robot_io.py                   # robot: run controller()

The program is the same on both; only the Robot class changes. Robot.step() sends the wheel
torques and returns the readings, already in the robot's own frame:

    x forward (toward the side the Pi is on), y left (along the axle), z up
    pitch > 0 = leaning forward;  wheel angle > 0 = rolled forward;  yaw > 0 = turning left

Try your controller in --sim first. On the robot, start with a low --torque-limit, hold it
upright when it starts, and keep a hand near it.
"""
import argparse, asyncio, json, math, os, socket, sys, time
import numpy as np

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT)

DT = 0.005            # s, 200 Hz. One pi3hat cycle (both motors + IMU) takes ~2.7 ms on the Pi 4
WHEEL_R = 0.0575      # m (115 mm wheels)
TRACK = 0.1546        # m between the wheel contact points
TILT_CUTOFF = 40.0    # deg: motors off past this


# ---------------------------------------------------------------------------------------------
# The real robot: Raspberry Pi 4 + mjbots pi3hat + two moteus r4.11 (one per CAN bus)
# ---------------------------------------------------------------------------------------------
class RealRobot:
    def __init__(self, torque_limit):
        import moteus, moteus_pi3hat
        self.moteus = moteus
        # robot.json holds this robot's wiring and IMU calibration (see ROBOT.md)
        self.r = json.load(open(os.path.join(ROOT, "robot.json")))
        self.torque_limit = torque_limit
        # moteus_pi3hat 1.1.0 crashes when the IMU is read in the same cycle as the motors
        # unless its IMU message has a 'channel' attribute
        moteus_pi3hat.CanAttitudeWrapper.channel = None
        self.transport = moteus_pi3hat.Pi3HatRouter(servo_bus_map={
            self.r["left"]["bus"]: [self.r["left"]["id"]], self.r["right"]["bus"]: [self.r["right"]["id"]]})
        self.motor = {side: moteus.Controller(id=self.r[side]["id"], transport=self.transport)
                      for side in ("left", "right")}
        self.R = imu_to_body(self.r["imu_up"], self.r["imu_axle"])
        self.pitch_trim = math.radians(self.r.get("pitch_trim_deg", 0.0))

    def _torque_command(self, side, tau):
        # Pure torque: position=nan and kp=kd=0 turn the moteus position loop off, so the motor
        # just makes feedforward_torque (N m). The watchdog stops the motor if commands stop
        # arriving (program crashed, Pi froze). query=True asks for position, velocity, etc. back.
        return self.motor[side].make_position(
            position=math.nan, velocity=0.0, kp_scale=0.0, kd_scale=0.0,
            feedforward_torque=self.r[side]["sign"] * tau,     # sign: + rolls this wheel forward
            maximum_torque=self.torque_limit, watchdog_timeout=0.1, query=True)

    async def step(self, tau_left, tau_right, motors_on=True):
        if motors_on:
            cmds = [self._torque_command("left", tau_left), self._torque_command("right", tau_right)]
        else:
            cmds = [self.motor[s].make_stop(query=True) for s in ("left", "right")]
        try:
            # one SPI transaction: both CAN commands out, both replies and the IMU back.
            # If a moteus does not answer the cycle never returns, hence the timeout.
            replies = await asyncio.wait_for(self.transport.cycle(cmds, request_attitude=True), 0.004)
        except asyncio.TimeoutError:
            raise RuntimeError("a moteus did not answer (powered? CAN cable? id/bus in robot.json?)")

        out = {"wheel_pos": [0.0, 0.0], "wheel_vel": [0.0, 0.0], "voltage": None, "fault": None}
        Reg = self.moteus.Register
        for msg in replies:
            if msg.id == -1:                                   # the pi3hat IMU
                acc = raw_accel(msg)                           # m/s^2, gravity included
                gyro = np.radians([msg.rate_dps.x, msg.rate_dps.y, msg.rate_dps.z])
                out["acc"] = self.R @ acc
                out["gyro"] = self.R @ gyro
                continue
            for i, side in enumerate(("left", "right")):
                if msg.id == self.r[side]["id"]:
                    s = self.r[side]["sign"]
                    # moteus reports revolutions of the rotor relative to its stator, i.e. the
                    # wheel angle relative to the body (direct drive, no gearbox)
                    out["wheel_pos"][i] = s * 2 * math.pi * msg.values[Reg.POSITION]    # rad
                    out["wheel_vel"][i] = s * 2 * math.pi * msg.values[Reg.VELOCITY]    # rad/s
                    out["voltage"] = msg.values.get(Reg.VOLTAGE)
                    if msg.values.get(Reg.MODE) == 1:          # 1 = fault
                        out["fault"] = "%s wheel fault %s" % (side, msg.values.get(Reg.FAULT))
        return out

    async def stop(self):
        await self.transport.cycle([self.motor[s].make_stop() for s in ("left", "right")])


def raw_accel(att):
    """The pi3hat reports acceleration with gravity removed. Controllers want the raw
    accelerometer (gravity in it tells you the tilt), so put it back. The formula is the
    pi3hat firmware's own, inverted (fw/attitude_reference.h in mjbots/pi3hat)."""
    q = att.attitude; w, x, y, z = q.w, q.x, q.y, q.z
    down = -np.array([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)])
    return np.array([att.accel_mps2.x, att.accel_mps2.y, att.accel_mps2.z]) + 9.81 * down


def imu_to_body(up, axle):
    """Rotation from the IMU's axes to the robot's (rows: forward, left, up)."""
    a = np.array(axle, float); a /= np.linalg.norm(a)
    u = np.array(up, float); u -= a * (a @ u); u /= np.linalg.norm(u)
    return np.array([np.cross(a, u), a, u])


# ---------------------------------------------------------------------------------------------
# The simulator: the same step() on the MuJoCo model, with sensor noise and a one-cycle delay
# ---------------------------------------------------------------------------------------------
class SimRobot:
    def __init__(self, torque_limit, view=False, **variant):
        import bbsim
        self.sim = bbsim.Sim(dt=DT, **variant)        # held upright by a "hand", like you will
        self.R = imu_to_body(bbsim.SIM_IMU_UP, bbsim.SIM_IMU_AXLE)
        self.torque_limit = torque_limit
        self.viewer = None
        if view:
            import mujoco.viewer
            self.viewer = mujoco.viewer.launch_passive(self.sim.m, self.sim.d)

    async def step(self, tau_left, tau_right, motors_on=True):
        acc, gyro, pos, vel = self.sim.sense()
        if motors_on and self.sim.held and not getattr(self, "lifted", False):
            self.sim.release()               # the hand holding it upright lets go
        lim = self.torque_limit
        if not motors_on:
            tau_left = tau_right = 0.0
        self.sim.actuate(max(-lim, min(lim, tau_left)), max(-lim, min(lim, tau_right)))
        if self.viewer is not None:
            self.viewer.sync()
        return {"acc": self.R @ acc, "gyro": self.R @ gyro, "wheel_pos": list(pos),
                "wheel_vel": list(vel), "voltage": 36.0, "fault": None}

    async def stop(self):
        pass

    def lift(self):
        self.lifted = True
        self.sim.lift(0.05)                  # the hand holds it 5 cm up: wheels spin freely

    def push(self, newtons):
        self.sim.push(newtons)               # a 0.1 s shove at the battery, forward if > 0


# ---------------------------------------------------------------------------------------------
# Your controller goes here
# ---------------------------------------------------------------------------------------------
def controller(s, t):
    """Called every DT seconds with the latest readings s (robot frame, see the top of the file):

        s["acc"]        accelerometer, m/s^2 (gravity included: at rest it reads about [0, 0, 9.8])
        s["gyro"]       rotation rates, rad/s: [roll, pitch (about the axle), yaw]
        s["wheel_pos"]  [left, right] wheel angle relative to the body, rad, from where it started
        s["wheel_vel"]  [left, right] wheel speed relative to the body, rad/s
        s["voltage"]    battery, V

    t is the time since the motors came on. Return the (left, right) wheel torque in N m;
    + rolls that wheel forward. Whatever you return is clipped to --torque-limit.
    """
    # Control loop time step (200 Hz)
    dt = 0.005

    # Read accelerometer and gyroscope
    ax = s["acc"][0]
    az = s["acc"][2]
    pitch_rate = s["gyro"][1]

    # Estimate tilt from gravity
    accel_pitch = math.atan2(-ax, az)

    # Initialize the pitch estimate on the first call
    if not hasattr(controller, "pitch"):
        controller.pitch = accel_pitch

    # Complementary filter
    alpha = 0.98

    controller.pitch = (
        alpha * (controller.pitch + pitch_rate * dt)
        + (1 - alpha) * accel_pitch
    )

    # PD controller gains (initial experimental values)
    Kp = 3.0
    Kd = 0.2    # was 0.1: more damping for the 4-5 Hz rocking seen while driving

    # Calculate corrective torque
    torque = Kp * controller.pitch + Kd * pitch_rate

    # Both wheels receive the same torque for balancing
    return torque, torque



def wheel_test(s, t):
    """--wheel-test: each wheel in turn gets a small forward torque. Use it with the robot lying on
    a ball or held off the floor, to see that commands reach the motors and + means forward."""
    if t < 1.0:
        return 0.15, 0.0             # left wheel forward
    if 1.5 < t < 2.5:
        return 0.0, 0.15             # right wheel forward
    return 0.0, 0.0


def tilt_from_gravity(acc):
    """A rough tilt for the safety cutoff only: wrong while the robot accelerates."""
    return math.degrees(math.atan2(-acc[0], acc[2]))


def manual_test_rates(t):
    """Return the forward speed (m/s) and left-positive yaw rate (rad/s)."""
    # Each two-second pulse starts and ends at rest with zero acceleration.
    if 2.0 <= t < 4.0:
        return 0.20 * math.sin(math.pi * (t - 2.0) / 2.0) ** 2, 0.0
    if 6.0 <= t < 8.0:
        return -0.20 * math.sin(math.pi * (t - 6.0) / 2.0) ** 2, 0.0
    if 10.0 <= t < 14.0:
        direction = 1.0 if t < 12.0 else -1.0
        return 0.0, direction * 0.65 * math.sin(math.pi * (t - 10.0) / 2.0) ** 2
    return 0.0, 0.0


class LiveMovement:
    """A nonblocking localhost link to the control panel."""

    commands = {
        b"forward": (0.16, 0.0),
        b"backward": (-0.16, 0.0),
        b"left": (0.0, 0.55),
        b"right": (0.0, -0.55),
        b"release": (0.0, 0.0),
        b"stop": (0.0, 0.0),
    }

    def __init__(self, panel_port, panel_host="127.0.0.1", allow_shutdown=False):
        self.allow_shutdown = allow_shutdown
        self.shutdown_requested = False
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(("0.0.0.0", 0))
        self.socket.connect((panel_host, panel_port))
        self.socket.setblocking(False)
        self.command = b"release"
        self.target = (0.0, 0.0)
        self.last_command = -math.inf
        self.speed = self.yaw_rate = 0.0

    def rates(self):
        now = time.monotonic()
        # Bound the work even if the GUI sends more than one packet per cycle.
        for _ in range(16):
            try:
                packet = self.socket.recv(32)
            except (BlockingIOError, ConnectionRefusedError):
                break
            if packet == b"shutdown" and self.allow_shutdown:
                self.shutdown_requested = True
                self.target = (0.0, 0.0)
                self.speed = self.yaw_rate = 0.0
                return 0.0, 0.0
            if packet in self.commands:
                self.command = packet
                self.target = self.commands[packet]
                self.last_command = now
                if packet == b"stop":
                    self.speed = self.yaw_rate = 0.0
            elif packet.startswith(b"track "):
                try:
                    speed, yaw_rate = map(float, packet.split()[1:])
                except ValueError:
                    continue
                if math.isfinite(speed) and math.isfinite(yaw_rate):
                    self.command = b"tracking"
                    self.target = (max(-0.20, min(0.20, speed)), max(-0.65, min(0.65, yaw_rate)))
                    self.last_command = now
        if now - self.last_command > 0.30:
            self.command = b"release"
            self.target = (0.0, 0.0)
        speed, yaw_rate = self.target
        self.speed += max(-0.4 * DT, min(0.4 * DT, speed - self.speed))
        self.yaw_rate += max(-1.4 * DT, min(1.4 * DT, yaw_rate - self.yaw_rate))
        return self.speed, self.yaw_rate

    def report(self, pitch, speed, yaw_rate):
        packet = f"{self.command.decode()} {pitch:.2f} {speed:.3f} {yaw_rate:.3f}"
        try:
            self.socket.send(packet.encode())
        except (BlockingIOError, ConnectionRefusedError):
            pass


# ---------------------------------------------------------------------------------------------
async def main(a):
    robot = (SimRobot(a.torque_limit, a.view, friction=a.friction) if a.sim
             else RealRobot(a.torque_limit))
    control = wheel_test if a.wheel_test else controller
    if a.sim and a.wheel_test:
        robot.lift()
    manual_test = getattr(a, "manual_test", False)
    panel_port = a.control_port
    live = LiveMovement(panel_port, a.control_host, allow_shutdown=not a.sim) if panel_port is not None else None
    duration = 16.0 if manual_test else (3.0 if a.wheel_test else a.duration)
    print("motors off; printing the sensors (Ctrl-C to stop)" if a.read else
          "motors on for %.0f s (Ctrl-C to stop)" % duration)
    wheel0 = None
    driving = manual_test or live is not None
    wheel_feedback = driving or (a.wheel_feedback and not a.wheel_test)
    initial_pitch = None
    position_target = 0.0
    previous_velocity_target = 0.0
    t0 = time.perf_counter(); t_next = t0; k = 0; tau = (0.0, 0.0)
    # --log: one CSV row per control cycle. It only records; nothing feeds back into the controller.
    log_file = None
    log_last = None
    velocity_target = yaw_rate_target = position = velocity = math.nan
    try:
        if a.log and not a.read:
            log_file = open(a.log, "w", buffering=1 << 16)
            log_file.write("t,loop_dt_ms,command,pitch_deg,pitch_rate,yaw_rate,acc_x,acc_z,"
                           "wheel_pos_L,wheel_pos_R,wheel_vel_L,wheel_vel_R,position,velocity,"
                           "position_target,velocity_target,yaw_rate_target,tau_L,tau_R,voltage\n")
            print("logging to", a.log)
        if not (a.sim or a.read or a.wheel_test):
            print("Hold upright: waiting for stable tilt")
            stable = 0
            deadline = time.monotonic() + 10
            while stable < 50:
                if time.monotonic() > deadline:
                    print("Startup failed: robot not stable")
                    return

                s = await robot.step(0.0, 0.0, motors_on=False)
                tilt = tilt_from_gravity(s["acc"])

                if s["fault"]:
                    print(s["fault"])
                    return

                if (abs(tilt) < 2.0
                        and abs(s["gyro"][1]) < 0.15
                        and max(abs(v) for v in s["wheel_vel"]) < 0.5):
                    stable += 1
                else:
                    stable = 0

                await asyncio.sleep(DT)

            controller.pitch = math.radians(tilt)
            t0 = t_next = time.perf_counter()
            print("Controller ready")

        live_started = time.monotonic()
        while a.read or k * DT < duration:
            sim_time = k * DT
            if live and a.sim and robot.viewer is not None and not robot.viewer.is_running():
                break
            log_pitch = a.sim and not live and sim_time < 1.0 and k % int(0.02 / DT) == 0
            if a.sim:
                # Match the sensor sample, which step() reads before advancing physics.
                true_pitch = math.degrees(robot.sim.true_pitch())
            s = await robot.step(*tau, motors_on=not a.read)
            if s["fault"]:
                print("stopping:", s["fault"]); break
            if wheel0 is None:
                wheel0 = list(s["wheel_pos"])        # the moteus counts from power-up, not from 0
            s["wheel_pos"] = [p - p0 for p, p0 in zip(s["wheel_pos"], wheel0)]
            tilt = tilt_from_gravity(s["acc"])
            safety_tilt = true_pitch if a.sim else tilt
            if not a.read and not a.wheel_test and abs(safety_tilt) > TILT_CUTOFF:
                print("tilted past %.0f deg: motors off" % TILT_CUTOFF); break
            if not a.read:
                lim = a.torque_limit
                requested_torque = control(s, k * DT)
                if wheel_feedback:
                    if initial_pitch is None:
                        initial_pitch = controller.pitch
                    # Encoders measure wheel rotation relative to the body.
                    position = WHEEL_R * (sum(s["wheel_pos"]) / 2 + controller.pitch - initial_pitch)
                    velocity = WHEEL_R * (sum(s["wheel_vel"]) / 2 + s["gyro"][1])
                    if driving:
                        velocity_target, yaw_rate_target = live.rates() if live else manual_test_rates(sim_time)
                        if live and live.shutdown_requested:
                            print("GUI shutdown requested")
                            break

                        if live and not a.sim:
                            if time.monotonic() - max(live.last_command, live_started) > 1.0:
                                print("GUI connection lost: shutting down")
                                break
                        if live is not None and not a.sim:
                            velocity_target *= 0.5
                            yaw_rate_target *= 0.6
                        if manual_test and not a.sim:
                            velocity_target *= 0.5
                            yaw_rate_target *= 0.5
                        # Integrate speed into the position target. At rest, hold that target.
                        # Feedforward: lean into a speed change straight away (accel term) and supply the
                        # steady driving torque directly (velocity term), so the robot no longer has to
                        # fall ~13 cm behind its target before it moves. Zero when standing still.
                        target_accel = (velocity_target - previous_velocity_target) / DT
                        previous_velocity_target = velocity_target
                        start_assist = 0.0
                        if velocity_target != 0.0:
                            # Start assist (Fix 4), only while a move is commanded. The logs show starts
                            # stalling for up to 4 s, then lurching to 3x speed as the robot catches up.
                            # 1) Never let the target get more than 3 cm ahead or behind, so no wind-up.
                            position_target = position - max(-0.03, min(0.03, position - position_target))
                            # 2) A breakaway push in the commanded direction, fading out by half speed.
                            fade = max(0.0, 1.0 - abs(velocity) / (0.5 * abs(velocity_target)))
                            start_assist = math.copysign(0.04, velocity_target) * fade
                        correction = (0.4 * (position - position_target) + 0.6 * (velocity - velocity_target)
                                      + 0.5 * velocity_target - 0.2 * target_accel + start_assist)
                        position_target += velocity_target * DT
                        balance = max(-lim, min(lim, requested_torque[0] + correction))
                        # Positive yaw means the right wheel drives harder. Give balance
                        # priority by limiting steering to the torque both wheels have left.
                        steering_limit = min(0.08 if a.sim else 0.10, lim - abs(balance))
                        # Physical: feedforward gives a turn the same initial push as before, while
                        # the lower gyro feedback gain (was 0.267) stops the ~16 Hz yaw buzz in the logs.
                        if a.sim:
                            steering = 0.07 * (yaw_rate_target - s["gyro"][2])
                        else:
                            steering = 0.07 * yaw_rate_target + 0.10 * (yaw_rate_target - s["gyro"][2])
                        steering = max(-steering_limit, min(steering_limit, steering))
                        requested_torque = balance - steering, balance + steering
                        if live and k % 10 == 0:
                            live.report(math.degrees(controller.pitch), velocity, s["gyro"][2])
                    else:
                        # Forward drift commands torque that first tips the body back.
                        correction = 0.4 * position + 0.6 * velocity
                        requested_torque = tuple(torque + correction for torque in requested_torque)
                tau = tuple(max(-lim, min(lim, x)) for x in requested_torque)
                if log_file is not None:
                    now = time.perf_counter()
                    loop_dt = (now - log_last) * 1000 if log_last is not None else math.nan
                    log_last = now
                    log_file.write("%.4f,%.2f,%s," % (now - t0, loop_dt, live.command.decode() if live else "")
                                   + ",".join("%.5f" % x for x in (
                                       math.degrees(getattr(controller, "pitch", math.nan)),
                                       s["gyro"][1], s["gyro"][2], s["acc"][0], s["acc"][2],
                                       *s["wheel_pos"], *s["wheel_vel"], position, velocity,
                                       position_target, velocity_target, yaw_rate_target, *tau,
                                       s["voltage"] if s["voltage"] is not None else math.nan))
                                   + "\n")
            if a.sim and a.push and abs(k * DT - 3.0) < DT / 2:
                robot.push(a.push); print("push %+.0f N" % a.push)
            if log_pitch and hasattr(controller, "pitch"):
                estimated_pitch = math.degrees(controller.pitch)
                average_position = sum(s["wheel_pos"]) / 2
                average_velocity = sum(s["wheel_vel"]) / 2
                print(f"t={sim_time:.2f} s | TRUE PITCH: {true_pitch:+.2f} deg | "
                      f"ESTIMATED PITCH: {estimated_pitch:+.2f} deg | "
                      f"pitch rate={s['gyro'][1]:+.2f} rad/s | "
                      f"avg wheel pos={average_position:+.3f} rad | "
                      f"avg wheel vel={average_velocity:+.2f} rad/s | "
                      f"torque L={tau[0]:+.3f} R={tau[1]:+.3f} N m")
            if not live and k % int(0.2 / DT) == 0:
                print("acc %s m/s2  gyro %s rad/s  wheels %+7.2f %+7.2f rad  %+6.1f %+6.1f rad/s  "
                      "tilt %+5.1f deg  torque %+.2f %+.2f  %s" % (
                          np.round(s["acc"], 2), np.round(s["gyro"], 2), *s["wheel_pos"], *s["wheel_vel"],
                          tilt, *tau, "%.1f V" % s["voltage"] if s["voltage"] else ""))
            k += 1
            # keep a fixed rate on the robot (the simulator runs as fast as it can, unless viewed)
            if not a.sim or a.view or live:
                t_next += DT
                rest = t_next - time.perf_counter()
                if rest > 0.0015:
                    time.sleep(rest - 0.001)         # the OS wakes us a little late,
                while time.perf_counter() < t_next:  # so spin out the last millisecond
                    pass
    except KeyboardInterrupt:
        pass
    finally:
        if live:
            live.socket.close()
            if a.sim and robot.viewer is not None:
                robot.viewer.close()
        await robot.stop()
        print("motors off")
        if log_file is not None:
            log_file.close()
            print("log saved:", a.log)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", action="store_true", help="run on the MuJoCo model")
    ap.add_argument("--view", action="store_true", help="with --sim: show it (use mjpython on macOS)")
    ap.add_argument("--read", action="store_true", help="motors off, just print the sensors")
    ap.add_argument("--wheel-test", action="store_true", help="nudge each wheel forward in turn")
    ap.add_argument("--duration", type=float, default=20.0, help="s with the motors on")
    ap.add_argument("--torque-limit", type=float, default=0.8, help="N m per wheel (motor peak ~1.7)")
    ap.add_argument("--push", type=float, default=0.0, help="with --sim: shove it with this many N at 3 s")
    ap.add_argument("--friction", type=float, default=0.6, help="with --sim: wheel-floor friction")
    ap.add_argument("--wheel-feedback", action="store_true", help="add experimental wheel feedback")
    ap.add_argument("--log", help="write every control cycle to this CSV file (off by default)")
    ap.add_argument("--manual-test", action="store_true", help="run the 16-second movement sequence")
    ap.add_argument("--control-port", type=int, help="with --sim: connect to the control panel's localhost port")
    ap.add_argument("--control-host", default="127.0.0.1",
                    help="IP address of the control panel")
    args = ap.parse_args()
    if args.control_port is not None and (
        not 1 <= args.control_port <= 65535 or args.read or args.wheel_test
        or args.wheel_feedback or args.manual_test
    ):
        ap.error("--control-port requires a valid UDP port and a separate balancing run")
    if args.manual_test and (args.read or args.wheel_test or args.wheel_feedback):
        ap.error("--manual-test requires a separate balancing run")
    if args.wheel_feedback and (args.read or args.wheel_test):
        ap.error("--wheel-feedback requires balancing mode")
    try:
        asyncio.run(main(args))
    except KeyboardInterrupt:
        pass
