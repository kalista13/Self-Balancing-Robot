# BalanceBot - Project Status

Last updated: December 4, 2026
Course: CMPUT 312
Project: Two-Wheeled Self-Balancing Robot

## 1. Current Progress

- [x] Hardware assembly
- [x] Raspberry Pi and SSH setup
- [x] IMU and encoder verification
- [x] Motor testing
- [x] Physical stationary self-balancing
- [x] Recovery from gentle disturbances
- [x] Wireless GUI communication
- [x] Forward and backward movement
- [x] Left and right turning
- [x] Physical manual control testing
- [x] Physical visual servoing (target approach demonstrated)
- [x] Unified startup launcher
- [x] Automatic laptop IP detection
- [x] GUI shutdown and indefinite balancing
- [ ] GUI appearance improvements
- [ ] Self-righting (stretch goal)
- [ ] Final performance evaluation
- [ ] Demonstration videos and final documentation

## 2. Hardware

- Raspberry Pi 4
- mjbots pi3hat r4.5 with integrated IMU
- Two moteus r4.11 motor controllers
- Two mj5208 motors with encoders
- 115 mm PLA wheels
- 36 V battery
- Tennis balls acting as protective bumpers
- Logitech C270 USB webcam for physical visual servoing

The Raspberry Pi side is considered the front of the robot.

## 3. Important Files

- robot_io.py: Hardware interface, PD balancing controller,
  wheel feedback, movement control and safety conditions.
- control_panel.py: Tkinter GUI for manual and visual control.
- target_detector.py: Existing camera-based target detection.
- robot.json: Hardware configuration and IMU calibration.
- bbsim.py: MuJoCo simulation.
- ROBOT.md: Original hardware documentation from Justin.
- model/: Simulation model and mechanical parameters.

## 4. Running the Physical Robot

Connect the laptop to the BalanceBot Wi-Fi network.

SSH into the Raspberry Pi:

    ssh c312@192.168.4.1

Navigate to the team's project directory:

    cd ~/Self-Balancing-Robot

Do not modify Justin's original project directories on the Pi.

### Unified Startup (Recommended)

Connect the laptop to BalanceBot Wi-Fi and run:

    python run_physical.py

This launches the GUI, connects through SSH, starts the
webcam stream and starts the balancing controller.

The laptop IP is automatically obtained from SSH_CLIENT.

For camera-only testing without motors:

    python run_physical.py --preview

The unified launcher now runs the controller indefinitely
using --duration inf.

Enter passwords when prompted.
Hold the robot upright until "Controller ready" appears.

STOP stops commanded movement while maintaining balance.
SHUT DOWN MOTORS terminates the balancing controller.
Closing the GUI requests motor shutdown.
Ctrl+C in the terminal terminates the session.

Support the robot before shutting down its motors.
Confirm "motors off" before handling the robot.

Windows operation has been physically tested.
macOS compatibility changes are implemented but not tested.

### Stationary Balancing

Run on the Raspberry Pi:

    sudo python3 robot_io.py --wheel-feedback --torque-limit 0.3 --duration 60

Hold the robot upright until "Controller ready" appears.

### Wireless Manual Control

On the laptop, navigate to the cloned repository and run:

    python control_panel.py --physical

On the Raspberry Pi, run:

    sudo python3 robot_io.py --control-host 192.168.4.44 --control-port 5005 --torque-limit 0.3 --duration 60

The control-host argument must match the laptop's IP address
on the BalanceBot network. It may change between laptops.

To find the connected laptop's IP address from SSH:

    echo "$SSH_CLIENT"

Hold the robot upright until "Controller ready" appears.

Press and hold a directional GUI button to move.
Release the button to stop commanded movement.

STOP stops commanded movement while maintaining balance.
Ctrl+C in the SSH terminal stops the controller and motors.

### Simulation

Run on the laptop:

    python control_panel.py

The original simulation mode is retained but has not been
regression-tested after the physical control modifications.

## 5. Controller Implementation

The controller uses PD control with complementary-filter
pitch estimation from the IMU.

Wheel position and velocity feedback are used to reduce
drift and enable controlled movement.

Differential wheel torque is used for turning.

The physical controller runs at a nominal 200 Hz.
The laptop sends movement references over UDP.
All balancing calculations happen independently on the Pi.

Motor torque is dynamically calculated rather than fixed.
Balance takes priority over steering when torque is limited.

## 6. Current Tested Parameters

Parameter                         Value
--------------------------------- ----------------
Balancing Kp                      3.0
Balancing Kd                      0.1
Complementary filter coefficient  0.98
Position feedback gain            0.4
Velocity feedback gain            0.6
Live linear speed multiplier      0.50
Manual linear target speed        0.08 m/s
Live yaw rate multiplier          0.60
Manual yaw rate target            0.33 rad/s
Physical steering gain            0.267
Physical steering torque cap      0.10 Nm
Motor torque limit used in tests  0.30 Nm per motor
Tilt safety cutoff                40 degrees
Communication timeout             0.30 seconds
Connection-loss shutdown          1.00 second
Physical launcher duration        Indefinite
Camera frame freshness limit      0.25 seconds
Motor watchdog timeout            0.10 seconds

The startup procedure requires approximately upright
orientation, low angular velocity and low wheel velocity
for 50 consecutive samples before activating balancing.

## 7. Physical Testing Results

### Stationary Balancing

Passed repeated stationary balancing tests.
Wheel feedback substantially improved position stability.
The startup stability check improved successful starts.

### Disturbance Recovery

The robot can recover from gentle external pushes.
Recovery from larger disturbances has not been established.

### Forward and Backward Movement

Both directions work using the wireless GUI.
Initial target speed of 0.04 m/s was too slow.
Increasing to 0.064 m/s improved responsiveness.
Current target speed of 0.08 m/s passed manual tests.

Occasional wobbling is observed during movement,
but no falls were observed in the final manual tests.

If stability becomes an issue, reduce the live linear
speed multiplier from 0.50 to 0.45.

This reduces manual target speed from 8.0 to 7.2 cm/s
(a 10 percent reduction).

Only change the multiplier in the live physical control
block, not the separate automated movement test.

### Left and Right Turning

Initial steering torque was insufficient for sustained turning.

Increasing the physical steering gain from 0.07 to 0.20
substantially improved turning.

The final gain of 0.267 and steering cap of 0.10 Nm
allowed sustained turning in both directions.

A complete rotation was demonstrated.
Precise angular positioning and circular trajectories
have not been implemented.

### Wireless Communication

All directional commands, stop, release and telemetry
were verified without motor activation before testing
the physical robot.

The physical GUI and robot controller subsequently passed
manual movement tests.

The communication timeout returns movement targets to zero
if commands stop arriving.

### Physical Visual Servoing

- Logitech C270 webcam connected to the Raspberry Pi.
- FFmpeg streams MJPEG video at 640x480 and 15 FPS.
- Target detection runs on the laptop using OpenCV.
- Existing green target detection is reused.
- Physical desired target width increased from 25% to 75%.
- Maximum physical tracking speed is 0.08 m/s.
- Maximum physical tracking yaw rate is 0.33 rad/s.
- Autonomous approach towards a green target demonstrated.
- Stationary balancing, manual movement and visual tracking
  verified with the automatic IP launcher.
- Detailed turning, reverse tracking and target-loss tests
  remain to be completed.

### Shutdown and Safety Conditions

- Dedicated SHUT DOWN MOTORS button in both physical GUI modes.
- STOP continues balancing but stops commanded movement.
- GUI shutdown command exits the control loop and calls
  the existing motor stop procedure.
- Closing the physical GUI requests motor shutdown.
- Ctrl+C provides terminal-based termination.
- Missing commands for 0.30 seconds return movement
  references to zero.
- Missing commands for 1 second terminate the physical
  live balancing controller.
- Tilt exceeding 40 degrees triggers motor shutdown.
- Motor faults and communication errors terminate control.
- Motor watchdog timeout remains 0.10 seconds.
- Motor torque limit remains 0.30 Nm per motor.
- Missing visual targets return movement targets to zero.
- Stale camera frames disarm physical visual tracking.
- Unified launcher duration changed from 60 seconds to inf.

GUI motor shutdown and indefinite operation were
successfully tested on the physical robot.
Detailed fault-condition testing remains part of evaluation.

## 8. Known Limitations

- Occasional wobbling during movement.
- Turning is functional but not geometrically precise.
- Bare PLA wheels may provide limited traction.
- Automated physical movement sequence is untested.
- Simulation compatibility has not been regression-tested.
- Physical visual target approach works, but full tracking
  evaluation is pending.
- Indefinite operation is implemented, but extended
  balancing duration and fault conditions still require evaluation.
- macOS launcher compatibility has not been tested.
- Quantitative performance measurements are still pending.
- GUI connection currently assumes the Pi IP is 192.168.4.1.
- The control-port help description still mentions simulation.

## 9. Remaining Work

### Physical Visual Servoing

Physical target detection and autonomous approach work.
Complete directional alignment, reverse tracking and
target-loss verification.

### GUI and Startup Improvements

GUI shutdown and indefinite balancing are implemented.
Improve GUI appearance without adding dependencies.
Complete safety-condition evaluation.
Verify compatibility with macOS.

Preserve the working balancing and manual control behaviour.

### Self-Righting (Stretch Goal)

Attempt recovery from the fallen position supported
by a tennis-ball bumper.

This is different from gentle disturbance recovery.

The original hardware documentation reports an unsuccessful
self-righting attempt due to wheel speed limitations.

Experiment in simulation first. Keep experimental
self-righting separate from the working controller.
Do not remove safety limits simply to enable recovery.

This goal is optional and should not delay core objectives.

### Final Evaluation

Collect measurements of balancing duration, tilt stability,
disturbance recovery, movement response and visual tracking.

Record demonstration videos after implementation is complete.

## 10. GitHub Milestones

Team repository:
https://github.com/kalista13/Self-Balancing-Robot

Original TA repository (do not modify):
https://github.com/JustinValentine/balancebot312sim

87297a0 - Enable stable stationary balancing on physical robot

dde1a18 - Implement wireless manual control for physical balancing robot

d052c1a - Implement physical visual servoing and unified robot launcher

ef231bb - Improve launcher portability and document physical visual servoing

These milestones were tested on the physical robot and
successfully pushed to the team's main branch.

## 11. Development Workflow

- Preserve a backup before experimental controller changes.
- Make small, isolated changes and test them individually.
- Run Python syntax checks before hardware testing.
- Keep the floor clear and Ctrl+C ready.
- Retain the existing torque limits and safety mechanisms.
- Switch off motor power before leaving the robot unattended.
- Fetch GitHub changes before committing.
- Review the diff to avoid overwriting teammate changes.
- Never force push.
- Do not commit temporary backup files.
- Update this document after each major milestone.

## 12. Context for Future AI Assistance

Read this document, robot_io.py, control_panel.py,
target_detector.py and ROBOT.md before suggesting changes.

Continue from the current milestone instead of rebuilding
the existing controller.

Provide simple, step-by-step, copy-paste-ready commands.
Keep the code straightforward and appropriate for
an undergraduate robotics project.

Do not directly modify, commit or push to GitHub on behalf
of the team. Provide commands for the developer to execute.

Do not modify Justin's original Raspberry Pi files.
Work only in the team's dedicated project directory.

Current next milestone: GUI appearance improvements and final functionality verification.
