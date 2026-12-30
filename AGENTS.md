# AGENTS.md — Repository Architecture & Engineering Specifications

This document records the established architectural patterns, hardware configurations, control models, and code standards for the QuickStart FTC repository. It serves as persistent context for all future AI agents and developers working on this codebase.

**CRITICAL RULE FOR ALL AGENTS & DEVELOPERS:** You MUST always keep this document up-to-date with any new architectural, hardware, or control logic changes. All updates must be concise and brief, maintaining the document's structure as a high-level reference rather than a verbose changelog.

---

## 1. Project Overview & Control Architecture

### Target Environment & Core Dependencies
- **FTC SDK Version**: `12.0.0`
- **Android Gradle Plugin (AGP)**: `8.13.2` (Java 8 compatibility, `minSdkVersion 24`, `compileSdk 34`)
- **Pedro Pathing Stack**:
  - `com.pedropathing:revhub:3.0.1` (RevHub Drivetrains & Localizers)
  - `com.pedropathing:tuning:1.0.1` (Autotuning Procedures)

### Control Model & Execution Architecture
1. **Localization & Path Following**:
   - Driven by Pedro Pathing's `Follower` class using `OctoQuadLocalizer` (OctoQuad hardware encoder interface).
   - All spatial calculations operate in **inches** for position $(X, Y)$ and **radians** internally for heading ($\theta$), with telemetry formatted in **degrees** ($^\circ$).
2. **TeleOp Control Architecture**:
   - **Field-Centric Driving**: Driver stick inputs are rotated into the field frame using `ManualDrive.fieldCentric(...)` based on `follower.pose().heading()`.
   - **Absolute Pointing Steering System**: The right stick controls the target robot heading based on the vector angle it is pointed at (`Math.atan2(-rx, ry)`). Direct Up = 0°, Right = 90°, Down = 180°, Left = 270° (-90°), matching all 360° vector directions continuously with field-aligned X component inversion. High derivative damping (`ABSOLUTE_HEADING_D = 0.08`, `ABSOLUTE_HEADING_P = 0.45`, `MAX_ABSOLUTE_TURN_POWER = 0.50`) ensures smooth, non-oscillating rotation that settles on target with zero overshoot. Releasing the stick holds the last pointed heading via the damped PD controller.
   - **Stationary Position & Heading Lock (Defense Resistance)**: When the driver is not steering (`|left_stick_y| <= 0.05`, `|left_stick_x| <= 0.05`, right stick magnitude `< 0.20`), a 350ms settling window (`SETTLING_DELAY_SEC = 0.35`) allows heavy rotational and translational momentum to coast down naturally before engaging `follower.hold(targetPositionPose)` to hold both position $(X, Y)$ and heading ($\theta$) against defense/pushing.
   - **Subsystem Encapsulation & State Machine**: Non-drivetrain mechanism hardware is encapsulated in `BallMechanism.java`, governed by an internal state machine (`IDLE`, `INTAKE`, `OUTTAKE`, `SHOOTING`).
   - **Intake Toggle State**: `X` button toggles `INTAKE` mode ON and OFF. Driving the robot does not affect intake state. Outtaking (`L1`) or Shooting (`R1`) interrupts and turns off intake mode.
   - **Voltage-Compensated PIDF Flywheel Control**: Dual-motor flywheel velocity is monitored via primary encoder feedback (`shooter.getVelocity()`) in `RUN_WITHOUT_ENCODER` mode to avoid REV Control Hub firmware PID conflicts. Raw RPM is smoothed using an exponential low-pass filter ($\alpha = 0.35$) for low-latency feedback (~12ms) and calculated using real delta-time ($\Delta t$) updates (`updateShooterSpeed()`). Feedforward power scales dynamically with battery voltage ($\text{Power}_{FF} = [\text{TargetRPM} \times F_{\text{coeff}}] \times [\text{BATTERY\_NOMINAL\_VOLTAGE} / V_{\text{battery}}]$), while Proportional ($P = 0.00015$), Active Anti-Windup Integral ($I = 0.00025$, clamped to 45% power adjustment across an 800 RPM error window), and Derivative-on-Measurement ($D = 0.000085$, $- \frac{d\text{RPM}}{dt} \times D$) actively drive steady-state RPM error directly to zero and instantly boost power during recovery drops.
   - **Modular Auto-Aiming System**: Separated into two distinct subsystems depending on the robot's hardware configuration:
     - **`StaticAutoAim.java`**: Drivetrain-based auto-aiming for static shooter configurations (e.g. `Johnbot`), using Delaunay Triangulation mesh interpolation from `auto_aim_config.json` for heading and target RPM.
     - **`TurretAutoAim.java`**: Dedicated geometric target calculation for turret configurations (e.g. `Tuffbot`), continuously computing relative angles to field hive cells and calculating target shooter RPM based on turret-to-target distance using piecewise linear interpolation loaded from `turret_auto_aim_config.json` while respecting physical rotation limits (`-85.0°` to `177.0°`).
   - **Turret Auto-Calibration & Automatic Aiming**: `TurretAiming.java` automatically triggers hardware switch calibration upon initialization (`startCalibration()`). In `Tuffbot` mode, TeleOp and Test OpModes auto-aim the turret continuously without requiring the driver to hold an auto-aim button or lock drivetrain heading. When out of the auto-aim zone or at physical rotation limits, the turret holds its last targeted angle while the RGB indicator light turns Red to alert the operator.
   - **Shooter Speed Adjustment**: `adjustShooterRpm(±50.0)` dynamically tunes target RPM (target shooting RPM when shooting, or target idle RPM when idle). Default shooting target is `4250.0` RPM.
   - **Staged Feed Shooting & Delayed Intake Sequence**: When shooting (`R1`), the flywheel ramps to target speed. Once the RPM physically hits the target at least once (within 15 RPM) and is within the **80 RPM** tolerance window (`SHOOTER_RPM_TOLERANCE = 80.0`) or a dynamic recovery timeout expires:
     1. The stopper servo OPENS ($0.5$).
     2. A **First-Ball Pre-Load** ensures the motor power does not drop below 90% of the required feedforward power before the first ball impacts, preventing PID starvation on overshoot.
     3. The feeder CRServo starts feeding immediately at a constant `-0.85` power (loaded via JSON). This 85% speed forces a `~0.30s` interval between shots, giving the dual-motor flywheel exactly enough time to recover kinetic energy.
     4. The transfer intake motor starts after delay (`SHOOTER_TRANSFER_DELAY_SEC = 0.35`s) before turning on to allow the feeder to decompress the initial stack.
     5. **Dynamic Transfer Power & Burst-Interval PID**: The transfer motor power dynamically ramps during the burst (`60%` for balls 1 & 2, `80%` for ball 3, and `100%` for ball 4) to eliminate queue lag on the final ball. Between bursts, a PID loop (`FeedTuning`) analyzes the average shot interval and micro-adjusts the base transfer power to perfectly match a `0.35s` target cadence, saving the tuned values to `/sdcard/FIRST/feed_tuning.json`.
   - **Burst Statistics Tracker**: Captures and logs the exact RPM at impact, the RPM drop, motor power at impact, and shot interval for up to 10 balls during a burst, printing a clean summary to Telemetry on release.
   - **Force-Feed Override**: Holding **Right Bumper (`R1`) + B Button** activates force-feed override (`setForceFeedOverride(true)`), forcing the stopper to open and feeder/transfer to run continuously regardless of current flywheel RPM.
   - **Adaptive PID & Persistence**: The system continuously tracks inter-shot recovery times and RPM drop magnitude using strict derivative and timing checks to filter out noise. If a drop is too deep, the `D` gain increases automatically. If recovery is fast, `P` gain increases to tighten the loop, but relaxes if overshoot occurs. These dynamic `P`, `I`, `D`, and `FF` values are persisted to `/sdcard/FIRST/shooter_tuning.txt` and reloaded on startup. The default P (`0.00035`) and D (`0.00028`) gains are tuned aggressively for near-instant dual-motor recovery.
   - **Asynchronous CSV Logging & Live Gamepad 2 Tuning**: When `ENABLE_ADAPTIVE_TUNING = true`, `ShooterLogger.java` pushes loop telemetry (RPM, power, voltage, state, PIDF values) to a thread-safe `ArrayBlockingQueue` and writes to `/sdcard/FIRST/shooter_logs/` via a background thread (0ms main loop overhead). Operators can tune PIDF gains live on Gamepad 2 (`X` for P, `Y` for I, `A` for D, `B` for FF, and D-Pad Up/Down to adjust values).
   - **Position Preservation & Handoff**: `OpModeStorage.autonomousEndPose` and `SpectrixTeleOp.startingPose` preserve the robot's field pose seamlessly between Autonomous and TeleOp.
3. **Autonomous Architecture**:
   - Standard Sequential `LinearOpMode` implementations (`SpectrixAutoPositionA`, `SpectrixAutoPositionB`, `SpectrixAutoPositionC`, `TwoTipAuto`, `SpectrixAutoTest`).
   - Capped path speeds prevent overshooting during automated positioning and intaking traversals.
   - All Autonomous routines store the final end pose to `OpModeStorage.autonomousEndPose` and `SpectrixTeleOp.startingPose` for seamless Autonomous-to-TeleOp handoff.

---

## 2. Hardware Configuration & Mappings

### Drivetrain Configuration
- **Drive Type**: 4-wheel Mecanum Drivetrain
- **Hardware Map Names**:
  - `frontLeft` — Motor (Direction: `REVERSE`)
  - `frontRight` — Motor (Direction: `FORWARD`)
  - `backLeft` — Motor (Direction: `REVERSE`)
  - `backRight` — Motor (Direction: `FORWARD`)
- **Zero-Power Behavior**: Automatically handled by `Mecanum` drivetrain class (`FLOAT` during manual drive, `BRAKE` when stopped/holding).

### Localizer Configuration (OctoQuad)
- **Hardware Map Name**: `octoquad`
- **Driver**: `OctoQuadLocalizer` via Digital Chicken Labs OctoQuad hardware interface
- **Encoder Ports**:
  - `xPodPort`: `0`
  - `yPodPort`: `1`
- **Pod Offsets & Scalar**:
  - `ticksPerUnit`: `505.316944406` ticks/inch
  - `xPodOffset`: `6.181102362204725` inches
  - `yPodOffset`: `1.5748031496062993` inches
  - `headingScalar`: `1.0095375423565784`
  - `offsetUnits` & `globalDistanceUnit`: `DistanceUnit.INCH`

### Mechanism Hardware Mappings (`BallMechanism`)
- **Flower Release Servos**:
  - `barLeft` — Servo (Hardware map name: `"barLeft"`, neutral: `0.5`, Up offset: `+0.5`, Down offset: `-0.41`)
  - `barRight` — Servo (Hardware map name: `"barRight"`, neutral: `0.5`, Up offset: `+0.5`, Down offset: `-0.41`, right arm trim: `-0.022`)
- **Stopper Servo**:
  - `stopper` — Servo (Hardware map name: `"stopper"`, open: `0.5`, closed: `0.3` by default; opens automatically during `SHOOTING` when flywheel is at speed or override is active)
- **Feeder, Transfer & Shooter**:
  - `feeder` — Continuous Rotation Servo (Hardware map name: `"feeder"`, shoot power: `-1.0`, hold: `0.0`)
  - `transfer` — Motor (Hardware map name: `"transfer"`, intake power: `0.7`, shooting power: `1.0`, outtake: `-0.6`, zero power behavior: `BRAKE`)
- **Shooter Flywheel**:
  - `shooter` — `DcMotorEx` with encoder feedback (Hardware map name: `"shooter"`, max physical RPM at 12V: `5200.0` RPM for dual motors, idle speed: `3000.0` RPM, target shooting speed: `4250.0` RPM, zero power behavior: `FLOAT`)
  - `shooter2` — `DcMotorEx` dual motor on Expansion Hub 2 port 1 (Hardware map name: `"shooter2"`, Direction: `Constants.Motors.SHOOTER2_DIRECTION` — `FORWARD` for Tuffbot, `REVERSE` for Johnbot, zero power behavior: `FLOAT` for coasting without braking)
- **RGB Indicator Light (`RgbLight`)**:
  - `light` — Servo (Hardware map name: `"light"`, PWM range: `500` to `2500`µs). Controlled via `RgbLight.java` class. Default color is Purple (`0.700` / `1900`µs). For static shooter (Johnbot), changes to Cyan (`0.550` / `1600`µs) ONLY when inside the Auto Aim zone, Purple otherwise. For turret (Tuffbot), default is Purple, Cyan when shooting, and Red (`0.800` / `2100`µs) when in the Y aim zone but turret cannot aim due to physical rotation limits. In Autonomous, light is Cyan while shooting regardless of position, Purple otherwise. Cycles Purple and Cyan at 0.5s intervals upon completion of Autonomous OpModes.

---

## 3. Code Standards & Architecture Guidelines

### Subsystem Design Rules
- **Single Source of Truth (No Duplication)**: Hardware-specific configurations (like `Tuffbot` vs `Johnbot`) MUST NOT duplicate OpModes or Mechanism classes. Instead, unified classes like `BallMechanism` and `SpectrixTeleOp` must dynamically check the active configuration (via `RobotConfigFileManager`) and conditionally instantiate unique hardware (like Tuffbot's turret) or adjust controls.
- **Centralized Constants**: All hardware map names, servo positions, motor power levels, and RPM targets MUST be defined in `Constants.java` (`Constants.Servos`, `Constants.Motors`, `Constants.ShooterTuning`).
- **Encapsulation**: Non-drivetrain hardware MUST be encapsulated inside dedicated subsystem classes (e.g., `BallMechanism.java`).
- **Initialization**: Drive and localizers must be instantiated via `Constants.create(hardwareMap)`. Subsystem classes must accept `HardwareMap` in their constructor.
- **Mandatory Subsystem Updates**: Subsystem state machines and velocity loops (`ballMechanism.update()`) MUST be called once per loop iteration in `loop()`.
- **Telemetry Layout Order Standards**:
  - `build`: Always first line (`BuildConfig.BUILD_TIME`).
  - `position`: `X: %.2f in, Y: %.2f in, H: %.2f°`.
  - `shooterRPM`: Prominent top parameter `%.0f / %.0f RPM [Offset: %+.0f RPM] (Pwr: %.2f)`. Shows active target RPM (combining Auto Aim interpolated RPM + manual driver offset).
  - `state`: Prominent top parameter `Mech: %s%s | AutoDrive: %s`.

### Loop Safety & Non-Blocking Rules
- **Strict Non-Blocking TeleOp**: `loop()` MUST be non-blocking. Never call `Thread.sleep()` or blocking `while` loops inside TeleOp.
- **Mandatory `follower.update()`**: `follower.update()` MUST be called once per loop iteration in all OpModes to maintain localizer tracking and motor control outputs.

### TeleOp Control Scheme & Button Mapping Standard
| Input / Gesture                                          | Function / Behavior |
|:---------------------------------------------------------| :--- |
| **Left Stick Y/X**                                       | Field-centric Translational Drive (Forward/Backward, Strafe Left/Right) |
| **Right Stick Vector (X/Y)**                             | **Absolute Pointing Steering**: Robot heading matches the exact 360° angle pointed at by the right stick (Up = 0°, Right = 90°, Down = 180°, Left = 270°); holds last pointed heading on release. |
| **Left Trigger (`L2`)**                                  | Analog Slow Driving Speed (scales max speed down to `slowModeMultiplier`) |
| **Left Trigger (`L2`) + D-Pad Up / Down**                | Adjusts `slowModeMultiplier` in steps of `0.1` (clamped between `0.1` and `1.0`) |
| **Left Trigger (`L2`) + D-Pad Left / Right**             | Adjusts target shooter RPM down/up in steps of `50` RPM (modifies shooting RPM when shooting, or idle RPM when idle) |
| **Y Button (without D-Pad)**                             | BallMechanism: Toggles flower release bar Up (`barUp()`, offset `+0.5`) or Down (`barDown()`, offset `-0.41`, right arm trim `-0.022`) |
| **X Button (without D-Pad)**                             | BallMechanism: **Toggles** `INTAKE` mode (Forward / $70\%$) ON <-> OFF |
| **Left Bumper (`L1`) + X Button**                        | BallMechanism: **Toggles** `INTAKE_REVERSE` mode (Reverse / $-60\%$) ON <-> OFF, or reverses direction if already intaking forward |
| **Left Bumper (`L1`) (without X or D-Pad)**              | BallMechanism: State transition to `OUTTAKE` (`transfer` motor backwards $60\%$ / `-0.6`); turns intake OFF when released |
| **Right Bumper (`R1`) (without D-Pad or B)**             | BallMechanism: State transition to `SHOOTING` (shooter @ 4250 RPM target, stopper OPEN $0.5$ & feeder $-0.6$ when at speed, transfer motor continuous $100\%$ after transfer delay); turns intake OFF when released |
| **Right Bumper (`R1`) + B Button**                        | **Force-Feed Override**: Forces stopper to open and feeder/transfer to run continuously regardless of flywheel RPM |
| **D-Pad Up / Down / Left / Right (alone)**               | **Directional Driving**: Drives straight in field-centric direction Forward (Up), Backward (Down), Strafe Left (Left), or Strafe Right (Right) while maintaining heading lock. |
| **Y + D-Pad Up / Down / Left / Right**                   | Saves current robot pose and heading to Slot 1 (Up), Slot 2 (Down), Slot 3 (Left), or Slot 4 (Right) |
| **A + D-Pad Up / Down / Left / Right**                   | Recalls and drives autonomously to user-saved pose Slot 1 (Up), Slot 2 (Down), Slot 3 (Left), or Slot 4 (Right) |
| **Right Bumper (`R1`) + D-Pad Up / Down / Left / Right** | Recalls pre-coded preset positions: Parking Blue (Up: 26.68, -49.84, 90°), Parking Red (Down: 99.27, 74.51, 270°), Shooting Area Left (Left: 17.21, 10.67, 360°), Shooting Area Right (Right: 113.19, 9.84, 180°) |
| **Gamepad 2 (Operator) X / Y / A / B**                   | Selects dynamic PIDF tuning parameter: `X` = P gain, `Y` = I gain, `A` = D gain, `B` = Feedforward (FF) gain |
| **Gamepad 2 (Operator) D-Pad Up / Down**                 | Increments or decrements the selected dynamic PIDF tuning parameter live |
| **Left Bumper + Right Bumper + X**                       | Recalibrates robot position to origin `(0, 0, 0°)` |
| **B Button (when auto-driving)**                         | Aborts automated return-to-position drive |

---

## 4. Canonical Reference Examples

The following files represent the **golden reference implementations** for this repository:

1. **TeleOp Implementation**:
   - [SpectrixTeleOp.java](file:///C:/Users/spectrix/StudioProjects/PedroPathingQuickstart/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/SpectrixTeleOp.java) — Golden reference for Field-Centric TeleOp, Position & Heading Lock, Analog Slow Mode, Position Save/Return, Live Gamepad 2 PIDF Tuning, Force-Feed Override, and Subsystem integration.
   - [PanicModeTeleOp.java](file:///C:/Users/spectrix/StudioProjects/PedroPathingQuickstart/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PanicModeTeleOp.java) — Minimal, emergency fallback TeleOp. Strips out all automation, heading locks, and field-centric math in favor of raw robot-centric translation and manual spinning.

2. **Mechanism Subsystem & Light Controller Implementation**:
   - [BallMechanism.java](file:///C:/Users/spectrix/StudioProjects/PedroPathingQuickstart/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/BallMechanism.java) — Golden reference for non-drivetrain mechanism encapsulation (`barLeft`, `barRight`, `stopper`, `feeder`, `transfer`, `shooter`, `shooter2`, `rgbLight`), voltage-compensated PIDF flywheel control, transfer delay config, and force-feed override logic.
   - [RgbLight.java](file:///C:/Users/spectrix/StudioProjects/PedroPathingQuickstart/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/RgbLight.java) — Standalone driver class for goBILDA RGB indicator light PWM control.

3. **Asynchronous Data Logger**:
   - [ShooterLogger.java](file:///C:/Users/spectrix/StudioProjects/PedroPathingQuickstart/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ShooterLogger.java) — Golden reference for low-overhead, non-blocking asynchronous CSV logging using a thread-safe `ArrayBlockingQueue` and background writer thread.

4. **Standard Autonomous Implementation**:
   - [SpectrixAutoPositionA.java](file:///C:/Users/spectrix/StudioProjects/PedroPathingQuickstart/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/SpectrixAutoPositionA.java) — Autonomous OpMode for Position A starting location.
   - [SpectrixAutoPositionB.java](file:///C:/Users/spectrix/StudioProjects/PedroPathingQuickstart/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/SpectrixAutoPositionB.java) — Autonomous OpMode for Position B starting location.
   - [SpectrixAutoPositionC.java](file:///C:/Users/spectrix/StudioProjects/PedroPathingQuickstart/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/SpectrixAutoPositionC.java) — Autonomous OpMode for Position C starting location.
   - [TwoTipAuto.java](file:///C:/Users/spectrix/StudioProjects/PedroPathingQuickstart/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/TwoTipAuto.java) — Autonomous OpMode `2tipAuto` with +2.91 Y-offset adjustment.
   - [SpectrixAutoTest.java](file:///C:/Users/spectrix/StudioProjects/PedroPathingQuickstart/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/SpectrixAutoTest.java) — Golden reference for sample procedural execution with Pedro Pathing.

5. **Servo Calibration Implementation**:
   - [BarCalibTeleOp.java](file:///C:/Users/spectrix/StudioProjects/PedroPathingQuickstart/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/BarCalibTeleOp.java) — Golden reference for tuning and calibrating the stopper servo.
   - [FlowerBarCalibTeleOp.java](file:///C:/Users/spectrix/StudioProjects/PedroPathingQuickstart/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/FlowerBarCalibTeleOp.java) — Golden reference for tuning and calibrating flower release bar servos (`barLeft`, `barRight`).

6. **Hardware & Localizer Configuration**:
   - [Constants.java](file:///C:/Users/spectrix/StudioProjects/PedroPathingQuickstart/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Constants.java) — Golden reference for Mecanum drivetrain, OctoQuad localizer, Foresight algorithm settings, dynamic `ShooterTuning` constants, and mechanism parameters.

---

## 5. External Reference Code (`examples/` Directory)

- **Purpose**: The `examples/` folder in the repository root (e.g. `examples/MOEBo-Sapiens-Decode/`) contains sample code from other teams for conceptual inspiration.
- **Usage Rule for Agents & Developers**: Use these files for **high-level architectural ideas and logic ONLY** (e.g., state machine transitions, sensor rumble feedback). **DO NOT copy code directly** from `examples/`, as it may use older API packages or non-standard conventions. Always adapt concepts to match the active Pedro Pathing 1.1.1 architecture, `BallMechanism` state machine, and code standards defined in this document.
