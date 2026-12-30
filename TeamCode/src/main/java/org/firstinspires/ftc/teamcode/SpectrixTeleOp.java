package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.utils.Angle;
import com.pedropathing.controllers.PIDController;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Locale;

@TeleOp(name="0 - Main TeleOp", group="TeleOp")
public class SpectrixTeleOp extends OpMode {
    private Follower follower;
    private BallMechanism ballMechanism;

    protected boolean driveEnabled = true;

    public static Pose startingPose; // See ExampleAuto to understand how to use this
    private boolean automatedDrive;
    private double automatedStartTime = 0.0;
    private double slowModeMultiplier = 0.5;

    // 4 Distinct Saved Pose Slots (Up = Slot 1, Down = Slot 2, Left = Slot 3, Right = Slot 4)
    private Pose savedPoseUp = Pose.zero();
    private Pose savedPoseDown = Pose.zero();
    private Pose savedPoseLeft = Pose.zero();
    private Pose savedPoseRight = Pose.zero();

    // 4 Pre-Coded Preset Positions (Recalled via Right Bumper + D-Pad Arrow)
    private static final Pose PRESET_PARKING_BLUE = new Pose(26.68, -49.84, Math.toRadians(90.0));
    private static final Pose PRESET_PARKING_RED = new Pose(99.27, 74.51, Math.toRadians(270.0));
    private static final Pose PRESET_SHOOTING_AREA_LEFT = new Pose(17.21, 10.67, Math.toRadians(360.0));
    private static final Pose PRESET_SHOOTING_AREA_RIGHT = new Pose(113.19, 9.84, Math.toRadians(180.0));

    private Pose activeTargetPose = Pose.zero();
    private String activeTargetName = "";

    // Absolute Pointing Rotation Gains (Smooth, non-oscillating rotation)
    private static final double ABSOLUTE_HEADING_P = 0.45;       // Smooth proportional gain for angle pointing
    private static final double ABSOLUTE_HEADING_D = 0.08;       // High derivative damping to eliminate overshoot
    private static final double MAX_ABSOLUTE_TURN_POWER = 0.50;  // Cap turning power at 50% for stable rotation

    // Heading & Position Lock Controller (Defense Resistance)
    private double targetHeading = 0.0;
    private boolean isHeadingLocked = false;
    private static final double STICK_THRESHOLD = 0.05;
    private static final double POINTING_THRESHOLD = 0.20;       // Right stick activation threshold
    private static final double HEADING_P = 0.30;                // Smooth proportional gain for heading hold
    private static final double HEADING_D = 0.04;                // Damping for higher rotational inertia
    private static final double HEADING_DEADBAND = Math.toRadians(1.5); // 1.5 degree deadband
    private static final double MAX_CORRECTION_POWER = 0.20;            // Cap correction power at 20% max

    private PIDController absoluteHeadingPID;
    private PIDController headingPID;

    // Target Arrival Tolerance for Automated Return Drive
    private static final double DISTANCE_TOLERANCE_INCHES = 2.0;
    private static final double HEADING_TOLERANCE_RAD = Math.toRadians(3.0); // 3 degrees
    private static final double LINEAR_VEL_TOLERANCE_IPS = 1.0;            // 1 inch/sec
    private static final double ANGULAR_VEL_TOLERANCE_RAD = Math.toRadians(5.0); // 5 deg/sec

    private boolean previousB = false;
    private boolean previousX = false;
    private boolean previousY = false;
    private boolean previousDpadUp = false;
    private boolean previousDpadDown = false;
    private boolean previousDpadLeft = false;
    private boolean previousDpadRight = false;

    // Voltage Sensing & Sampling
    private VoltageSensor voltageSensor;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double currentVoltage = 12.5;

    @Override
    public void init() {
        Constants.resetConfig();
        follower = Constants.create(hardwareMap);
        follower.setPose((startingPose == null) ? Pose.zero() : startingPose);
        follower.update();

        // Load Auto Aim calibration JSON from APK assets or SD Card (for Static/Johnbot and Turret)
        StaticAutoAim.load(hardwareMap.appContext);
        TurretAutoAim.load(hardwareMap.appContext);

        // Initialize Ball Mechanism Subsystem
        ballMechanism = new BallMechanism(hardwareMap);

        try {
            if (!hardwareMap.voltageSensor.entrySet().isEmpty()) {
                voltageSensor = hardwareMap.voltageSensor.iterator().next();
                currentVoltage = voltageSensor.getVoltage();
            }
        } catch (Exception ignored) {
        }
        voltageTimer.reset();

        savedPoseUp = Pose.zero();
        savedPoseDown = Pose.zero();
        savedPoseLeft = Pose.zero();
        savedPoseRight = Pose.zero();
        activeTargetPose = Pose.zero();
        activeTargetName = "";
        targetHeading = follower.pose().heading();
        isHeadingLocked = false;

        absoluteHeadingPID = new PIDController(ABSOLUTE_HEADING_P, 0.0, ABSOLUTE_HEADING_D);
        headingPID = new PIDController(HEADING_P, 0.0, HEADING_D);
    }

    @Override
    public void start() {
        // Mode will be handled in loop() via follower.manual(...) or follower.hold(...)
        targetHeading = follower.pose().heading();
    }

    @Override
    public void loop() {
        // Call this once per loop
        follower.update();

        // Sample battery voltage every 100ms
        if (voltageTimer.seconds() >= 0.1) {
            if (voltageSensor != null) {
                currentVoltage = voltageSensor.getVoltage();
            }
            voltageTimer.reset();
        }
        ballMechanism.setBatteryVoltage(currentVoltage);

        boolean dpadUpPressed = gamepad1.dpad_up && !previousDpadUp;
        boolean dpadDownPressed = gamepad1.dpad_down && !previousDpadDown;
        boolean dpadLeftPressed = gamepad1.dpad_left && !previousDpadLeft;
        boolean dpadRightPressed = gamepad1.dpad_right && !previousDpadRight;
        boolean dpadActive = gamepad1.dpad_up || gamepad1.dpad_down || gamepad1.dpad_left || gamepad1.dpad_right;
        boolean xPressed = gamepad1.x && !previousX;
        boolean yPressed = gamepad1.y && !previousY;

        // D-Pad Directional Driving (Pressed alone without modifiers like Y, A, RB, LT > 0.5)
        boolean dpadAloneActive = !gamepad1.y && !gamepad1.a && !gamepad1.right_bumper && gamepad1.left_trigger <= 0.5;

        double leftStickY = -gamepad1.left_stick_y;
        double leftStickX = -gamepad1.left_stick_x;

        double forwardInput;
        if (dpadAloneActive && gamepad1.dpad_up) forwardInput = 1.0;
        else if (dpadAloneActive && gamepad1.dpad_down) forwardInput = -1.0;
        else forwardInput = (leftStickY * leftStickY * leftStickY); // Cubed for smoother proportional control, scaled to 0.8 max

        double lateralInput;
        if (dpadAloneActive && gamepad1.dpad_left) lateralInput = 1.0;
        else if (dpadAloneActive && gamepad1.dpad_right) lateralInput = -1.0;
        else lateralInput = (leftStickX * leftStickX * leftStickX); // Cubed for smoother proportional control, scaled to 0.8 max

        double rx = -gamepad1.right_stick_x; // Flipped X component so Left/Right match field orientation
        double ry = -gamepad1.right_stick_y;  // Inverted Y component so UP is positive

        double rightStickMagnitude = Math.hypot(rx, ry);
        boolean isDriving = Math.hypot(forwardInput, lateralInput) > STICK_THRESHOLD;
        boolean isPointingHeading = rightStickMagnitude >= POINTING_THRESHOLD;

        if (!automatedDrive && driveEnabled) {
            // Calculate speed multiplier based on Left Trigger input
            double currentMultiplier = (gamepad1.left_trigger > 0.1) ? (1.0 - (gamepad1.left_trigger * (1.0 - slowModeMultiplier))) : 1.0;

            double forward = forwardInput * currentMultiplier;
            double lateral = lateralInput * currentMultiplier;
            double turn = 0.0;

            DrivePowers powers = ManualDrive.fieldCentric(forward, lateral, turn, follower.pose().heading());

            boolean autoAimActive = !ballMechanism.isTuffbot && (gamepad1.right_trigger > 0.5) && StaticAutoAim.isInArea(follower.pose().x(), follower.pose().y());
            double autoAimHeading = autoAimActive ? StaticAutoAim.getInterpolatedHeadingRadians(follower.pose().x(), follower.pose().y()) : 0.0;
            
            Double autoAimRpm = null;
            if (ballMechanism.isTuffbot) {
                if (TurretAutoAim.isInArea(follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()))) {
                    autoAimRpm = TurretAutoAim.getTargetRpm(follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
                }
            } else {
                if (autoAimActive || StaticAutoAim.isInArea(follower.pose().x(), follower.pose().y())) {
                    autoAimRpm = StaticAutoAim.getInterpolatedRpm(follower.pose().x(), follower.pose().y());
                }
            }

            if (autoAimActive) {
                // Auto Aim active (Right Trigger held inside valid area)
                targetHeading = autoAimHeading;
                powers = ManualDrive.headingLock(follower, absoluteHeadingPID, powers, targetHeading);

                double turnPower = powers.turn();
                if (Math.abs(Angle.error(follower.pose().heading(), targetHeading)) <= HEADING_DEADBAND) {
                    turnPower = 0.0;
                }
                
                double cappedTurn = Math.min(MAX_ABSOLUTE_TURN_POWER, Math.max(-MAX_ABSOLUTE_TURN_POWER, turnPower));
                powers = new DrivePowers(powers.forward(), powers.strafe(), cappedTurn);

                follower.manual(powers);
                isHeadingLocked = true;
                
                // Set RPM override with driver's offset
                double rpmOffset = ballMechanism.getTargetShootRpm() - Constants.Motors.SHOOTER_SHOOT_RPM;
                ballMechanism.setAutoAimRpmOverride(autoAimRpm + rpmOffset);
            } else if (isPointingHeading) {
                // Right stick pointing steering
                targetHeading = Math.atan2(rx, ry);
                powers = ManualDrive.headingLock(follower, absoluteHeadingPID, powers, targetHeading);

                double turnPower = powers.turn();
                if (Math.abs(Angle.error(follower.pose().heading(), targetHeading)) <= HEADING_DEADBAND) {
                    turnPower = 0.0;
                }
                
                double cappedTurn = Math.min(MAX_ABSOLUTE_TURN_POWER, Math.max(-MAX_ABSOLUTE_TURN_POWER, turnPower));
                powers = new DrivePowers(powers.forward(), powers.strafe(), cappedTurn);

                follower.manual(powers);
                isHeadingLocked = true;
                
                // Set RPM override with driver's offset for pointing steering if AutoAim is calculating it (e.g. for Tuffbot)
                if (autoAimRpm != null) {
                    double rpmOffset = ballMechanism.getTargetShootRpm() - Constants.Motors.SHOOTER_SHOOT_RPM;
                    ballMechanism.setAutoAimRpmOverride(autoAimRpm + rpmOffset);
                } else {
                    ballMechanism.setAutoAimRpmOverride(null);
                }
            } else if (isDriving) {
                // Driver is driving straight/strafing without turning -> Heading Lock
                if (!isHeadingLocked) {
                    targetHeading = follower.pose().heading();
                    isHeadingLocked = true;
                }
                powers = ManualDrive.headingLock(follower, headingPID, powers, targetHeading);

                double turnPower = powers.turn();
                if (Math.abs(Angle.error(follower.pose().heading(), targetHeading)) <= HEADING_DEADBAND) {
                    turnPower = 0.0;
                }
                
                double cappedTurn = Math.min(MAX_CORRECTION_POWER, Math.max(-MAX_CORRECTION_POWER, turnPower));
                powers = new DrivePowers(powers.forward(), powers.strafe(), cappedTurn);

                follower.manual(powers);
                ballMechanism.setAutoAimRpmOverride(null);
            } else {
                // Driver is NOT touching sticks or D-Pad -> Position & Heading Lock (Resists pushing)
                isHeadingLocked = false;
                ManualDrive.driveOrHold(follower, powers);
                
                if (autoAimRpm != null) {
                    double rpmOffset = ballMechanism.getTargetShootRpm() - Constants.Motors.SHOOTER_SHOOT_RPM;
                    ballMechanism.setAutoAimRpmOverride(autoAimRpm + rpmOffset);
                } else {
                    ballMechanism.setAutoAimRpmOverride(null);
                }
            }
        } else if (!driveEnabled) {
            // Just update heading target and don't calculate powers if driving is disabled
            targetHeading = follower.pose().heading();
            isHeadingLocked = false;
        } else {
            // Re-arm heading/position lock when automated drive finishes
            isHeadingLocked = false;
        }

        // Reset Pose Shortcut: Left Bumper + Right Bumper + X
        if (gamepad1.left_bumper && gamepad1.right_bumper && xPressed) {
            follower.setPose(Pose.zero());
            if (driveEnabled) follower.hold(Pose.zero());
            targetHeading = 0.0;
            isHeadingLocked = false;
            automatedDrive = false;
            activeTargetName = "";
        }

        // Save Positions: Y + D-Pad Direction (Up = Pos 1, Down = Pos 2, Left = Pos 3, Right = Pos 4)
        if (gamepad1.y && dpadActive) {
            if (dpadUpPressed) savedPoseUp = follower.pose();
            if (dpadDownPressed) savedPoseDown = follower.pose();
            if (dpadLeftPressed) savedPoseLeft = follower.pose();
            if (dpadRightPressed) savedPoseRight = follower.pose();
        } else if (yPressed && !dpadActive) {
            // Toggle Bar Up / Down when Y is pressed without D-Pad
            if (!ballMechanism.isTuffbot) {
                ballMechanism.toggleBar();
            }
        }

        // Turret control (Tuffbot only)
        if (ballMechanism.isTuffbot) {
            TurretAiming turretAiming = ballMechanism.getTurretAiming();
            if (turretAiming != null) {
                // Allow manual calibration if not already calibrating (re-calibration with LB + RB + A)
                if (gamepad1.left_bumper && gamepad1.right_bumper && gamepad1.a && !turretAiming.isCalibrating()) {
                    turretAiming.startCalibration();
                }

                // Constantly auto aim if calibrated and not currently calibrating
                if (turretAiming.isCalibrated() && !turretAiming.isCalibrating()) {
                    turretAiming.aimAtTarget(follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
                }
                
                turretAiming.update();
            }
        }

        // Recall Saved Positions: A + D-Pad Direction (Up = Pos 1, Down = Pos 2, Left = Pos 3, Right = Pos 4)
        if (gamepad1.a && dpadActive && driveEnabled) {
            if (dpadUpPressed) startAutomatedDrive(savedPoseUp, "Saved Pos 1 (Up)");
            else if (dpadDownPressed) startAutomatedDrive(savedPoseDown, "Saved Pos 2 (Down)");
            else if (dpadLeftPressed) startAutomatedDrive(savedPoseLeft, "Saved Pos 3 (Left)");
            else if (dpadRightPressed) startAutomatedDrive(savedPoseRight, "Saved Pos 4 (Right)");
        }

        // Recall Pre-Coded Preset Positions: Right Bumper + D-Pad Direction
        if (gamepad1.right_bumper && !gamepad1.left_bumper && dpadActive && driveEnabled) {
            if (dpadUpPressed) startAutomatedDrive(PRESET_PARKING_BLUE, "Parking Blue");
            else if (dpadDownPressed) startAutomatedDrive(PRESET_PARKING_RED, "Parking Red");
            else if (dpadLeftPressed) startAutomatedDrive(PRESET_SHOOTING_AREA_LEFT, "Shooting Area Left");
            else if (dpadRightPressed) startAutomatedDrive(PRESET_SHOOTING_AREA_RIGHT, "Shooting Area Right");
        }

        // Ball Mechanism Controls (Intake Toggle Normal/Reverse, Outtake, Shooting)
        if (gamepad1.right_bumper && !dpadActive && !gamepad1.left_bumper) {
            // Right Bumper alone: Shoot - holding B forces feed regardless of RPM
            ballMechanism.setForceFeedOverride(gamepad1.b);
            ballMechanism.startShooting();
        } else if (gamepad1.left_bumper && !gamepad1.right_bumper && !gamepad1.x) {
            // Left Bumper alone: Outtake (Transfer motor backwards -0.6) - turns intake off when released
            ballMechanism.startOuttake();
        } else if (xPressed && !dpadActive && !gamepad1.right_bumper) {
            // X button: Pressing X alone toggles Normal Intake; pressing LB + X toggles Reverse Intake
            if (gamepad1.left_bumper) {
                ballMechanism.toggleIntakeReverse();
            } else {
                ballMechanism.toggleIntakeNormal();
            }
        } else if (ballMechanism.getCurrentState() != BallMechanism.State.INTAKE && ballMechanism.getCurrentState() != BallMechanism.State.INTAKE_REVERSE) {
            // Idle if not intaking (normal or reverse), shooting, or outtaking
            ballMechanism.idle();
        }

        // Update Mechanism Subsystem State Machine & Shooter Controller
        ballMechanism.update();

        // Update RGB Light for TeleOp
        if (ballMechanism.getRgbLight() != null) {
            if (ballMechanism.isTuffbot) {
                // Turret (Tuffbot): Cyan when shooting, Red if in Y aim zone but cannot aim due to physical rotation limit, Purple by default
                if (ballMechanism.getCurrentState() == BallMechanism.State.SHOOTING) {
                    ballMechanism.getRgbLight().setCyan();
                } else if (TurretAutoAim.isYInArea(follower.pose().y())
                        && TurretAutoAim.isAtPhysicalLimit(follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()))) {
                    ballMechanism.getRgbLight().setRed();
                } else {
                    ballMechanism.getRgbLight().setPurple();
                }
            } else {
                // Static Shooter (Johnbot): Cyan when inside Auto Aim area, Purple otherwise
                if (StaticAutoAim.isInArea(follower.pose().x(), follower.pose().y())) {
                    ballMechanism.getRgbLight().setCyan();
                } else {
                    ballMechanism.getRgbLight().setPurple();
                }
            }
        }

        // Check if automated return drive has reached the target position & settled
        if (automatedDrive) {
            double timeInAuto = getRuntime() - automatedStartTime;
            if (gamepad1.b && !previousB) {
                // Manual cancel
                follower.stop();
                automatedDrive = false;
                activeTargetName = "";
                targetHeading = follower.pose().heading();
                isHeadingLocked = false;
            } else if (timeInAuto > 0.3) { // Minimum 300ms drive window before checking target arrival
                double distanceError = follower.pose().distance(activeTargetPose);
                double headingError = Math.abs(Angle.error(follower.pose().heading(), activeTargetPose.heading()));
                double linearSpeed = follower.velocity().toVector2D().magnitude();
                double angularSpeed = Math.abs(follower.velocity().omega);

                boolean isAtTarget = distanceError < DISTANCE_TOLERANCE_INCHES
                        && headingError < HEADING_TOLERANCE_RAD
                        && linearSpeed < LINEAR_VEL_TOLERANCE_IPS
                        && angularSpeed < ANGULAR_VEL_TOLERANCE_RAD;

                if (isAtTarget) {
                    follower.stop();
                    automatedDrive = false;
                    activeTargetName = "";
                    targetHeading = follower.pose().heading();
                    isHeadingLocked = false;
                }
            }
        }

        // Adjust Slow Mode Strength (D-Pad Up/Down) & Shooter Target RPM (D-Pad Left/Right)
        if (gamepad1.left_trigger > 0.5 && !gamepad1.y && !gamepad1.a && !gamepad1.right_bumper) {
            if (dpadUpPressed) {
                slowModeMultiplier = Math.min(1.0, slowModeMultiplier + 0.1);
            }
            if (dpadDownPressed) {
                slowModeMultiplier = Math.max(0.1, slowModeMultiplier - 0.1);
            }
            if (dpadRightPressed) {
                ballMechanism.adjustShooterRpm(50.0);
            }
            if (dpadLeftPressed) {
                ballMechanism.adjustShooterRpm(-50.0);
            }
        }

        previousB = gamepad1.b;
        previousX = gamepad1.x;
        previousY = gamepad1.y;
        previousDpadUp = gamepad1.dpad_up;
        previousDpadDown = gamepad1.dpad_down;
        previousDpadLeft = gamepad1.dpad_left;
        previousDpadRight = gamepad1.dpad_right;

        Pose pose = follower.pose();
        Velocity velocity = follower.velocity();

        double activeTargetRpm = ballMechanism.getActiveShootRpm();
        double manualOffset = ballMechanism.getTargetShootRpm() - Constants.Motors.SHOOTER_SHOOT_RPM;
        String offsetStr = (manualOffset != 0.0) ? String.format(Locale.US, " [Offset: %+.0f RPM]", manualOffset) : "";

        telemetry.addData("build", BuildConfig.BUILD_TIME);
        
        if (ballMechanism.isTuffbot) {
            telemetry.addData("turret", String.format(Locale.US, "Turret Motor: %.0f ticks | Shooter Motor: %.0f ticks", ballMechanism.getTurretPosition(), ballMechanism.getShooterPosition()));
        }
        
        telemetry.addData("position", String.format(Locale.US, "X: %.2f in, Y: %.2f in, H: %.2f°", pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        telemetry.addData("shooterRPM", String.format(Locale.US, "%.0f / %.0f RPM%s (Pwr: %.2f)", ballMechanism.getCurrentShooterRpm(), activeTargetRpm, offsetStr, ballMechanism.getShooterPower()));
        telemetry.addData("state", String.format(Locale.US, "Mech: %s%s | AutoDrive: %s",
                ballMechanism.getCurrentState(),
                (ballMechanism.getCurrentState() == BallMechanism.State.SHOOTING && ballMechanism.isForceFeedOverride()) ? " [FORCE FEED]" : "",
                automatedDrive ? activeTargetName : "OFF"));
        
        double turretDist = TurretAutoAim.getDistanceToTargetInches(pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("turretDist", String.format(Locale.US, "%.2f in", turretDist));

        boolean inAutoAimZone = ballMechanism.isTuffbot ? 
                TurretAutoAim.isInArea(pose.x(), pose.y(), Math.toDegrees(pose.heading())) : 
                StaticAutoAim.isInArea(pose.x(), pose.y());
                
        if (inAutoAimZone) {
            double baseAutoRpm = ballMechanism.isTuffbot ? 
                    TurretAutoAim.getTargetRpm(pose.x(), pose.y(), Math.toDegrees(pose.heading())) : 
                    StaticAutoAim.getInterpolatedRpm(pose.x(), pose.y());
            double finalAutoRpm = baseAutoRpm + manualOffset;
            
            if (ballMechanism.isTuffbot) {
                double targetAngleDeg = TurretAutoAim.getTargetAngleDegrees(pose.x(), pose.y(), Math.toDegrees(pose.heading()));
                telemetry.addData("turretAim", String.format(Locale.US, "ACTIVE (Target: %.2f°, Dist: %.2f in, AutoRPM: %.0f [Base: %.0f%s])", targetAngleDeg, turretDist, finalAutoRpm, baseAutoRpm, offsetStr));
            } else {
                double autoHeadingDeg = Math.toDegrees(StaticAutoAim.getInterpolatedHeadingRadians(pose.x(), pose.y()));
                if (gamepad1.right_trigger > 0.5) {
                    telemetry.addData("autoAim", String.format(Locale.US, "ACTIVE (Target: %.2f°, AutoRPM: %.0f [Base: %.0f%s])", autoHeadingDeg, finalAutoRpm, baseAutoRpm, offsetStr));
                } else {
                    telemetry.addData("autoAim", String.format(Locale.US, "READY (Hold RT -> AutoRPM: %.0f [Base: %.0f%s])", finalAutoRpm, baseAutoRpm, offsetStr));
                }
            }
        } else {
            if (ballMechanism.isTuffbot) {
                telemetry.addData("turretAim", String.format(Locale.US, "OUT OF ZONE (Or At Physical Limit) (Dist: %.2f in)", turretDist));
            } else {
                telemetry.addData("autoAim", "OUT OF ZONE");
            }
        }
        telemetry.addData("posLock", follower.holding() ? String.format(Locale.US, "X: %.2f, Y: %.2f", pose.x(), pose.y()) : "OFF");
        telemetry.addData("targetHeading", String.format(Locale.US, "%.2f°", Math.toDegrees(targetHeading)));
        telemetry.addData("velocity", String.format(Locale.US, "VX: %.2f, VY: %.2f, W: %.2f°/s", velocity.vx, velocity.vy, Math.toDegrees(velocity.omega)));

        if (follower.drivetrain instanceof Mecanum) {
            Mecanum mecanum = (Mecanum) follower.drivetrain;
            telemetry.addData("wheels", String.format(Locale.US, "FL: %.2f | FR: %.2f | BL: %.2f | BR: %.2f", mecanum.wheelPowers[0], mecanum.wheelPowers[1], mecanum.wheelPowers[2], mecanum.wheelPowers[3]));
        }
        
        if (ballMechanism.isTuffbot) {
            TurretAiming turretAiming = ballMechanism.getTurretAiming();
            telemetry.addData("turret", String.format(Locale.US, "State: %s | Motor: %d ticks", turretAiming.getState(), turretAiming.getCurrentPosition()));
            telemetry.addData("mechanism", String.format(Locale.US, "StopperOpen: %.2f | Feeder: %.2f", ballMechanism.getStopperPosition(), ballMechanism.getFeederPower()));
        } else {
            telemetry.addData("mechanism", String.format(Locale.US, "BarDown: %b | Stopper: %.2f | Transfer: %.2f | Feeder: %.2f", ballMechanism.isBarDown(), ballMechanism.getStopperPosition(), ballMechanism.getTransferPower(), ballMechanism.getFeederPower()));
        }
        
        telemetry.addData("slowLimit", String.format(Locale.US, "%.1f", slowModeMultiplier));

        if (Constants.ShooterTuning.ENABLE_ADAPTIVE_TUNING) {
            telemetry.addData("shooterAdaptive", String.format(Locale.US, "P:%.6f I:%.6f D:%.6f FF:%.6f | Volt:%.2fV",
                    Constants.ShooterTuning.shooterP, Constants.ShooterTuning.shooterI, Constants.ShooterTuning.shooterD, Constants.ShooterTuning.shooterFF, currentVoltage));
            telemetry.addData("adaptiveMetrics", String.format(Locale.US, "LastDrop: %.0f RPM | Recov: %.3fs | InterShot: %.3fs", 
                    ballMechanism.getLastDropRpm(), ballMechanism.getLastRecoveryTimeSec(), ballMechanism.getLastInterShotIntervalSec()));
            
            telemetry.addLine(ballMechanism.getBurstStatistics());

            if (ballMechanism.getShooterLogger() != null) {
                telemetry.addData("logFile", ballMechanism.getShooterLogger().getLogFilePath());
            }
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        if (ballMechanism != null) {
            ballMechanism.closeLogger();
        }
    }

    private void startAutomatedDrive(Pose target, String name) {
        activeTargetPose = target;
        activeTargetName = name;
        follower.hold(target);
        automatedDrive = true;
        automatedStartTime = getRuntime();
    }
}
