package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.pedropathing.controllers.PIDController;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.Locale;

/**
 * PanicModeTeleOp - Minimal Emergency TeleOp
 * 
 * Separated from normal operations. Provides ONLY raw translational driving,
 * absolute pointing (heading), and position reset. Intended to be used if
 * the robot's bearing/localization gets severely thrown off and all mechanisms 
 * need to be ignored.
 */
@TeleOp(name = "⚠️ Panic Mode (Drive Only)", group = "TeleOp")
public class PanicModeTeleOp extends OpMode {

    private Follower follower;

    // Absolute Pointing Rotation Gains
    private static final double ABSOLUTE_HEADING_P = 0.45;
    private static final double ABSOLUTE_HEADING_D = 0.08;
    private static final double MAX_ABSOLUTE_TURN_POWER = 0.50;

    // Heading Lock Controller
    private double targetHeading = 0.0;
    private boolean isHeadingLocked = false;
    private static final double STICK_THRESHOLD = 0.05;
    private static final double POINTING_THRESHOLD = 0.20;
    private static final double HEADING_P = 0.30;
    private static final double HEADING_D = 0.04;
    private static final double HEADING_DEADBAND = Math.toRadians(1.5);
    private static final double MAX_CORRECTION_POWER = 0.20;

    private PIDController absoluteHeadingPID;
    private PIDController headingPID;

    private boolean previousX = false;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose((SpectrixTeleOp.startingPose == null) ? Pose.zero() : SpectrixTeleOp.startingPose);
        follower.update();

        targetHeading = follower.pose().heading();
        isHeadingLocked = false;

        absoluteHeadingPID = new PIDController(ABSOLUTE_HEADING_P, 0.0, ABSOLUTE_HEADING_D);
        headingPID = new PIDController(HEADING_P, 0.0, HEADING_D);
    }

    @Override
    public void start() {
        targetHeading = follower.pose().heading();
    }

    @Override
    public void loop() {
        follower.update();

        boolean xPressed = gamepad1.x && !previousX;

        // D-Pad Directional Driving
        double leftStickY = -gamepad1.left_stick_y;
        double leftStickX = -gamepad1.left_stick_x;

        double forwardInput;
        if (gamepad1.dpad_up) forwardInput = 1.0;
        else if (gamepad1.dpad_down) forwardInput = -1.0;
        else forwardInput = (leftStickY * leftStickY * leftStickY);

        double lateralInput;
        if (gamepad1.dpad_left) lateralInput = 1.0;
        else if (gamepad1.dpad_right) lateralInput = -1.0;
        else lateralInput = (leftStickX * leftStickX * leftStickX);

        double rx = -gamepad1.right_stick_x;
        double ry = -gamepad1.right_stick_y;

        double rightStickMagnitude = Math.hypot(rx, ry);
        boolean isDriving = Math.hypot(forwardInput, lateralInput) > STICK_THRESHOLD;
        boolean isPointingHeading = rightStickMagnitude >= POINTING_THRESHOLD;

        double forward = forwardInput;
        double lateral = lateralInput;
        double turn = 0.0;

        DrivePowers powers = ManualDrive.fieldCentric(forward, lateral, turn, follower.pose().heading());

        if (isPointingHeading) {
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
        } else {
            // Driver is NOT touching sticks or D-Pad -> Position & Heading Lock (Resists pushing)
            isHeadingLocked = false;
            ManualDrive.driveOrHold(follower, powers);
        }

        // Reset Pose Shortcut: Left Bumper + Right Bumper + X
        if (gamepad1.left_bumper && gamepad1.right_bumper && xPressed) {
            follower.setPose(Pose.zero());
            follower.hold(Pose.zero());
            targetHeading = 0.0;
            isHeadingLocked = false;
        }

        previousX = gamepad1.x;

        // Telemetry
        Pose pose = follower.pose();
        telemetry.addData("Mode", "⚠️ PANIC MODE (DRIVE ONLY)");
        telemetry.addData("Position", String.format(Locale.US, "X: %.2f in, Y: %.2f in, H: %.2f°", pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        telemetry.addData("Heading Target", String.format(Locale.US, "%.2f°", Math.toDegrees(targetHeading)));
        telemetry.addData("Heading Locked", isHeadingLocked);
        telemetry.addLine("\nEmergency Controls:");
        telemetry.addLine("Left Stick / D-Pad: Translate Field-Centric");
        telemetry.addLine("Right Stick: Absolute Pointing");
        telemetry.addLine("LB + RB + X: Reset Pose (Zero)");
        telemetry.update();
    }
}
