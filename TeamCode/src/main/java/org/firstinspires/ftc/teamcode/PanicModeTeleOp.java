package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.Locale;

/**
 * PanicModeTeleOp - Minimal Emergency TeleOp
 * 
 * Separated from normal operations. Provides ONLY raw robot-centric translational driving
 * (strict 4-way), manual spinning, and position reset. Intended to be used if
 * the robot's bearing/localization gets severely thrown off and all mechanisms 
 * need to be ignored.
 */
@TeleOp(name = "⚠️ Panic Mode (Drive Only)", group = "TeleOp")
public class PanicModeTeleOp extends OpMode {

    private Follower follower;
    private static final double STICK_THRESHOLD = 0.05;
    private boolean previousX = false;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose((SpectrixTeleOp.startingPose == null) ? Pose.zero() : SpectrixTeleOp.startingPose);
        follower.update();
    }

    @Override
    public void start() {
    }

    @Override
    public void loop() {
        follower.update();

        boolean xPressed = gamepad1.x && !previousX;

        // Strict 4-way movement on left stick
        double leftStickY = -gamepad1.left_stick_y;
        double leftStickX = -gamepad1.left_stick_x;
        
        if (Math.abs(leftStickY) > Math.abs(leftStickX)) {
            leftStickX = 0;
        } else {
            leftStickY = 0;
        }

        double forwardInput;
        if (gamepad1.dpad_up) forwardInput = 1.0;
        else if (gamepad1.dpad_down) forwardInput = -1.0;
        else forwardInput = (leftStickY * leftStickY * leftStickY);

        double lateralInput;
        if (gamepad1.dpad_left) lateralInput = 1.0;
        else if (gamepad1.dpad_right) lateralInput = -1.0;
        else lateralInput = (leftStickX * leftStickX * leftStickX);

        // Spin clockwise / counter-clockwise with right stick X
        double turn = -gamepad1.right_stick_x;

        DrivePowers powers = new DrivePowers(forwardInput, lateralInput, turn);

        if (Math.abs(forwardInput) > STICK_THRESHOLD || Math.abs(lateralInput) > STICK_THRESHOLD || Math.abs(turn) > STICK_THRESHOLD) {
            follower.manual(powers);
        } else {
            // Stop if no input
            follower.manual(new DrivePowers(0, 0, 0));
        }

        // Reset Pose Shortcut: Left Bumper + Right Bumper + X
        if (gamepad1.left_bumper && gamepad1.right_bumper && xPressed) {
            follower.setPose(Pose.zero());
        }

        previousX = gamepad1.x;

        // Telemetry
        Pose pose = follower.pose();
        telemetry.addData("Mode", "⚠️ PANIC MODE (ROBOT-CENTRIC DRIVE ONLY)");
        telemetry.addData("Position", String.format(Locale.US, "X: %.2f in, Y: %.2f in, H: %.2f°", pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        telemetry.addLine("\nEmergency Controls:");
        telemetry.addLine("Left Stick / D-Pad: Strict 4-Way Robot-Centric Translate");
        telemetry.addLine("Right Stick X: Manual Spin (Clockwise / Counter-Clockwise)");
        telemetry.addLine("LB + RB + X: Reset Pose (Zero)");
        telemetry.update();
    }
}
