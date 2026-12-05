package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Locale;

/**
 * FlowerBarCalibTeleOp - Calibration OpMode for tuning flower bar servos (barLeft and barRight).
 *
 * <p>Controls:
 * - Servos start at 0.5 (1500 PWM neutral position).
 * - D-Pad Up / Down: Increases / decreases the offset applied to 0.5 (+ offset for barRight, - offset for barLeft).
 * - D-Pad Right / Left: Increases / decreases the per-adjustment step size (default: 0.05, step +/- 0.01).
 * - Left Bumper / Right Bumper: Decreases / Increases Right Arm Trim by constant step of 0.005.
 * - A Button: Tests preset UP position (+0.417).
 * - B Button: Tests preset DOWN position (-0.45).
 * - Y Button: Resets offset back to 0.0 (servos back to 0.5).
 */
@TeleOp(name = "Flower Bar Calibration", group = "TeleOp")
public class FlowerBarCalibTeleOp extends OpMode {

    private Servo barLeft;
    private Servo barRight;

    private double offset = 0.0;
    private double stepSize = 0.05;

    private boolean previousDpadUp = false;
    private boolean previousDpadDown = false;
    private boolean previousDpadLeft = false;
    private boolean previousDpadRight = false;
    private boolean previousY = false;
    private boolean previousLb = false;
    private boolean previousRb = false;

    @Override
    public void init() {
        barLeft = hardwareMap.get(Servo.class, Constants.Servos.BAR_LEFT_NAME);
        barRight = hardwareMap.get(Servo.class, Constants.Servos.BAR_RIGHT_NAME);

        offset = 0.0;
        stepSize = 0.05;

        barRight.setPosition(0.5);
        barLeft.setPosition(0.5);

        telemetry.addData("Status", "Flower Bar Calibration Initialized");
        telemetry.addData("Initial Offset", offset);
        telemetry.addData("Initial Step Size", stepSize);
        telemetry.update();
    }

    @Override
    public void loop() {
        // Edge detection for gamepad controls
        boolean dpadUpPressed = gamepad1.dpad_up && !previousDpadUp;
        boolean dpadDownPressed = gamepad1.dpad_down && !previousDpadDown;
        boolean dpadLeftPressed = gamepad1.dpad_left && !previousDpadLeft;
        boolean dpadRightPressed = gamepad1.dpad_right && !previousDpadRight;
        boolean yPressed = gamepad1.y && !previousY;
        boolean lbPressed = gamepad1.left_bumper && !previousLb;
        boolean rbPressed = gamepad1.right_bumper && !previousRb;
        boolean aPressed = gamepad1.a;
        boolean bPressed = gamepad1.b;

        // D-Pad Left / Right: Change per-adjustment step size (+/- 0.01)
        if (dpadRightPressed) {
            stepSize = Math.min(0.5, stepSize + 0.01);
        }
        if (dpadLeftPressed) {
            stepSize = Math.max(0.001, stepSize - 0.01);
        }

        // D-Pad Up / Down: Adjust offset by stepSize
        if (dpadUpPressed) {
            offset += stepSize;
        }
        if (dpadDownPressed) {
            offset -= stepSize;
        }

        // Left / Right Bumper: Decrease / Increase Right Arm Trim by constant step 0.005
        if (lbPressed) {
            Constants.Servos.BAR_RIGHT_TRIM = Math.max(-0.25, Constants.Servos.BAR_RIGHT_TRIM - 0.005);
        }
        if (rbPressed) {
            Constants.Servos.BAR_RIGHT_TRIM = Math.min(0.25, Constants.Servos.BAR_RIGHT_TRIM + 0.005);
        }

        // A Button: Preset UP Position (+0.417)
        if (aPressed) {
            offset = Constants.Servos.BAR_UP_OFFSET;
        }

        // B Button: Preset DOWN Position (-0.45)
        if (bPressed) {
            offset = Constants.Servos.BAR_DOWN_OFFSET;
        }

        // Y Button: Reset offset to 0.0 (1500 PWM / 0.5 servo position)
        if (yPressed) {
            offset = 0.0;
        }

        // Calculate control values for each servo with right trim (-0.02)
        double barRightPos = Math.min(1.0, Math.max(0.0, 0.5 + offset + Constants.Servos.BAR_RIGHT_TRIM));
        double barLeftPos = Math.min(1.0, Math.max(0.0, 0.5 - offset));

        // Update servo positions
        barRight.setPosition(barRightPos);
        barLeft.setPosition(barLeftPos);

        // Save previous button states for edge detection
        previousDpadUp = gamepad1.dpad_up;
        previousDpadDown = gamepad1.dpad_down;
        previousDpadLeft = gamepad1.dpad_left;
        previousDpadRight = gamepad1.dpad_right;
        previousY = gamepad1.y;
        previousLb = gamepad1.left_bumper;
        previousRb = gamepad1.right_bumper;

        // Telemetry Display
        telemetry.addData("=== FLOWER BAR SERVO CALIBRATION ===", "");
        telemetry.addData("Current Offset", String.format(Locale.US, "%.4f", offset));
        telemetry.addData("Right Arm Trim", String.format(Locale.US, "%.4f", Constants.Servos.BAR_RIGHT_TRIM));
        telemetry.addData("Step Size (Per-Adjustment)", String.format(Locale.US, "%.4f", stepSize));
        telemetry.addLine("");
        telemetry.addData("barRight Control Pos (0.5 + offset + trim)", String.format(Locale.US, "%.4f", barRightPos));
        telemetry.addData("barLeft Control Pos  (0.5 - offset)", String.format(Locale.US, "%.4f", barLeftPos));
        telemetry.addLine("");
        telemetry.addLine("--- CONTROLS ---");
        telemetry.addLine("D-Pad Up / Down   : Increase / Decrease Offset by Step Size");
        telemetry.addLine("D-Pad Right / Left: Increase / Decrease Step Size (+/- 0.01)");
        telemetry.addLine("LB / RB           : Decrease / Increase Right Arm Trim (-/+ 0.005)");
        telemetry.addLine("A Button          : Test Preset UP Position (+0.417)");
        telemetry.addLine("B Button          : Test Preset DOWN Position (-0.45)");
        telemetry.addLine("Y Button          : Reset Offset to 0.0 (Servos to 0.5)");
        telemetry.update();
    }
}
