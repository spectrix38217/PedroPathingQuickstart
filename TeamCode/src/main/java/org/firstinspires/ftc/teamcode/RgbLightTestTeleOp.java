package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import java.util.Locale;

/**
 * RgbLightTestTeleOp - Calibration & Test OpMode for goBILDA RGB Indicator Light.
 *
 * <p>Controls:
 * - D-Pad Left / Right: Coarse adjust position (+/- 0.05).
 * - D-Pad Up / Down: Fine adjust position (+/- 0.01).
 * - Y Button: Reset position to 0.50 (1500µs / Green).
 * - X Button: Jump to 0.55 (1600µs / Cyan).
 * - A Button: Jump to 0.70 (1900µs / Purple).
 * - B Button: Turn Off (0.00 / 500µs).
 */
@TeleOp(name = "RGB Light Test", group = "TeleOp")
public class RgbLightTestTeleOp extends OpMode {

    private Servo lightServo;
    private double position = 0.50;

    private boolean previousDpadLeft = false;
    private boolean previousDpadRight = false;
    private boolean previousDpadUp = false;
    private boolean previousDpadDown = false;
    private boolean previousY = false;
    private boolean previousX = false;
    private boolean previousA = false;
    private boolean previousB = false;

    @Override
    public void init() {
        lightServo = hardwareMap.get(Servo.class, "light");
        if (lightServo instanceof ServoImplEx) {
            ((ServoImplEx) lightServo).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
        position = 0.50;
        lightServo.setPosition(position);

        telemetry.addData("Status", "RGB Light Test OpMode Initialized");
        telemetry.addData("Initial Position", position);
        telemetry.update();
    }

    @Override
    public void loop() {
        // Edge detection for gamepad buttons
        boolean dpadLeftPressed  = gamepad1.dpad_left && !previousDpadLeft;
        boolean dpadRightPressed = gamepad1.dpad_right && !previousDpadRight;
        boolean dpadUpPressed    = gamepad1.dpad_up && !previousDpadUp;
        boolean dpadDownPressed  = gamepad1.dpad_down && !previousDpadDown;
        boolean yPressed         = gamepad1.y && !previousY;
        boolean xPressed         = gamepad1.x && !previousX;
        boolean aPressed         = gamepad1.a && !previousA;
        boolean bPressed         = gamepad1.b && !previousB;

        // D-Pad Left / Right: Coarse adjust (+/- 0.05)
        if (dpadLeftPressed) {
            position = Math.max(0.0, position - 0.05);
        }
        if (dpadRightPressed) {
            position = Math.min(1.0, position + 0.05);
        }

        // D-Pad Up / Down: Fine adjust (+/- 0.01)
        if (dpadUpPressed) {
            position = Math.min(1.0, position + 0.01);
        }
        if (dpadDownPressed) {
            position = Math.max(0.0, position - 0.01);
        }

        // Quick Preset Buttons
        if (yPressed) position = 0.50; // 1500µs
        if (xPressed) position = 0.55; // 1600µs (Cyan)
        if (aPressed) position = 0.70; // 1900µs (Purple)
        if (bPressed) position = 0.00; // 500µs (OFF)

        // Apply position to servo
        lightServo.setPosition(position);

        // Update previous button states
        previousDpadLeft  = gamepad1.dpad_left;
        previousDpadRight = gamepad1.dpad_right;
        previousDpadUp    = gamepad1.dpad_up;
        previousDpadDown  = gamepad1.dpad_down;
        previousY         = gamepad1.y;
        previousX         = gamepad1.x;
        previousA         = gamepad1.a;
        previousB         = gamepad1.b;

        // Pulse width calculation (500µs to 2500µs PWM range)
        int pulseWidthUs = (int) Math.round(500 + position * 2000);

        // Telemetry Display
        telemetry.addData("=== RGB LIGHT CALIBRATION ===", "");
        telemetry.addData("Servo Position", String.format(Locale.US, "%.3f", position));
        telemetry.addData("Pulse Width (µs)", String.format(Locale.US, "%d µs", pulseWidthUs));
        telemetry.addLine("");
        telemetry.addLine("--- CONTROLS ---");
        telemetry.addLine("D-Pad Left / Right : Coarse Adjust (+/- 0.05)");
        telemetry.addLine("D-Pad Up / Down    : Fine Adjust (+/- 0.01)");
        telemetry.addLine("X / A / Y / B      : Cyan (0.55) / Purple (0.70) / Green (0.50) / Off (0.00)");
        telemetry.update();
    }
}
