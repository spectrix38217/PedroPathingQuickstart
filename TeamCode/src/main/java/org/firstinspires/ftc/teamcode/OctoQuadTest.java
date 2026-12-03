package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Locale;

/**
 * Diagnostic TeleOp OpMode to test, debug, and monitor Digital Chicken Labs OctoQuad connection,
 * I2C communication integrity, Chip ID, firmware version, and channel encoder readings.
 *
 * <p>Controls:
 * - Gamepad 1 X : Reset all encoder positions to zero (octoquad.resetAllPositions())
 * - Gamepad 1 Y : Cycle I2C Recovery Modes
 * - Gamepad 1 A : Re-check Chip ID & Firmware communication
 * - Gamepad 1 B : Soft-reset OctoQuad module (octoquad.resetEverything())
 */
@TeleOp(name = "OctoQuad Test", group = "Teleop")
public class OctoQuadTest extends LinearOpMode {

    private OctoQuad octoquad;
    private final OctoQuad.EncoderDataBlock encoderDataBlock = new OctoQuad.EncoderDataBlock();

    private int chipId = 0;
    private String firmwareVersion = "Unknown";
    private OctoQuad.I2cRecoveryMode recoveryMode = OctoQuad.I2cRecoveryMode.NONE;
    private boolean isConnected = false;

    private int successfulReadCount = 0;
    private int readErrorCount = 0;
    private String lastErrorMsg = "None";

    private boolean prevX = false;
    private boolean prevY = false;
    private boolean prevA = false;
    private boolean prevB = false;

    @Override
    public void runOpMode() {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        telemetry.setMsTransmissionInterval(50);

        telemetry.addLine("=== OCTOQUAD DIAGNOSTIC TEST ===");
        telemetry.addLine("Initializing OctoQuad...");
        telemetry.update();

        try {
            octoquad = hardwareMap.get(OctoQuad.class, "octoquad");
            checkConnectionStatus();
        } catch (Exception e) {
            telemetry.addLine("ERROR: 'octoquad' device not found in Robot Configuration!");
            telemetry.addLine("Check Robot Config -> I2C Bus -> Add OctoQuad named 'octoquad'");
            telemetry.addData("Exception", e.getMessage());
            telemetry.update();
        }

        telemetry.addLine("\nInitialization Complete.");
        if (!isConnected) {
            telemetry.addLine("WARNING: I2C Communication Issue Detected! (Chip ID: 0x0000)");
            telemetry.addLine("Check 4-pin I2C wiring and 5V power to OctoQuad.");
        }
        telemetry.addLine("Press START to run OctoQuad telemetry loop.");
        telemetry.update();

        waitForStart();

        ElapsedTime rateTimer = new ElapsedTime();
        int loopCounter = 0;
        double currentHz = 0.0;

        while (opModeIsActive()) {
            loopCounter++;
            if (rateTimer.seconds() >= 0.5) {
                currentHz = loopCounter / rateTimer.seconds();
                loopCounter = 0;
                rateTimer.reset();
            }

            // Handle Gamepad Controls (Edge-triggered)
            boolean pressX = gamepad1.x && !prevX;
            boolean pressY = gamepad1.y && !prevY;
            boolean pressA = gamepad1.a && !prevA;
            boolean pressB = gamepad1.b && !prevB;

            prevX = gamepad1.x;
            prevY = gamepad1.y;
            prevA = gamepad1.a;
            prevB = gamepad1.b;

            if (octoquad != null) {
                // Button X: Reset positions
                if (pressX) {
                    try {
                        octoquad.resetAllPositions();
                    } catch (Exception e) {
                        lastErrorMsg = "Reset Pos: " + e.getMessage();
                    }
                }

                // Button Y: Cycle I2C Recovery Modes
                if (pressY) {
                    try {
                        OctoQuad.I2cRecoveryMode[] modes = OctoQuad.I2cRecoveryMode.values();
                        int nextOrdinal = (recoveryMode.ordinal() + 1) % modes.length;
                        recoveryMode = modes[nextOrdinal];
                        octoquad.setI2cRecoveryMode(recoveryMode);
                    } catch (Exception e) {
                        lastErrorMsg = "Set RecMode: " + e.getMessage();
                    }
                }

                // Button A: Re-check Chip ID
                if (pressA) {
                    checkConnectionStatus();
                }

                // Button B: Reset Everything
                if (pressB) {
                    try {
                        octoquad.resetEverything();
                        checkConnectionStatus();
                    } catch (Exception e) {
                        lastErrorMsg = "ResetAll: " + e.getMessage();
                    }
                }

                // Read Encoder Data safely
                try {
                    octoquad.readAllEncoderData(encoderDataBlock);
                    successfulReadCount++;
                } catch (Exception e) {
                    readErrorCount++;
                    lastErrorMsg = e.getMessage() != null ? e.getMessage() : e.getClass().getSimpleName();
                }
            }

            // --- TELEMETRY DISPLAY ---
            telemetry.addLine("=== OCTOQUAD DIAGNOSTIC TEST ===");

            if (octoquad == null) {
                telemetry.addLine("STATUS: [CRITICAL] HardwareMap 'octoquad' NOT FOUND!");
            } else if (!isConnected) {
                telemetry.addLine("STATUS: [ERROR] I2C FAILURE - CHIP ID 0x0000 (Hardware ID 0)");
            } else {
                telemetry.addLine("STATUS: [OK] CONNECTED & COMMUNICATING");
            }

            telemetry.addData("Chip ID", String.format(Locale.US, "0x%04X (Dec: %d) [Expected: 0x%04X]", chipId, chipId, OctoQuad.OCTOQUAD_CHIP_ID));
            telemetry.addData("Firmware", firmwareVersion);
            telemetry.addData("I2C Rec Mode", recoveryMode != null ? recoveryMode.name() : "N/A");
            telemetry.addData("Loop Rate", String.format(Locale.US, "%.1f Hz", currentHz));
            telemetry.addData("I2C Reads", String.format(Locale.US, "OK: %d | Errors: %d", successfulReadCount, readErrorCount));

            if (!"None".equals(lastErrorMsg)) {
                telemetry.addData("Last Error", lastErrorMsg);
            }

            telemetry.addLine("\n--- ENCODER CHANNELS ---");
            if (encoderDataBlock.positions != null) {
                int[] pos = encoderDataBlock.positions;
                short[] vel = encoderDataBlock.velocities;

                for (int i = 0; i < Math.min(8, pos.length); i++) {
                    String label = "";
                    if (i == 0) label = " (X Pod / Fwd)";
                    else if (i == 1) label = " (Y Pod / Strafe)";

                    short v = (vel != null && i < vel.length) ? vel[i] : 0;
                    telemetry.addData(String.format(Locale.US, "Ch %d%s", i, label),
                            String.format(Locale.US, "Pos:%8d | Vel:%6d cps", pos[i], v));
                }
            } else {
                telemetry.addLine("No encoder data block available.");
            }

            telemetry.addLine("\n--- CONTROLS & TROUBLESHOOTING ---");
            telemetry.addLine("Gamepad 1 X : Reset Encoders to Zero");
            telemetry.addLine("Gamepad 1 Y : Cycle I2C Recovery Mode");
            telemetry.addLine("Gamepad 1 A : Re-check Connection / Chip ID");
            telemetry.addLine("Gamepad 1 B : Reset OctoQuad Module");

            if (!isConnected || readErrorCount > 0) {
                telemetry.addLine("\n--- I2C HARDWARE TROUBLESHOOTING TIPS ---");
                telemetry.addLine("1. Check 4-pin JST-PH cable between Expansion Hub & OctoQuad.");
                telemetry.addLine("2. Ensure OctoQuad 5V/3.3V power LED is ON.");
                telemetry.addLine("3. Verify SDA and SCL pins are not swapped or broken.");
                telemetry.addLine("4. Make sure no other device shares the same I2C address.");
            }

            telemetry.update();
        }
    }

    private void checkConnectionStatus() {
        if (octoquad == null) return;
        try {
            chipId = octoquad.getChipId();
            try {
                firmwareVersion = "" + octoquad.getFirmwareVersion();
            } catch (Exception e) {
                firmwareVersion = "Error reading version";
            }
            try {
                recoveryMode = octoquad.getI2cRecoveryMode();
            } catch (Exception e) {
                recoveryMode = OctoQuad.I2cRecoveryMode.NONE;
            }
            isConnected = (chipId == OctoQuad.OCTOQUAD_CHIP_ID);
        } catch (Exception e) {
            chipId = 0;
            firmwareVersion = "Unreachable";
            isConnected = false;
            lastErrorMsg = "Init check failed: " + e.getMessage();
        }
    }
}
