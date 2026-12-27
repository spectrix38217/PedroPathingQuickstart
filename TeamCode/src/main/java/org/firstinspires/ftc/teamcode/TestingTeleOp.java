package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name="Testing TeleOp (Freewheel)", group="Testing")
public class TestingTeleOp extends SpectrixTeleOp {
    
    @Override
    public void init() {
        // Run standard SpectrixTeleOp initialization (handles both Johnbot & Tuffbot)
        super.init();
        
        // Disable joystick driving and automated driving
        driveEnabled = false;
        
        // Force drivetrain motors to coast (FLOAT) so the robot can be easily pushed by hand
        // (PedroPathing normally sets them to BRAKE when not receiving input)
        for (DcMotor motor : hardwareMap.getAll(DcMotor.class)) {
            // Only float drivetrain motors to preserve mechanism safety
            if (motor.getDeviceName().contains("front") || motor.getDeviceName().contains("back")) {
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            }
        }
    }
}