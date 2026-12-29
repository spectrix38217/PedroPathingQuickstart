package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Turret Test", group = "Test")
public class TurretTestTeleOp extends OpMode {

    private TurretAiming turretAiming;
    private boolean previousA = false;
    private boolean previousY = false;
    private boolean previousLB = false;
    private boolean previousRB = false;

    @Override
    public void init() {
        Constants.loadRobotConfiguration();
        turretAiming = new TurretAiming(hardwareMap);
        telemetry.addLine("Turret Test Initialized");
    }

    @Override
    public void loop() {
        boolean currentA = gamepad1.a;
        boolean currentY = gamepad1.y;
        boolean currentLB = gamepad1.left_bumper;
        boolean currentRB = gamepad1.right_bumper;
        
        if (currentA && !previousA && !turretAiming.isCalibrating()) {
            turretAiming.startCalibration();
        }
        previousA = currentA;

        if (gamepad1.x) {
            turretAiming.resetEncoder(); // This also flags as calibrated
        }

        if (turretAiming.isCalibrated() && !turretAiming.isCalibrating()) {
            if (currentY && !previousY) {
                turretAiming.setTargetAngle(0);
            }
            if (currentLB && !previousLB) {
                double baseAngle = (turretAiming.getState() == TurretAiming.TurretState.PID_HOLD) ? turretAiming.getTargetAngle() : turretAiming.getAngleDegrees();
                turretAiming.setTargetAngle(baseAngle - 10);
            }
            if (currentRB && !previousRB) {
                double baseAngle = (turretAiming.getState() == TurretAiming.TurretState.PID_HOLD) ? turretAiming.getTargetAngle() : turretAiming.getAngleDegrees();
                turretAiming.setTargetAngle(baseAngle + 10);
            }
        }
        
        previousA = currentA;
        previousY = currentY;
        previousLB = currentLB;
        previousRB = currentRB;

        // Only allow manual control if not currently calibrating
        if (!turretAiming.isCalibrating()) {
            double power = 0;
            if (gamepad1.dpad_left) {
                power = Constants.Turret.TURRET_POWER;
            } else if (gamepad1.dpad_right) {
                power = -Constants.Turret.TURRET_POWER;
            }
            turretAiming.setPower(power);
        }
        
        turretAiming.update();

        telemetry.addData("Turret State", turretAiming.getState());
        telemetry.addData("Turret Angle (deg)", "%.2f", turretAiming.getAngleDegrees());
        telemetry.addData("Turret Position (ticks)", turretAiming.getCurrentPosition());
        telemetry.addData("Switch 1", turretAiming.getSwitch1State());
        telemetry.addData("Switch 2", turretAiming.getSwitch2State());
        
        telemetry.addLine("Press A to Auto-Calibrate origin.");
        telemetry.addLine("Hold D-Pad Left/Right to manually rotate.");
        telemetry.addLine("Press X to manually reset angle to 0.");
        
        telemetry.update();
    }
}