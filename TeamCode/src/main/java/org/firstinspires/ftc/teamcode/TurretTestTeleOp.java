package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.follower.Follower;

@TeleOp(name = "Turret Test", group = "Test")
public class TurretTestTeleOp extends OpMode {

    private Follower follower;
    private TurretAiming turretAiming;
    private boolean previousA = false;
    private boolean previousY = false;
    private boolean previousLB = false;
    private boolean previousRB = false;
    private boolean previousX = false;
    
    private enum AutoTuneState { INACTIVE, MOVING_TO_90, MOVING_TO_0, DONE }
    private AutoTuneState autoTuneState = AutoTuneState.INACTIVE;
    
    private long moveStartTime = 0;
    private double maxOvershoot = 0;
    private boolean crossedTarget = false;
    private int cycleCount = 0;

    @Override
    public void init() {
        Constants.loadRobotConfiguration();
        follower = Constants.create(hardwareMap);
        turretAiming = new TurretAiming(hardwareMap);
        telemetry.addLine("Turret Test Initialized");
    }

    @Override
    public void loop() {
        follower.update();
        
        boolean currentA = gamepad1.a;
        boolean currentY = gamepad1.y;
        boolean currentX = gamepad1.x;
        boolean currentLB = gamepad1.left_bumper;
        boolean currentRB = gamepad1.right_bumper;
        
        if (currentA && !previousA && !turretAiming.isCalibrating()) {
            turretAiming.startCalibration();
        }

        // Start auto tuning mode (LT and RT together)
        if (gamepad1.left_trigger > 0.5 && gamepad1.right_trigger > 0.5 && turretAiming.isCalibrated() && autoTuneState == AutoTuneState.INACTIVE) {
            autoTuneState = AutoTuneState.MOVING_TO_90;
            cycleCount = 0;
            moveStartTime = System.currentTimeMillis();
            maxOvershoot = 0;
            crossedTarget = false;
            turretAiming.setTargetAngle(90.0);
            
            // Give D a tiny kickstart if it's 0 to prevent issues multiplying it
            if (Constants.TurretTuning.turretD == 0) {
                Constants.TurretTuning.turretD = -0.0001;
            }
        }

        // Stop auto tuning mode manually (X button)
        if (currentX && !previousX) {
            if (autoTuneState != AutoTuneState.INACTIVE && autoTuneState != AutoTuneState.DONE) {
                autoTuneState = AutoTuneState.INACTIVE;
                turretAiming.setTargetAngle(0.0); // Reset to 0
            } else if (autoTuneState == AutoTuneState.DONE) {
                autoTuneState = AutoTuneState.INACTIVE; // Clear the DONE message
            } else {
                turretAiming.resetEncoder(); // Manual reset if not tuning
            }
        }

        if (autoTuneState == AutoTuneState.MOVING_TO_90 || autoTuneState == AutoTuneState.MOVING_TO_0) {
            double currentAngle = turretAiming.getAngleDegrees();
            
            // Check if we crossed target
            if (autoTuneState == AutoTuneState.MOVING_TO_90 && currentAngle >= 90.0) crossedTarget = true;
            if (autoTuneState == AutoTuneState.MOVING_TO_0 && currentAngle <= 0.0) crossedTarget = true;
            
            // Record overshoot
            if (crossedTarget) {
                double overshoot = (autoTuneState == AutoTuneState.MOVING_TO_90) ? (currentAngle - 90.0) : (0.0 - currentAngle);
                if (overshoot > maxOvershoot) {
                    maxOvershoot = overshoot;
                }
            }
            
            // Check if settled (1.5 seconds have passed per move)
            if (System.currentTimeMillis() - moveStartTime > 1500) {
                
                if (!crossedTarget) {
                    // Didn't reach target. Increase P moderately, decrease D.
                    Constants.TurretTuning.turretP *= 1.05; 
                    Constants.TurretTuning.turretD *= 0.90;
                } else {
                    if (maxOvershoot > 3.0) {
                        // Too much overshoot. Increase D, reduce P.
                        Constants.TurretTuning.turretD *= 1.10; 
                        Constants.TurretTuning.turretP *= 0.90; 
                    } else if (maxOvershoot > 1.0) {
                        // Moderate overshoot, slight D bump
                        Constants.TurretTuning.turretD *= 1.05;
                    } else if (maxOvershoot < 0.5) {
                        // Very little overshoot, we can afford a tiny bit more P
                        Constants.TurretTuning.turretP *= 1.02; 
                    }
                }
                
                // SAFETY LIMITS: Clamp P and D to safe boundaries (Values are negative!)
                // P must not exceed -0.04 (too violent) and not be less than -0.005 (too weak)
                Constants.TurretTuning.turretP = Math.max(-0.04, Math.min(-0.005, Constants.TurretTuning.turretP));
                // D must not exceed -0.0008 (causes violent shaking due to dt noise) and not be positive
                Constants.TurretTuning.turretD = Math.max(-0.0008, Math.min(0.0, Constants.TurretTuning.turretD));
                
                // Move to next step
                if (autoTuneState == AutoTuneState.MOVING_TO_90) {
                    autoTuneState = AutoTuneState.MOVING_TO_0;
                    turretAiming.setTargetAngle(0.0);
                } else {
                    autoTuneState = AutoTuneState.MOVING_TO_90;
                    turretAiming.setTargetAngle(90.0);
                    cycleCount++;
                }
                
                moveStartTime = System.currentTimeMillis();
                maxOvershoot = 0;
                crossedTarget = false;
                
                if (cycleCount >= 8) { // 8 full cycles (16 total moves)
                    autoTuneState = AutoTuneState.DONE;
                    turretAiming.setTargetAngle(0.0);
                    Constants.TurretTuning.save();
                }
            }
        } else if (turretAiming.isCalibrated() && !turretAiming.isCalibrating()) {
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
        previousX = currentX;
        previousLB = currentLB;
        previousRB = currentRB;

        // Only allow manual control if not currently calibrating and not tuning
        if (!turretAiming.isCalibrating() && autoTuneState != AutoTuneState.MOVING_TO_90 && autoTuneState != AutoTuneState.MOVING_TO_0) {
            double power;
            if (gamepad1.dpad_left) {
                power = Constants.Turret.TURRET_POWER;
                turretAiming.setPower(power);
            } else if (gamepad1.dpad_right) {
                power = -Constants.Turret.TURRET_POWER;
                turretAiming.setPower(power);
            } else if (turretAiming.isCalibrated()) {
                // If not pressing manual control buttons, just auto-aim continuously
                turretAiming.aimAtTarget(follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
            }
        }
        
        turretAiming.update();

        telemetry.addData("Turret State", turretAiming.getState());
        telemetry.addData("Turret Angle (deg)", "%.2f", turretAiming.getAngleDegrees());
        if (turretAiming.getState() == TurretAiming.TurretState.PID_HOLD) {
            telemetry.addData("Target Angle (deg)", "%.2f", turretAiming.getTargetAngle());
            telemetry.addData("Error (deg)", "%.2f", turretAiming.getTargetAngle() - turretAiming.getAngleDegrees());
        }
        telemetry.addData("Turret Position (ticks)", turretAiming.getCurrentPosition());
        
        telemetry.addLine("\n--- AUTO TUNING ---");
        telemetry.addData("Status", autoTuneState.toString());
        if (autoTuneState == AutoTuneState.MOVING_TO_90 || autoTuneState == AutoTuneState.MOVING_TO_0) {
            telemetry.addLine("Gradient Descent Tuning in progress... (Press X to cancel)");
            telemetry.addData("Cycle", cycleCount + " / 8");
            telemetry.addData("Max Overshoot", "%.2f deg", maxOvershoot);
            telemetry.addData("Current P", "%.5f", Constants.TurretTuning.turretP);
            telemetry.addData("Current D", "%.5f", Constants.TurretTuning.turretD);
        } else if (autoTuneState == AutoTuneState.DONE) {
            telemetry.addLine("Tuning Complete & Saved! (Press X to clear)");
            telemetry.addData("New P", "%.5f", Constants.TurretTuning.turretP);
            telemetry.addData("New I", "%.5f", Constants.TurretTuning.turretI);
            telemetry.addData("New D", "%.5f", Constants.TurretTuning.turretD);
        } else {
            telemetry.addLine("Press LT + RT to start Auto-Tune (0 to 90 deg).");
            telemetry.addLine("Press A to Auto-Calibrate origin.");
            telemetry.addLine("Hold D-Pad Left/Right to manually rotate.");
            telemetry.addLine("Press LB/RB for -10 / +10 deg, Y for 0 deg.");
            telemetry.addLine("Press X to manually reset angle to 0.");
        }
        
        telemetry.update();
    }
}