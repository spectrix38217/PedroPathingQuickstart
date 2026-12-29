package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Constants;

public class TurretAiming {
    
    private DcMotorEx turretMotor;
    private DcMotorEx turretEncoder;
    private DigitalChannel switch1;
    private DigitalChannel switch2;
    private int encoderOffset = 0;
    private boolean isCalibrated = false;
    
    public enum TurretState {
        IDLE,
        CALIBRATING_FIND_SWITCH,
        CALIBRATING_GOTO_ZERO,
        PID_HOLD
    }
    private TurretState state = TurretState.IDLE;
    
    private double targetAngle = 0;
    private double integralSum = 0;
    private double lastAngle = 0;
    private long lastTime = 0;

    // Motor is goBILDA 435 RPM: 384.5 PPR
    // External gearing: Motor has 17 tooth pinion, Turret has 73 teeth.
    public static final double TICKS_PER_MOTOR_REV = 384.5;
    public static final double GEAR_RATIO = 73.0 / 17.0;
    public static final double TICKS_PER_TURRET_REV = TICKS_PER_MOTOR_REV * GEAR_RATIO;
    public static final double TICKS_PER_DEGREE = TICKS_PER_TURRET_REV / 360.0;
    
    public TurretAiming(HardwareMap hardwareMap) {
        Constants.TurretTuning.load();
        turretMotor = hardwareMap.get(DcMotorEx.class, Constants.Turret.TURRET_NAME);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        
        // Read the encoder from the frontLeft port on Hub 1
        turretEncoder = hardwareMap.get(DcMotorEx.class, "frontLeft");
        encoderOffset = turretEncoder.getCurrentPosition();
        
        switch1 = hardwareMap.get(DigitalChannel.class, Constants.Turret.SWITCH1_NAME);
        switch1.setMode(DigitalChannel.Mode.INPUT);
        
        switch2 = hardwareMap.get(DigitalChannel.class, Constants.Turret.SWITCH2_NAME);
        switch2.setMode(DigitalChannel.Mode.INPUT);
        
        // Preserve calibration across OpModes (Auto to TeleOp handoff)
        if (OpModeStorage.turretCalibrated) {
            this.encoderOffset = OpModeStorage.turretEncoderOffset;
            this.isCalibrated = true;
            setTargetAngle(getAngleDegrees());
        } else {
            startCalibration();
        }
    }
    
    public void setPower(double power) {
        if (Math.abs(power) > 0.01) {
            double currentAngle = getAngleDegrees();
            
            // Enforce CCW hard stop
            if (currentAngle <= Constants.Turret.TURRET_MIN_ANGLE && power > 0) {
                // Instead of just coasting (which causes momentum overshoot to -89),
                // actively lock it at the exact limit using PID!
                setTargetAngle(Constants.Turret.TURRET_MIN_ANGLE);
                return; 
            }
            
            // Enforce CW hard stop
            if (currentAngle >= Constants.Turret.TURRET_MAX_ANGLE && power < 0) {
                setTargetAngle(Constants.Turret.TURRET_MAX_ANGLE);
                return;
            }
            
            // Driver provides manual input in a safe direction, override PID hold
            state = TurretState.IDLE;
            turretMotor.setPower(power);
            
        } else {
            // Driver released manual control
            if (state == TurretState.IDLE) {
                if (isCalibrated) {
                    double lockedAngle = getAngleDegrees();
                    // Clamp the angle we lock onto
                    lockedAngle = Math.max(Constants.Turret.TURRET_MIN_ANGLE, Math.min(Constants.Turret.TURRET_MAX_ANGLE, lockedAngle));
                    setTargetAngle(lockedAngle); // Lock in place!
                } else {
                    turretMotor.setPower(0);
                }
            }
        }
    }
    
    public double getAngleDegrees() {
        // We DO NOT normalize this angle with modulo/wrapping (e.g. +/- 180).
        // Because this turret has physical hard stops, we must treat it mathematically 
        // as a linear axis. If we cross 180 into 181, it must read 181 so the MAX_ANGLE 
        // hard stop (177) knows we went too far and forces us back.
        return getCurrentPosition() / TICKS_PER_DEGREE;
    }
    
    public void resetEncoder() {
        encoderOffset = turretEncoder.getCurrentPosition();
        isCalibrated = true;
        OpModeStorage.turretCalibrated = true;
        OpModeStorage.turretEncoderOffset = encoderOffset;
    }
    
    public boolean isCalibrated() {
        return isCalibrated;
    }
    
    public boolean getSwitch1State() {
        return switch1.getState();
    }
    
    public boolean getSwitch2State() {
        return switch2.getState();
    }
    
    public int getCurrentPosition() {
        return turretEncoder.getCurrentPosition() - encoderOffset;
    }
    
    public void startCalibration() {
        state = TurretState.CALIBRATING_FIND_SWITCH;
    }
    
    public boolean isCalibrating() {
        return state == TurretState.CALIBRATING_FIND_SWITCH || state == TurretState.CALIBRATING_GOTO_ZERO;
    }
    
    public TurretState getState() {
        return state;
    }
    
    public void setTargetAngle(double angle) {
        // Normalize requested angle to [-180, 180]
        while (angle > 180.0) angle -= 360.0;
        while (angle < -180.0) angle += 360.0;
        
        // Clamp strictly to our physical limits
        this.targetAngle = Math.max(Constants.Turret.TURRET_MIN_ANGLE, Math.min(Constants.Turret.TURRET_MAX_ANGLE, angle));
        
        if (this.state != TurretState.PID_HOLD) {
            this.integralSum = 0;
            this.lastAngle = getAngleDegrees();
            this.lastTime = System.currentTimeMillis();
            this.state = TurretState.PID_HOLD;
        }
    }
    
    public double getTargetAngle() {
        return targetAngle;
    }
    
    public void aimAtTarget(double robotPoseX, double robotPoseY, double robotHeadingDegrees) {
        double turretRelativeAngleDegrees = TurretAutoAim.getTargetAngleDegrees(robotPoseX, robotPoseY, robotHeadingDegrees);
        
        // Check dead zones / physical limits
        if (turretRelativeAngleDegrees >= Constants.Turret.TURRET_MIN_ANGLE && 
            turretRelativeAngleDegrees <= Constants.Turret.TURRET_MAX_ANGLE) {
            setTargetAngle(turretRelativeAngleDegrees);
        } else {
            // Keep last position by either doing nothing or locking to current angle if idle
            if (state != TurretState.PID_HOLD) {
                setTargetAngle(getAngleDegrees());
            }
        }
    }
    
    public void stopAiming() {
        this.state = TurretState.IDLE;
        turretMotor.setPower(0);
    }
    
    public void update() {
        switch (state) {
            case CALIBRATING_FIND_SWITCH:
                // Switch 1 goes from true to false (pressed)
                if (!getSwitch1State()) {
                    // We hit the physical switch (e.g. -87.5 degrees CCW)
                    double currentRaw = turretEncoder.getCurrentPosition();
                    // Map this exact raw position to our hardware switch angle!
                    encoderOffset = (int)(currentRaw - (Constants.Turret.TURRET_SWITCH_ANGLE * TICKS_PER_DEGREE));
                    isCalibrated = true;
                    
                    // Save to global storage so subsequent OpModes skip re-calibration
                    OpModeStorage.turretCalibrated = true;
                    OpModeStorage.turretEncoderOffset = encoderOffset;
                    
                    // Go straight to PID_HOLD at current angle without wasting time driving to 0
                    setTargetAngle(getAngleDegrees());
                } else {
                    turretMotor.setPower(Constants.Turret.TURRET_CALIBRATION_POWER); // Rotate CCW
                }
                break;
                
            case CALIBRATING_GOTO_ZERO:
                double currentAngle = getAngleDegrees();
                double error = 0.0 - currentAngle;
                
                // If we are within 1 degree of 0, stop
                if (Math.abs(error) < 1.0) {
                    turretMotor.setPower(0);
                    setTargetAngle(0.0); // Switch to PID_HOLD at 0.0
                } else {
                    // Rotate back to 0. Since we are at -90, error is +90.
                    // To rotate CW, power should be negative.
                    double pGain = -0.015;
                    double power = error * pGain;
                    // Clamp power to prevent violent movements
                    power = Math.max(-Constants.Turret.TURRET_POWER, Math.min(Constants.Turret.TURRET_POWER, power));
                    turretMotor.setPower(power);
                }
                break;
                
            case IDLE:
                // Do nothing here, allow manual setPower() control from OpMode
                break;
                
            case PID_HOLD:
                long currentTime = System.currentTimeMillis();
                double dt = (currentTime - lastTime) / 1000.0;
                if (dt <= 0) dt = 0.001; // Prevent divide by zero
                
                double currentAnglePID = getAngleDegrees();
                double errorPID = targetAngle - currentAnglePID;
                
                integralSum += errorPID * dt;
                // Anti-windup cap for integral
                integralSum = Math.max(-1000, Math.min(1000, integralSum));
                
                // Derivative-on-Measurement: Damps physical velocity, immune to setpoint changes or target angle shifts
                double derivative = -(currentAnglePID - lastAngle) / dt;
                
                double pPower = errorPID * Constants.TurretTuning.turretP;
                double iPower = integralSum * Constants.TurretTuning.turretI;
                double dPower = derivative * Constants.TurretTuning.turretD;
                double fPower = targetAngle * Constants.TurretTuning.turretF;
                
                double totalPower = pPower + iPower + dPower + fPower;
                
                // Clamp PID power to our max TURRET_MAX_PID_POWER config
                totalPower = Math.max(-Constants.Turret.TURRET_MAX_PID_POWER, Math.min(Constants.Turret.TURRET_MAX_PID_POWER, totalPower));
                
                turretMotor.setPower(totalPower);
                
                lastAngle = currentAnglePID;
                lastTime = currentTime;
                break;
        }
    }
}