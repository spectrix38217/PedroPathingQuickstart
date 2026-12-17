package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class TuffbotMechanism {

    public enum State {
        IDLE,
        INTAKE,
        INTAKE_REVERSE,
        OUTTAKE,
        SHOOTING
    }

    private State currentState = State.IDLE;
    private final Servo stopper;
    private final CRServo feeder;
    private final DcMotorEx transfer;
    private final DcMotorEx shooter;
    private final DcMotorEx shooter2;
    private final DcMotorEx turret;
    
    private final DigitalChannel switch1;
    private final DigitalChannel switch2;

    private boolean isStopperOpen = false;

    private double batteryVoltage = 12.5;

    // Shooter RPM Targets & State
    private double targetShootRpm = Constants.Motors.SHOOTER_SHOOT_RPM;
    private double targetIdleRpm = Constants.Motors.SHOOTER_IDLE_RPM;
    private double targetShooterRpm = Constants.Motors.SHOOTER_IDLE_RPM;
    private double currentShooterRpm = 0.0;
    private Double autoAimRpmOverride = null;

    private boolean forceFeedOverride = false;
    private boolean feederReady = false;
    private boolean initialRampUpCompleted = false;

    private final ElapsedTime shootingTimer = new ElapsedTime();
    private final ElapsedTime feederTimer = new ElapsedTime();
    private final ElapsedTime rpmCalcTimer = new ElapsedTime();

    private double lastShooterTicks = 0;
    
    // Recovery & Drop tracking
    private boolean inRecovery = false;
    private double peakRpm = 0.0;

    // PIDF states
    private double integralRpmError = 0.0;
    private double previousRpmError = 0.0;

    public TuffbotMechanism(HardwareMap hardwareMap) {
        Constants.ShooterTuning.load();

        stopper = hardwareMap.get(Servo.class, Constants.Servos.STOPPER_NAME);
        feeder = hardwareMap.get(CRServo.class, Constants.Servos.FEEDER_NAME);
        transfer = hardwareMap.get(DcMotorEx.class, Constants.Motors.TRANSFER_NAME);
        shooter = hardwareMap.get(DcMotorEx.class, Constants.Motors.SHOOTER_NAME);
        shooter2 = hardwareMap.get(DcMotorEx.class, Constants.Motors.SHOOTER2_NAME);
        turret = hardwareMap.get(DcMotorEx.class, Constants.TuffbotHardware.TURRET_NAME);
        
        switch1 = hardwareMap.get(DigitalChannel.class, Constants.TuffbotHardware.SWITCH1_NAME);
        switch2 = hardwareMap.get(DigitalChannel.class, Constants.TuffbotHardware.SWITCH2_NAME);
        switch1.setMode(DigitalChannel.Mode.INPUT);
        switch2.setMode(DigitalChannel.Mode.INPUT);

        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter2.setDirection(DcMotor.Direction.REVERSE);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        closeStopper();
        feeder.setPower(Constants.Servos.FEEDER_HOLD_POWER);
        transfer.setPower(Constants.Motors.TRANSFER_STOP_POWER);

        rpmCalcTimer.reset();
    }

    public void setTurretPower(double power) {
        turret.setPower(power);
    }
    
    public void turnTurretClockwise() {
        turret.setPower(Constants.TuffbotHardware.TURRET_POWER);
    }
    
    public void turnTurretCounterClockwise() {
        turret.setPower(-Constants.TuffbotHardware.TURRET_POWER);
    }
    
    public void stopTurret() {
        turret.setPower(0);
    }
    
    public boolean getSwitch1State() {
        return switch1.getState();
    }
    
    public boolean getSwitch2State() {
        return switch2.getState();
    }

    public void toggleIntake() {
        if (currentState == State.INTAKE) idle();
        else {
            currentState = State.INTAKE;
            feederReady = false;
        }
    }

    public void toggleReverseIntake() {
        if (currentState == State.INTAKE_REVERSE) idle();
        else {
            currentState = State.INTAKE_REVERSE;
            feederReady = false;
        }
    }

    public void outtake() {
        currentState = State.OUTTAKE;
        feederReady = false;
    }

    public void shoot() {
        if (currentState != State.SHOOTING) {
            currentState = State.SHOOTING;
            shootingTimer.reset();
            feederReady = false;
            initialRampUpCompleted = false;
            inRecovery = false;
            peakRpm = currentShooterRpm;
            integralRpmError = 0.0; 
        }
    }

    public void idle() {
        currentState = State.IDLE;
        feederReady = false;
        closeStopper();
    }

    public void setForceFeedOverride(boolean override) {
        this.forceFeedOverride = override;
        if (!override && currentState != State.SHOOTING) {
            feederReady = false;
        }
    }

    public void update() {
        switch (currentState) {
            case INTAKE:
                closeStopper();
                setShooterSpeed(targetIdleRpm);
                transfer.setPower(Constants.Motors.TRANSFER_INTAKE_POWER);
                feeder.setPower(Constants.Servos.FEEDER_HOLD_POWER);
                break;

            case INTAKE_REVERSE:
            case OUTTAKE:
                closeStopper();
                setShooterSpeed(targetIdleRpm);
                transfer.setPower(Constants.Motors.TRANSFER_OUTTAKE_POWER);
                feeder.setPower(Constants.Servos.FEEDER_HOLD_POWER);
                break;

            case SHOOTING:
                double activeShootRpm = (autoAimRpmOverride != null) ? autoAimRpmOverride : targetShootRpm;
                setShooterSpeed(activeShootRpm);

                double absRpmError = Math.abs(currentShooterRpm - activeShootRpm);
                
                if (!initialRampUpCompleted && currentShooterRpm >= activeShootRpm - 15.0) {
                    initialRampUpCompleted = true;
                }

                double lowerBoundTolerance = feederReady ? 200.0 : Constants.Motors.SHOOTER_RPM_TOLERANCE;
                boolean atSpeed = (currentShooterRpm >= activeShootRpm - lowerBoundTolerance) 
                               && (currentShooterRpm <= activeShootRpm + 300.0);

                if (!feederReady) {
                    double timeSincePause = shootingTimer.seconds();
                    double dynamicTimeout = Constants.Motors.SHOOTER_RAMP_TIMEOUT_SEC + Math.max(0.0, (activeShootRpm - 4300.0) * 0.001);
                    boolean recoveryTimeout = (timeSincePause >= dynamicTimeout);

                    if (atSpeed || recoveryTimeout || forceFeedOverride) {
                        feederReady = true;
                        feederTimer.reset();
                    }
                }

                boolean shouldFeed = forceFeedOverride || (feederReady && atSpeed);

                if (shouldFeed) {
                    openStopper();
                    
                    double voltageRatio = Math.max(0.0, Math.min(1.0, (batteryVoltage - Constants.BATTERY_LOW_VOLTAGE) / (Constants.BATTERY_FULL_VOLTAGE - Constants.BATTERY_LOW_VOLTAGE)));
                    double dynamicFeederPower = Constants.Servos.FEEDER_SHOOT_POWER_MIN 
                            + voltageRatio * (Constants.Servos.FEEDER_SHOOT_POWER_MAX - Constants.Servos.FEEDER_SHOOT_POWER_MIN);
                    
                    double lowerBound = Math.min(Constants.Servos.FEEDER_SHOOT_POWER_MAX, Constants.Servos.FEEDER_SHOOT_POWER_MIN);
                    double upperBound = Math.max(Constants.Servos.FEEDER_SHOOT_POWER_MAX, Constants.Servos.FEEDER_SHOOT_POWER_MIN);
                    dynamicFeederPower = Math.max(lowerBound, Math.min(upperBound, dynamicFeederPower));
                    
                    feeder.setPower(dynamicFeederPower);

                    if (feederTimer.seconds() >= Constants.Motors.SHOOTER_TRANSFER_DELAY_SEC) {
                        transfer.setPower(Constants.Motors.TRANSFER_SHOOTING_POWER);
                    } else {
                        transfer.setPower(Constants.Motors.TRANSFER_STOP_POWER);
                    }
                } else {
                    closeStopper();
                    feeder.setPower(Constants.Servos.FEEDER_HOLD_POWER);
                    transfer.setPower(Constants.Motors.TRANSFER_SHOOTING_POWER);
                    
                    if (feederReady && !atSpeed) {
                        shootingTimer.reset();
                        feederReady = false;
                    }
                }
                break;

            case IDLE:
            default:
                closeStopper();
                setShooterSpeed(targetIdleRpm);
                transfer.setPower(Constants.Motors.TRANSFER_STOP_POWER);
                feeder.setPower(Constants.Servos.FEEDER_HOLD_POWER);
                break;
        }

        updateShooterSpeed();
    }

    private void updateShooterSpeed() {
        double currentTicks = shooter.getCurrentPosition();
        double dt = rpmCalcTimer.seconds();
        
        if (dt <= 0.001) return;

        double deltaTicks = currentTicks - lastShooterTicks;
        double ticksPerSec = deltaTicks / dt;
        double rawRpm = (ticksPerSec * 60.0) / Constants.Motors.SHOOTER_TICKS_PER_REV;

        currentShooterRpm = (currentShooterRpm * (1.0 - Constants.Motors.SHOOTER_FILTER_ALPHA))
                          + (rawRpm * Constants.Motors.SHOOTER_FILTER_ALPHA);

        double rpmError = targetShooterRpm - currentShooterRpm;

        double voltageScale = (batteryVoltage > 8.0) ? (Constants.BATTERY_NOMINAL_VOLTAGE / batteryVoltage) : 1.0;
        double ffPower = (targetShooterRpm * Constants.ShooterTuning.shooterFF) * voltageScale;

        double pOutput = rpmError * Constants.ShooterTuning.shooterP;

        if (Math.abs(rpmError) < 250.0) {
            integralRpmError += rpmError * dt;
            double maxIntegralOutput = 0.45;
            double iOutput = integralRpmError * Constants.ShooterTuning.shooterI;
            if (iOutput > maxIntegralOutput) {
                integralRpmError = maxIntegralOutput / Constants.ShooterTuning.shooterI;
            } else if (iOutput < -maxIntegralOutput) {
                integralRpmError = -maxIntegralOutput / Constants.ShooterTuning.shooterI;
            }
        } else {
            integralRpmError = 0.0;
        }
        double iOutput = integralRpmError * Constants.ShooterTuning.shooterI;

        double dRpm = (rpmError - previousRpmError) / dt;
        double dOutput = dRpm * Constants.ShooterTuning.shooterD;

        if (Constants.ShooterTuning.ENABLE_ADAPTIVE_TUNING && currentState == State.SHOOTING && initialRampUpCompleted) {
            if (currentShooterRpm > peakRpm && !inRecovery) {
                peakRpm = currentShooterRpm;
            }
            
            if (!inRecovery && (feederReady || forceFeedOverride) && (peakRpm - currentShooterRpm > 60.0) && dRpm < -300.0) {
                inRecovery = true;
                double dropMagnitude = peakRpm - currentShooterRpm;
                
                if (dropMagnitude > 150.0) {
                    Constants.ShooterTuning.shooterD += 0.000005;
                } else if (dropMagnitude < 80.0) {
                    Constants.ShooterTuning.shooterP += 0.000002;
                }
            } else if (inRecovery && currentShooterRpm >= targetShooterRpm - 20.0) {
                inRecovery = false;
                peakRpm = currentShooterRpm;
            }
            
            if (currentShooterRpm > targetShooterRpm + 80.0) {
                Constants.ShooterTuning.shooterP = Math.max(0.00005, Constants.ShooterTuning.shooterP - 0.000005);
            }
        }

        double totalPower = ffPower + pOutput + iOutput + dOutput;
        totalPower = Math.max(0.0, Math.min(1.0, totalPower));

        if (targetShooterRpm <= 0.0) totalPower = 0.0;

        shooter.setPower(totalPower);
        shooter2.setPower(totalPower);

        previousRpmError = rpmError;
        lastShooterTicks = currentTicks;
        rpmCalcTimer.reset();
    }

    private void setShooterSpeed(double rpm) {
        this.targetShooterRpm = rpm;
    }

    private void openStopper() {
        stopper.setPosition(Constants.Servos.STOPPER_OPEN_POS);
        isStopperOpen = true;
    }

    private void closeStopper() {
        stopper.setPosition(Constants.Servos.STOPPER_CLOSED_POS);
        isStopperOpen = false;
    }

    public void adjustShooterRpm(double delta) {
        if (currentState == State.SHOOTING) {
            targetShootRpm += delta;
            targetShootRpm = Math.max(0, Math.min(Constants.Motors.SHOOTER_MAX_RPM, targetShootRpm));
        } else {
            targetIdleRpm += delta;
            targetIdleRpm = Math.max(0, Math.min(Constants.Motors.SHOOTER_MAX_RPM, targetIdleRpm));
        }
    }

    public void setAutoAimRpmOverride(Double autoAimRpm) {
        this.autoAimRpmOverride = autoAimRpm;
    }

    public double getCurrentShooterRpm() { return currentShooterRpm; }
    public double getTargetShootRpm() { return targetShootRpm; }
    public State getCurrentState() { return currentState; }
    public boolean isStopperOpen() { return isStopperOpen; }
    public boolean isFeederReady() { return feederReady; }
    public double getFeederPower() { return feeder.getPower(); }
    public double getTurretPosition() { return turret.getCurrentPosition(); }
    public void setBatteryVoltage(double voltage) { this.batteryVoltage = voltage; }
    public double getBatteryVoltage() { return batteryVoltage; }
}
