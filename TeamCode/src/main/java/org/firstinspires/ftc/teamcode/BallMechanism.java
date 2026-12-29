package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.ftccommon.configuration.RobotConfigFileManager;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Locale;

/**
 * BallMechanism - Encapsulates mechanism servos, motors, and state machine:
 * - "barLeft" & "barRight" (Servos in servo mode for flower ball release)
 * - "stopper" (Servo to hold/release balls before shooter flywheel)
 * - "feeder" (CRServo in continuous mode for feeding shooter)
 * - "transfer" (DcMotor for intake & outtake transfer)
 * - "shooter" (DcMotorEx with encoder for high-speed shooter flywheel control)
 * - "shooter2" (DcMotorEx dual motor on Expansion Hub 2 port 1 running at same power without encoder)
 */
@SuppressWarnings("unused")
public class BallMechanism {

    public enum State {
        IDLE,           // Shooter @ IDLE RPM, Feeder @ 0, Transfer @ 0, Stopper CLOSED (0.3)
        INTAKE,         // Shooter @ 0 RPM, Feeder @ 0, Transfer @ 0.7, Stopper CLOSED (0.3)
        INTAKE_REVERSE, // Shooter @ IDLE RPM, Feeder @ 0, Transfer @ -0.6, Stopper CLOSED (0.3)
        OUTTAKE,        // Shooter @ IDLE RPM, Feeder @ 0, Transfer @ -0.6, Stopper CLOSED (0.3)
        SHOOTING        // Shooter @ 4250 RPM target, Stopper OPEN (0.5) when at speed, Feeder @ -0.6, Transfer @ 1.0
    }

    private Servo barLeft;
    private Servo barRight;
    private final Servo stopper;
    private final CRServo feeder;
    private final DcMotor transfer;
    private final DcMotorEx shooter;
    private DcMotorEx shooter2;
    private RgbLight rgbLight;

    // Tuffbot specific
    private DcMotorEx turret;
    private DigitalChannel switch1;
    private DigitalChannel switch2;
    public final boolean isTuffbot;

    private State currentState = State.IDLE;
    private boolean barIsDown = false;

    private double batteryVoltage = 12.5;
    private ShooterLogger shooterLogger;

    private double targetShootRpm = Constants.Motors.SHOOTER_SHOOT_RPM;
    private final double targetIdleRpm = Constants.Motors.SHOOTER_IDLE_RPM;
    private double targetShooterRpm = Constants.Motors.SHOOTER_IDLE_RPM;
    private double currentShooterRpm = 0.0;
    private double shooterPower = 0.0;
    private double integralRpmError = 0.0;
    private double lastRpmTarget = 0.0;
    private double lastShooterRpm = 0.0;
    private final ElapsedTime pidTimer = new ElapsedTime();

    private boolean feederReady = false;
    private boolean forceFeedOverride = false;
    private boolean initialRampUpCompleted = false;
    private final ElapsedTime shootingTimer = new ElapsedTime();
    private final ElapsedTime feederTimer = new ElapsedTime();

    // Adaptive Tuning Metrics
    private double lastDropRpm = 0.0;
    private double lastRecoveryTimeSec = 0.0;
    private double lastInterShotIntervalSec = 0.0;
    private int ballsShotCount = 0;
    
    private boolean inRecovery = false;
    private double tContact = 0.0;
    private double tLastContact = 0.0;
    private double firstShotTime = 0.0;
    private double rpmMin = 0.0;
    private double peakRpm = 0.0;
    
    // Burst Statistics Tracker
    public static final int MAX_TRACKED_SHOTS = 10;
    private double[] trackedShotRpm = new double[MAX_TRACKED_SHOTS];
    private double[] trackedShotPower = new double[MAX_TRACKED_SHOTS];
    private double[] trackedShotDrop = new double[MAX_TRACKED_SHOTS];
    private double[] trackedShotInterval = new double[MAX_TRACKED_SHOTS];
    private double powerAtPeakRpm = 0.0;

    public BallMechanism(HardwareMap hardwareMap) {
        Constants.ShooterTuning.load();
        Constants.FeedTuning.load();
        
        RobotConfigFileManager configFileManager = new RobotConfigFileManager();
        String configName = configFileManager.getActiveConfig().getName().toLowerCase();
        isTuffbot = configName.contains("tuffbot");

        stopper = hardwareMap.get(Servo.class, Constants.Servos.STOPPER_NAME);
        feeder = hardwareMap.get(CRServo.class, Constants.Servos.FEEDER_NAME);
        transfer = hardwareMap.get(DcMotor.class, Constants.Motors.TRANSFER_NAME);
        shooter = hardwareMap.get(DcMotorEx.class, Constants.Motors.SHOOTER_NAME);
        
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // Prevent popping sound by coasting instead of braking

        // RUN_WITHOUT_ENCODER allows custom software PI loop to control raw motor PWM without Control Hub firmware conflict
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // No brake needed when turning off

        if (Constants.Turret.HAS_TURRET) {
            turret = hardwareMap.get(DcMotorEx.class, Constants.Turret.TURRET_NAME);
            switch1 = hardwareMap.get(DigitalChannel.class, Constants.Turret.SWITCH1_NAME);
            switch2 = hardwareMap.get(DigitalChannel.class, Constants.Turret.SWITCH2_NAME);
            switch1.setMode(DigitalChannel.Mode.INPUT);
            switch2.setMode(DigitalChannel.Mode.INPUT);

            transfer.setDirection(DcMotorSimple.Direction.REVERSE);
            turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            
            shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        } else {
            barLeft = hardwareMap.get(Servo.class, Constants.Servos.BAR_LEFT_NAME);
            barRight = hardwareMap.get(Servo.class, Constants.Servos.BAR_RIGHT_NAME);
            shooter2 = hardwareMap.get(DcMotorEx.class, Constants.Motors.SHOOTER2_NAME);
            rgbLight = new RgbLight(hardwareMap);

            shooter2.setDirection(DcMotorSimple.Direction.REVERSE); // Inverted direction for dual-motor mounting
            shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        // Initialize to neutral/idle state with stopper CLOSED by default
        if (!isTuffbot) {
            barUp();
        }
        closeStopper();
        idle();
    }

    /**
     * Bar Up (Resting / Default position): Sets both barLeft and barRight servos to Up position (+0.5 offset).
     * Applies BAR_RIGHT_TRIM (-0.022) to barRight.
     */
    public void barUp() {
        if (isTuffbot) return;
        double rightPos = Math.min(1.0, Math.max(0.0, Constants.Servos.BAR_NEUTRAL_POS + Constants.Servos.BAR_UP_OFFSET + Constants.Servos.BAR_RIGHT_TRIM));
        double leftPos = Math.min(1.0, Math.max(0.0, Constants.Servos.BAR_NEUTRAL_POS - Constants.Servos.BAR_UP_OFFSET));
        barRight.setPosition(rightPos);
        barLeft.setPosition(leftPos);
        barIsDown = false;
    }

    /**
     * Bar Down: Lowers bar to release balls from flowers (-0.41 offset).
     * Servos move in opposite directions due to mirrored mounting:
     * - barRight = 0.5 + BAR_DOWN_OFFSET + BAR_RIGHT_TRIM
     * - barLeft  = 0.5 - BAR_DOWN_OFFSET
     */
    public void barDown() {
        if (isTuffbot) return;
        double rightPos = Math.min(1.0, Math.max(0.0, Constants.Servos.BAR_NEUTRAL_POS + Constants.Servos.BAR_DOWN_OFFSET + Constants.Servos.BAR_RIGHT_TRIM));
        double leftPos = Math.min(1.0, Math.max(0.0, Constants.Servos.BAR_NEUTRAL_POS - Constants.Servos.BAR_DOWN_OFFSET));
        barRight.setPosition(rightPos);
        barLeft.setPosition(leftPos);
        barIsDown = true;
    }

    /**
     * Opens the stopper servo to position 0.5 (allows balls into shooter).
     */
    public void openStopper() {
        stopper.setPosition(Constants.Servos.STOPPER_OPEN_POS);
    }

    /**
     * Closes the stopper servo to position 0.3 (blocks balls by default).
     */
    public void closeStopper() {
        stopper.setPosition(Constants.Servos.STOPPER_CLOSED_POS);
    }

    /**
     * Toggle Bar Position (Up <-> Down).
     */
    public void toggleBar() {
        if (isTuffbot) return;
        if (barIsDown) {
            barUp();
        } else {
            barDown();
        }
    }

    /**
     * Transition State Machine to INTAKE.
     */
    public void startIntake() {
        if (currentState != State.INTAKE) {
            currentState = State.INTAKE;
            feederReady = false;
            closeStopper();
        }
    }

    /**
     * Toggles Normal Intake state ON <-> OFF (or switches from REVERSE to NORMAL).
     * If currently in INTAKE, switches to IDLE.
     * Otherwise, switches to INTAKE.
     */
    public void toggleIntakeNormal() {
        if (currentState == State.SHOOTING) closeLogger();
        if (currentState == State.INTAKE) {
            currentState = State.IDLE;
        } else {
            currentState = State.INTAKE;
        }
        feederReady = false;
        closeStopper();
    }

    /**
     * Toggles Reverse Intake state ON <-> OFF (or switches from NORMAL to REVERSE).
     * If currently in INTAKE_REVERSE, switches to IDLE.
     * Otherwise, switches to INTAKE_REVERSE.
     */
    public void toggleIntakeReverse() {
        if (currentState == State.SHOOTING) closeLogger();
        if (currentState == State.INTAKE_REVERSE) {
            currentState = State.IDLE;
        } else {
            currentState = State.INTAKE_REVERSE;
        }
        feederReady = false;
        closeStopper();
    }

    /**
     * Transition State Machine to OUTTAKE.
     */
    public void startOuttake() {
        if (currentState != State.OUTTAKE) {
            if (currentState == State.SHOOTING) closeLogger();
            currentState = State.OUTTAKE;
            feederReady = false;
            closeStopper();
        }
    }

    /**
     * Transition State Machine to SHOOTING.
     * Resets shooting timer for flywheel ramp-up and ready check.
     */
    public void startShooting() {
        if (currentState != State.SHOOTING) {
            currentState = State.SHOOTING;
            feederReady = false;
            initialRampUpCompleted = false;
            shootingTimer.reset();
            inRecovery = false;
            tContact = 0.0;
            ballsShotCount = 0;
            peakRpm = 0.0;
            
            if (Constants.ShooterTuning.ENABLE_ADAPTIVE_TUNING) {
                closeLogger();
                shooterLogger = new ShooterLogger();
            }
        }
    }

    /**
     * Transition State Machine to IDLE.
     * Returns shooter to idle RPM, stops transfer/feeder, and IMMEDIATELY closes stopper.
     */
    public void idle() {
        if (currentState != State.IDLE) {
            if (currentState == State.SHOOTING) closeLogger();
            currentState = State.IDLE;
            feederReady = false;
            forceFeedOverride = false;
            closeStopper();
            if (!isTuffbot && rgbLight != null) {
                rgbLight.setPurple();
            }
        }
    }

    /**
     * Adjusts target shooting RPM up or down by the specified delta.
     *
     * @param deltaRpm Amount to change RPM by (e.g. +50.0 or -50.0).
     */
    public void adjustShooterRpm(double deltaRpm) {
        targetShootRpm = Math.min(Constants.Motors.SHOOTER_MAX_RPM, Math.max(1000.0, targetShootRpm + deltaRpm));
        if (currentState == State.SHOOTING) {
            setShooterSpeed(targetShootRpm);
        }
    }

    public double getTargetShootRpm() {
        return targetShootRpm;
    }

    public void setTargetShootRpm(double targetShootRpm) {
        this.targetShootRpm = Math.min(Constants.Motors.SHOOTER_MAX_RPM, Math.max(1000.0, targetShootRpm));
        if (currentState == State.SHOOTING) {
            setShooterSpeed(this.targetShootRpm);
        }
    }

    /**
     * Sets target shooter speed in RPM.
     *
     * @param targetRpm Desired flywheel speed in RPM.
     */
    public void setShooterSpeed(double targetRpm) {
        this.targetShooterRpm = Math.min(Constants.Motors.SHOOTER_MAX_RPM, Math.max(0.0, targetRpm));
    }

    /**
     * Sets shooter to default idle speed (2500 RPM).
     */
    public void shooterIdle() {
        setShooterSpeed(targetIdleRpm);
    }

    /**
     * Completely turns off the shooter motor by cutting power (FLOAT mode, no brake).
     */
    public void shooterOff() {
        setShooterSpeed(0.0);
        shooterPower = 0.0;
        integralRpmError = 0.0;
        shooter.setPower(0.0);
        if (shooter2 != null) shooter2.setPower(0.0);
        closeStopper();
    }

    private Double autoAimRpmOverride = null;

    public void setAutoAimRpmOverride(Double rpm) {
        this.autoAimRpmOverride = rpm;
    }

    public Double getAutoAimRpmOverride() {
        return autoAimRpmOverride;
    }

    public double getActiveShootRpm() {
        return (autoAimRpmOverride != null) ? autoAimRpmOverride : targetShootRpm;
    }

    /**
     * Updates the Mechanism State Machine, feeder ready check, stopper control, and shooter velocity loop.
     * MUST be called once per loop iteration in TeleOp / Auto.
     */
    public void update() {
        switch (currentState) {
            case INTAKE:
                closeStopper(); // Stopper stays CLOSED during intake
                setShooterSpeed(0.0); // Stop shooter to save battery when actively intaking
                transfer.setPower(Constants.Motors.TRANSFER_INTAKE_POWER);
                feeder.setPower(Constants.Servos.FEEDER_HOLD_POWER);
                break;

            case INTAKE_REVERSE:
            case OUTTAKE:
                closeStopper(); // Stopper stays CLOSED during reverse intake / outtake
                setShooterSpeed(targetIdleRpm); // Keep shooter at idle speed when outtaking
                transfer.setPower(Constants.Motors.TRANSFER_OUTTAKE_POWER);
                feeder.setPower(Constants.Servos.FEEDER_HOLD_POWER);
                break;

            case SHOOTING:
                double activeShootRpm = (autoAimRpmOverride != null) ? autoAimRpmOverride : targetShootRpm;
                setShooterSpeed(activeShootRpm);

                double absRpmError = Math.abs(currentShooterRpm - activeShootRpm);
                
                // Wait until the RPM physically hits the target at least once for optimal first-ball kinetic energy
                if (!initialRampUpCompleted && currentShooterRpm >= activeShootRpm - 15.0) {
                    initialRampUpCompleted = true;
                }

                // Allow a 200 RPM buffer for subsequent shots in a continuous sequence, while keeping initial shot strict
                // Widened upper bound to +300 RPM to prevent the feeder from stuttering when the dual motors wildly overshoot during recovery!
                double lowerBoundTolerance = feederReady ? 200.0 : Constants.Motors.SHOOTER_RPM_TOLERANCE;
                boolean atSpeed = (currentShooterRpm >= activeShootRpm - lowerBoundTolerance) 
                               && (currentShooterRpm <= activeShootRpm + 300.0);

                if (!feederReady) {
                    double timeSincePause = shootingTimer.seconds();
                    // Dynamic timeout: scales linearly for high RPMs (e.g., 4300 = 0.5s, 4800 = 1.0s)
                    double dynamicTimeout = Constants.Motors.SHOOTER_RAMP_TIMEOUT_SEC + Math.max(0.0, (activeShootRpm - 4300.0) * 0.001);
                    boolean recoveryTimeout = (timeSincePause >= dynamicTimeout);

                    // Allow feed if RPM is in window OR dynamic recovery timeout expires OR force feed override is active
                    if (atSpeed || recoveryTimeout || forceFeedOverride) {
                        feederReady = true;
                        feederTimer.reset(); // Reset delay timer for transfer intake wheels
                    }
                }

                // If continuous shooting, dynamically pause feeder if RPM drops outside the 200 RPM buffer!
                boolean shouldFeed = forceFeedOverride || (feederReady && atSpeed);

                if (shouldFeed) {
                    // Flywheel at speed or override: OPEN stopper FIRST and start feeder immediately!
                    openStopper();
                    
                    // Increase feeder speed to 100% (-1.0) after the first 3 balls are through
                    // to compensate for the lack of back pressure from the transfer on the 4th ball.
                    if (ballsShotCount >= 3) {
                        feeder.setPower(Constants.Servos.FEEDER_SHOOT_POWER_MAX); // -1.0
                    } else {
                        // Feeder runs at constant power (loaded from persistent JSON)
                        feeder.setPower(Constants.FeedTuning.feederPower);
                    }

                    // Dynamic Staged Profile for Transfer Power to relieve queue pressure!
                    if (feederTimer.seconds() >= Constants.Motors.SHOOTER_TRANSFER_DELAY_SEC) {
                        double activeTransferPower = Constants.FeedTuning.transferPower;
                        if (Constants.FeedTuning.ENABLE_ADAPTIVE_TUNING) {
                            if (ballsShotCount <= 1) {
                                // Ball 1 and 2: Reduce transfer speed to gently hand-off and prevent shoving
                                activeTransferPower *= 0.6;
                            } else if (ballsShotCount == 2) {
                                // Ball 3: Ramp up slightly
                                activeTransferPower *= 0.8;
                            } else {
                                // Ball 4: Full power to prevent lag!
                                activeTransferPower = 1.0;
                            }
                        }
                        transfer.setPower(activeTransferPower);
                    } else {
                        transfer.setPower(Constants.Motors.TRANSFER_STOP_POWER);
                    }
                } else {
                    // Waiting for ramp up to target speed
                    closeStopper();
                    feeder.setPower(Constants.Servos.FEEDER_HOLD_POWER);
                    transfer.setPower(Constants.Motors.TRANSFER_STOP_POWER);
                }
                break;

            case IDLE:
            default:
                closeStopper(); // Stopper stays CLOSED during idle
                setShooterSpeed(targetIdleRpm); // Keep shooter running at idle speed in IDLE
                transfer.setPower(Constants.Motors.TRANSFER_STOP_POWER);
                feeder.setPower(Constants.Servos.FEEDER_HOLD_POWER);
                break;
        }

        // Update indicator light color: Cyan when SHOOTING
        if (!isTuffbot && rgbLight != null) {
            if (currentState == State.SHOOTING) {
                rgbLight.setCyan();
            }
        }

        // Update flywheel velocity controller with low-pass filtering
        updateShooterSpeed();

        // Log telemetry data asynchronously if tuning mode enabled
        if (Constants.ShooterTuning.ENABLE_ADAPTIVE_TUNING && shooterLogger != null) {
            boolean atSpeed = Math.abs(currentShooterRpm - targetShooterRpm) <= Constants.Motors.SHOOTER_RPM_TOLERANCE;
            shooterLogger.log(
                    System.currentTimeMillis() / 1000.0,
                    targetShooterRpm,
                    currentShooterRpm,
                    shooterPower,
                    batteryVoltage,
                    currentState.name(),
                    Constants.ShooterTuning.shooterP,
                    Constants.ShooterTuning.shooterI,
                    Constants.ShooterTuning.shooterD,
                    Constants.ShooterTuning.shooterFF,
                    atSpeed
            );
        }
    }

    public RgbLight getRgbLight() {
        return rgbLight;
    }

    /**
     * Monitors current RPM via encoder velocity, applies exponential low-pass filtering,
     * and calculates motor power using Voltage-Compensated Feedforward + PID error correction.
     */
    private void updateShooterSpeed() {
        if (targetShooterRpm <= 0.0) {
            currentShooterRpm = 0.0;
            shooterPower = 0.0;
            integralRpmError = 0.0;
            lastShooterRpm = 0.0;
            pidTimer.reset();
            shooter.setPower(0.0);
            if (shooter2 != null) shooter2.setPower(0.0);
            return;
        }

        // Measure real delta time between updates
        double dt = pidTimer.seconds();
        pidTimer.reset();
        if (dt <= 0.001 || dt > 0.1) dt = 0.02; // Guard against first frame or freeze

        // Reset integral accumulator when target RPM changes significantly
        if (Math.abs(targetShooterRpm - lastRpmTarget) > 10.0) {
            integralRpmError = 0.0;
            lastRpmTarget = targetShooterRpm;
        }

        // Calculate raw RPM from encoder velocity (ticks/sec)
        // Use Math.abs() so negative encoder direction doesn't cause runaway power
        double ticksPerSec = Math.abs(shooter.getVelocity());
        double rawRpm = (ticksPerSec * 60.0) / Constants.Motors.SHOOTER_TICKS_PER_REV;

        // Low-pass exponential filter to eliminate high-frequency encoder tick noise
        currentShooterRpm = (currentShooterRpm * (1.0 - Constants.Motors.SHOOTER_FILTER_ALPHA))
                          + (rawRpm * Constants.Motors.SHOOTER_FILTER_ALPHA);

        // Calculate RPM error
        double rpmError = targetShooterRpm - currentShooterRpm;

        // Voltage-Compensated Feedforward (scales feedforward power up as battery voltage drops)
        double voltageScale = (batteryVoltage > 8.0) ? (Constants.BATTERY_NOMINAL_VOLTAGE / batteryVoltage) : 1.0;
        double ffPower = (targetShooterRpm * Constants.ShooterTuning.shooterFF) * voltageScale;

        // Proportional output (direct active RPM error correction)
        double pOutput = rpmError * Constants.ShooterTuning.shooterP;

        // Active Closed-Loop Velocity Integrator (drives steady-state RPM error directly to 0 RPM)
        if (Math.abs(rpmError) < 250.0) {
            integralRpmError += rpmError * dt;
            // Anti-windup cap on integral error (allows up to 45% power adjustment to maintain exact target RPM)
            double maxIntegralOutput = 0.45;
            if (Constants.ShooterTuning.shooterI > 0) {
                double maxIntegralError = maxIntegralOutput / Constants.ShooterTuning.shooterI;
                integralRpmError = Math.min(maxIntegralError, Math.max(-maxIntegralError, integralRpmError));
            }
        }
        double iOutput = integralRpmError * Constants.ShooterTuning.shooterI;

        // Derivative on measurement (dampens overshoot and provides immediate boost when RPM drops)
        double dRpm = (currentShooterRpm - lastShooterRpm) / dt;
        double dOutput = -dRpm * Constants.ShooterTuning.shooterD;
        
        // Disable derivative parachute ONLY during the initial 0-4000 RPM spool-up to allow maximum acceleration.
        // Once the flywheel hits the target for the first time (initialRampUpCompleted = true), 
        // the parachute is re-armed to catch voltage-spike overshoots during rapid fire recoveries!
        if (!initialRampUpCompleted && dRpm > 0) {
            dOutput = 0.0;
        }
        lastShooterRpm = currentShooterRpm;

        // Sum PIDF outputs and clamp motor power between 0.0 and 1.0
        double targetPower = ffPower + pOutput + iOutput + dOutput;

        // Bang-Bang spool up: force 100% power if we are spooling up and still more than 300 RPM away
        if (!initialRampUpCompleted && rpmError > 300.0) {
            targetPower = 1.0;
        }

        // FIRST-BALL PRE-LOAD:
        // Ensure motor power does not drop below ~90% of feedforward when feeder is active but first ball hasn't dropped RPM yet.
        // This prevents the PID from starving the motor due to overshoot right before impact, without overpowering it.
        if (currentState == State.SHOOTING && (feederReady || forceFeedOverride) && ballsShotCount == 0) {
            targetPower = Math.max(targetPower, ffPower * 0.9);
        }

        shooterPower = Math.min(1.0, Math.max(0.0, targetPower));

        // --- SHOT DETECTION & ADAPTIVE TUNING LOGIC ---
        if (currentState == State.SHOOTING) {
            double sysTime = System.currentTimeMillis() / 1000.0;
            
            // Track the highest RPM reached before a dip
            if (!inRecovery && currentShooterRpm > peakRpm) {
                peakRpm = currentShooterRpm;
                powerAtPeakRpm = shooterPower; // Snapshot power before dip
            }
            
            // Detect Ball Contact (for adaptive tuning only)
            // The transfer and feeder improvements have made the RPM drops extremely shallow.
            boolean isDip = (peakRpm - currentShooterRpm > 15.0) && dRpm < -30.0 && (sysTime - tContact > 0.15);
            
            // Ignore fake dips caused by PID overshoot recovery during the initial spool-up.
            // We only want to start hunting for ball dips AFTER the flywheel has entered the
            // target tolerance window for the very first time.
            if (!initialRampUpCompleted || (ballsShotCount == 0 && feederTimer.seconds() < 0.35)) {
                isDip = false;
            }

            if (!inRecovery && (feederReady || forceFeedOverride) && isDip) {
                inRecovery = true;
                
                int index = ballsShotCount;
                if (index < MAX_TRACKED_SHOTS) {
                    trackedShotRpm[index] = peakRpm;
                    trackedShotPower[index] = powerAtPeakRpm;
                    if (index == 0) {
                        trackedShotInterval[index] = 0.0;
                    } else {
                        trackedShotInterval[index] = sysTime - tContact;
                    }
                }
                
                ballsShotCount++;
                if (ballsShotCount == 1) {
                    firstShotTime = sysTime;
                }
                if (tContact > 0) {
                    tLastContact = tContact;
                    lastInterShotIntervalSec = sysTime - tLastContact;
                }
                tContact = sysTime;
                rpmMin = currentShooterRpm;
            }
            
            // Track minimum RPM during recovery
            if (inRecovery && currentShooterRpm < rpmMin) {
                rpmMin = currentShooterRpm;
            }
            
            // Detect Recovery Complete (when we get back near target OR we have clearly bounced back from the dip minimum)
            // MUST be at least 0.15s since contact to prevent exiting recovery instantly while plunging through the tolerance zone!
            boolean isRecovered = Math.abs(rpmError) <= Constants.Motors.SHOOTER_RPM_TOLERANCE || (currentShooterRpm >= rpmMin + 20.0);
            if (inRecovery && isRecovered && dRpm > -10.0 && (sysTime - tContact > 0.15)) {
                inRecovery = false;
                
                // Track drop for this ball
                int index = ballsShotCount - 1;
                if (index >= 0 && index < MAX_TRACKED_SHOTS) {
                    trackedShotDrop[index] = peakRpm - rpmMin;
                }
                
                peakRpm = currentShooterRpm; // Reset peak for next shot
                powerAtPeakRpm = shooterPower;
                
                lastRecoveryTimeSec = sysTime - tContact;
                lastDropRpm = targetShooterRpm - rpmMin;
                
                // Adaptive Tuning rules
                if (Constants.ShooterTuning.ENABLE_ADAPTIVE_TUNING) {
                    // 1. Dynamic Derivative Kick for deep drops
                    if (lastDropRpm > 100.0) {
                        Constants.ShooterTuning.shooterD += 0.000002;
                    }
                    
                    // 2. Proportional Recovery Adapt
                    if (lastInterShotIntervalSec > 0 && lastRecoveryTimeSec > 0.8 * lastInterShotIntervalSec) {
                        Constants.ShooterTuning.shooterP += 0.00001;
                    }
                }
            }
            
            // Detect Overshoot (Tighter boundary matching SHOOTER_RPM_TOLERANCE for dual motors)
            // Ensure target RPM hasn't dropped recently, which would create a fake overshoot calculation
            if (Constants.ShooterTuning.ENABLE_ADAPTIVE_TUNING && !inRecovery && currentShooterRpm > targetShooterRpm + Constants.Motors.SHOOTER_RPM_TOLERANCE && targetPower > 0.0 && targetShooterRpm >= lastRpmTarget - 20.0) {
                Constants.ShooterTuning.shooterP = Math.max(0.0001, Constants.ShooterTuning.shooterP - 0.00002);
                Constants.ShooterTuning.shooterD = Math.min(0.00015, Constants.ShooterTuning.shooterD + 0.000001); // Increase derivative damping on overshoot
            }
        }

        shooter.setPower(shooterPower);
        if (shooter2 != null) shooter2.setPower(shooterPower);
    }

    // Tuffbot specific controls
    public void setTurretPower(double power) {
        if (isTuffbot && turret != null) turret.setPower(power);
    }
    
    public void turnTurretClockwise() {
        if (Constants.Turret.HAS_TURRET && turret != null) turret.setPower(Constants.Turret.TURRET_POWER);
    }
    
    public void turnTurretCounterClockwise() {
        if (Constants.Turret.HAS_TURRET && turret != null) turret.setPower(-Constants.Turret.TURRET_POWER);
    }
    
    public void stopTurret() {
        if (isTuffbot && turret != null) turret.setPower(0);
    }
    
    public boolean getSwitch1State() {
        return (isTuffbot && switch1 != null) ? switch1.getState() : false;
    }
    
    public boolean getSwitch2State() {
        return (isTuffbot && switch2 != null) ? switch2.getState() : false;
    }
    
    public double getTurretPosition() {
        return (isTuffbot && turret != null) ? turret.getCurrentPosition() : 0.0;
    }
    
    public double getShooterPosition() {
        return shooter.getCurrentPosition();
    }

    // Getters for telemetry and state monitoring
    public State getCurrentState() {
        return currentState;
    }

    public void setForceFeedOverride(boolean override) {
        this.forceFeedOverride = override;
    }

    public boolean isForceFeedOverride() {
        return forceFeedOverride;
    }

    public boolean isFeederReady() {
        return feederReady;
    }

    public boolean isBarDown() {
        return barIsDown;
    }

    public double getBarLeftPosition() {
        return isTuffbot ? 0.0 : barLeft.getPosition();
    }

    public double getBarRightPosition() {
        return isTuffbot ? 0.0 : barRight.getPosition();
    }

    public double getFeederPower() {
        return feeder.getPower();
    }

    public double getTransferPower() {
        return transfer.getPower();
    }
    
    public String getBurstStatistics() {
        if (ballsShotCount == 0) return "No shots fired yet.";
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < ballsShotCount && i < MAX_TRACKED_SHOTS; i++) {
            sb.append(String.format(Locale.US, "B%d: %.0f RPM | Pwr: %.2f | Drop: %.0f | Int: %.2fs",
                i + 1, trackedShotRpm[i], trackedShotPower[i], trackedShotDrop[i], trackedShotInterval[i]));
            if (i < ballsShotCount - 1) sb.append("\n");
        }
        return sb.toString();
    }

    public double getTargetShooterRpm() {
        return targetShooterRpm;
    }

    public int getBallsShotCount() {
        return ballsShotCount;
    }

    public double getLastDropRpm() {
        return lastDropRpm;
    }

    public double getLastRecoveryTimeSec() {
        return lastRecoveryTimeSec;
    }

    public double getLastInterShotIntervalSec() {
        return lastInterShotIntervalSec;
    }

    public double getCurrentShooterRpm() {
        return currentShooterRpm;
    }

    public double getShooterPower() {
        return shooterPower;
    }

    public double getShooterCurrentAmps() {
        return shooter.getCurrent(CurrentUnit.AMPS);
    }

    public double getShooter2CurrentAmps() {
        if (shooter2 != null) {
            return shooter2.getCurrent(CurrentUnit.AMPS);
        }
        return 0.0;
    }

    public double getStopperPosition() {
        return stopper.getPosition();
    }

    public void setBatteryVoltage(double voltage) {
        this.batteryVoltage = voltage;
    }

    public double getBatteryVoltage() {
        return batteryVoltage;
    }

    public ShooterLogger getShooterLogger() {
        return shooterLogger;
    }

    public void closeLogger() {
        // Burst-Level Auto-Tuning for Transfer Motor
        if (currentState == State.SHOOTING && ballsShotCount > 1 && Constants.FeedTuning.ENABLE_ADAPTIVE_TUNING) {
            // Calculate average interval for the entire burst
            double averageInterval = (tContact - firstShotTime) / (ballsShotCount - 1);
            double intervalError = averageInterval - Constants.FeedTuning.targetIntervalSec;
            
            // Adjust transfer power for the NEXT burst
            Constants.FeedTuning.transferPower += (intervalError * Constants.FeedTuning.kP);
            // Clamp transfer power between safe operational limits
            Constants.FeedTuning.transferPower = Math.max(0.4, Math.min(1.0, Constants.FeedTuning.transferPower));
        }

        Constants.ShooterTuning.save();
        Constants.FeedTuning.save();
        if (shooterLogger != null) {
            shooterLogger.close();
            shooterLogger = null;
        }
    }
}
