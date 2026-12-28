package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.util.LinkedList;

@TeleOp(name="Shooter Power TeleOp", group="TeleOp")
public class ShooterPowerTeleOp extends OpMode {
    private BallMechanism ballMechanism;
    private VoltageSensor batteryVoltageSensor;
    
    private boolean lastDpadLeft = false;
    private boolean lastDpadRight = false;
    
    private final LinkedList<Double> motor1AmpsHistory = new LinkedList<>();
    private final LinkedList<Double> motor2AmpsHistory = new LinkedList<>();
    private final LinkedList<Double> pwmPowerHistory = new LinkedList<>();
    private static final int HISTORY_SIZE = 10;
    
    @Override
    public void init() {
        ballMechanism = new BallMechanism(hardwareMap);
        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();
        
        // Set initial target RPM to 2000
        ballMechanism.setTargetShootRpm(2000.0);
        ballMechanism.startShooting();
        
        telemetry.addData("Status", "Initialized. Shooter Target: 2000 RPM");
    }
    
    @Override
    public void init_loop() {
        // Keep updating to apply target initial state without movement
    }
    
    @Override
    public void start() {
        // Ensure shooting state is active when started
        ballMechanism.startShooting();
    }
    
    private double calculateAverage(LinkedList<Double> history) {
        if (history.isEmpty()) return 0.0;
        double sum = 0.0;
        for (Double value : history) {
            sum += value;
        }
        return sum / history.size();
    }
    
    private void updateHistory(LinkedList<Double> history, double newValue) {
        history.addLast(newValue);
        if (history.size() > HISTORY_SIZE) {
            history.removeFirst();
        }
    }
    
    @Override
    public void loop() {
        // Read voltage for accurate PIDF compensation
        double voltage = batteryVoltageSensor.getVoltage();
        ballMechanism.setBatteryVoltage(voltage);
        
        // Handle input for adjusting RPM
        boolean dpadLeft = gamepad1.dpad_left;
        boolean dpadRight = gamepad1.dpad_right;
        
        if (dpadLeft && !lastDpadLeft) {
            ballMechanism.adjustShooterRpm(-100);
        } else if (dpadRight && !lastDpadRight) {
            ballMechanism.adjustShooterRpm(100);
        }
        
        lastDpadLeft = dpadLeft;
        lastDpadRight = dpadRight;
        
        // Maintain the SHOOTING state
        if (ballMechanism.getCurrentState() != BallMechanism.State.SHOOTING) {
            ballMechanism.startShooting();
        }
        
        // Ensure mechanism logic and PIDF run
        ballMechanism.update();
        
        // Update rolling averages
        updateHistory(pwmPowerHistory, ballMechanism.getShooterPower());
        updateHistory(motor1AmpsHistory, ballMechanism.getShooterCurrentAmps());
        updateHistory(motor2AmpsHistory, ballMechanism.getShooter2CurrentAmps());
        
        double avgPwm = calculateAverage(pwmPowerHistory);
        double avgMotor1Amps = calculateAverage(motor1AmpsHistory);
        double avgMotor2Amps = calculateAverage(motor2AmpsHistory);
        
        // Telemetry
        telemetry.addData("Target RPM", "%.0f RPM", ballMechanism.getTargetShootRpm());
        telemetry.addData("Current RPM", "%.0f RPM", ballMechanism.getCurrentShooterRpm());
        telemetry.addData("Avg PWM Power", "%.2f (0.0 to 1.0)", avgPwm);
        telemetry.addData("Avg Motor 1 Current", "%.2f Amps", avgMotor1Amps);
        telemetry.addData("Avg Motor 2 Current", "%.2f Amps", avgMotor2Amps);
        telemetry.addData("Avg Total Current", "%.2f Amps", avgMotor1Amps + avgMotor2Amps);
        telemetry.addData("Battery Voltage", "%.2f V", voltage);
        telemetry.addLine();
        telemetry.addLine("Use D-Pad Left/Right to adjust target RPM by 100.");
    }
}
