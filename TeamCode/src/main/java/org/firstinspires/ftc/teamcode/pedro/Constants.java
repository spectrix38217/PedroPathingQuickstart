package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.OctoQuadConfig;
import com.pedropathing.revhub.localizers.OctoQuadLocalizer;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.ftccommon.configuration.RobotConfigFile;
import com.qualcomm.ftccommon.configuration.RobotConfigFileManager;

import java.io.File;
import java.io.FileReader;
import java.io.BufferedReader;
import java.io.FileWriter;
import java.io.BufferedWriter;


import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    // Uninitialized variables, populated dynamically based on active configuration
    public static MecanumConfig drivetrainConfig;
    public static OctoQuadConfig localizerConfig;

    // Flag to ensure we only load config once per OpMode run
    private static boolean configLoaded = false;
    
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                // Significantly lowered proportional and derivative gains to prevent shaking/oscillation while holding position
                Controller primaryTranslationalForward = Controller.pid(0.09, 0.0, 0.008);
                Controller secondaryTranslationalForward = Controller.pid(0.03, 0.0, 0.003);
                Controller primaryTranslationalLateral = Controller.pid(0.10, 0.0, 0.010);
                Controller secondaryTranslationalLateral = Controller.pid(0.04, 0.0, 0.004);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.00986822958870424));
                c.brake.set(Controller.proportionalFeedforward(0.008387995150398604));

                // Lowered heading feedback P to prevent rotational jitter
                c.headingFeedback.set(Controller.pid(1.5, 0.0, 0.08));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06101420673066478, 0.005836027332170973));

                c.linearBrakeCoefficients.set(Matrix.diag(0.09312318256846111, 0.053350517226596235));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0013112951645084827, 0.0018857567129918003));

                c.maxAchievableForwardVelocity.set(93.36589528234913);
                c.maxAchievableStrafeVelocity.set(78.47502346539679);
                c.naturalForwardDeceleration.set(23.267619310797713);
                c.naturalStrafeDeceleration.set(47.93557985135556);
            }
    );

    // Battery Voltage Constants
    public static double BATTERY_FULL_VOLTAGE = 13.5;
    public static double BATTERY_LOW_VOLTAGE = 10.8;
    public static double BATTERY_NOMINAL_VOLTAGE = 12.0;

    // Servo Hardware Mappings & Config Constants
    public static class Servos {
        public static String BAR_LEFT_NAME = "barLeft";
        public static String BAR_RIGHT_NAME = "barRight";
        public static String FEEDER_NAME = "feeder";
        public static String STOPPER_NAME = "stopper";

        // Bar neutral position & offsets for mirrored servos with trim adjustment
        public static double BAR_NEUTRAL_POS = 0.5;
        public static double BAR_UP_OFFSET = 0.5;     // Up/resting position offset
        public static double BAR_DOWN_OFFSET = -0.41;  // Down position offset
        public static double BAR_RIGHT_TRIM = -0.022;    // Small trim adjustment for right servo vs left servo

        // Stopper Servo Positions (populated dynamically)
        public static double STOPPER_OPEN_POS;
        public static double STOPPER_CLOSED_POS;

        // Feeder CRServo Power Levels (-1.0 to 1.0)
        public static double FEEDER_SHOOT_POWER_MAX = -1.0; // Power at full charge (~13.5V)
        public static double FEEDER_SHOOT_POWER_MIN = -0.8; // Power at lower charge (~10.8V)
        public static double FEEDER_HOLD_POWER = 0.0;  // Holding position (stopped)
    }

    // Motor Hardware Mappings & Config Constants
    public static class Motors {
        public static String TRANSFER_NAME = "transfer";
        public static String SHOOTER_NAME = "shooter";
        public static String SHOOTER2_NAME = "shooter2";
        public static DcMotorSimple.Direction SHOOTER2_DIRECTION = DcMotorSimple.Direction.REVERSE; // Dynamic per-robot motor direction

        // Transfer Motor Power Levels
        public static double TRANSFER_INTAKE_POWER = 1.0;   // Intake speed
        public static double TRANSFER_SHOOTING_POWER = 1.0; // Feed speed during shooting
        public static double TRANSFER_OUTTAKE_POWER = -1.0; // Outtake speed (negative for reverse direction)
        public static double TRANSFER_STOP_POWER = 0.0;

        // Shooter Motor & Velocity Config
        public static double SHOOTER_MAX_RPM = 5200.0;      // Physical dual-motor max RPM baseline at full 12-14V battery voltage
        public static double SHOOTER_IDLE_RPM = 2000.0;     // Predefined idle speed (Lowered further to save battery)
        public static double SHOOTER_SHOOT_RPM;             // Target shooting speed (dynamically assigned)
        public static double SHOOTER_RPM_TOLERANCE = 80.0;  // RPM buffer window before stopper opens / re-stabilizes
        public static double SHOOTER_RAMP_TIMEOUT_SEC = 0.5; // Maximum wait time before forced feed
        public static double SHOOTER_TRANSFER_DELAY_SEC = 0.35; // Delay before starting transfer intake motor after feeder starts
        public static double SHOOTER_TICKS_PER_REV = 28.0; // 1:1 encoder ticks per revolution
        
        // Note: The following PIDF gains act as default fallbacks.
        // If ShooterTuning.ENABLE_ADAPTIVE_TUNING is true, they will be overridden by the persistent values loaded from /sdcard/FIRST/shooter_tuning.txt
        // TUNED FOR 100% FEEDER: Highly aggressive P and D gains for near-instant dual-motor recovery.
        public static double SHOOTER_P = 0.00035;         // Massive proportional gain for instant spool-up
        public static double SHOOTER_I = 0.00030;         // Active integral gain to eliminate steady-state RPM error
        public static double SHOOTER_D = 0.00028;        // Massive derivative parachute to catch the aggressive P-gain overshoot
        public static double SHOOTER_FILTER_ALPHA = 0.35;  // Low-pass filter smoothing factor (0.0 to 1.0)
    }

    // Turret Hardware & Config Constants (Populated dynamically)
    public static class Turret {
        public static boolean HAS_TURRET = false;
        public static String TURRET_NAME = "turret";
        public static String SWITCH1_NAME = "turretSwitch1";
        public static String SWITCH2_NAME = "turretSwitch2";
        public static double TURRET_POWER = 0.2; // Speed for manual D-Pad driving
        public static double TURRET_CALIBRATION_POWER = 0.25; // 25% CCW speed for switch finding
        public static double TURRET_MAX_PID_POWER = 1.0; // Full speed for auto-aiming
        public static double TURRET_SWITCH_ANGLE = -90.0; // True physical position of the CCW hardware switch
        public static double TURRET_MIN_ANGLE = -85.0; // CCW software limit (cushion before hardware stop)
        public static double TURRET_MAX_ANGLE = 177.0; // CW physical limit
        
        // Auto-Aim Coordinates & Offsets
        public static double TURRET_OFFSET_X = -2.24; // inches from robot center
        public static double TURRET_OFFSET_Y = 0.0;   // inches from robot center
        public static double ROBOT_ORIGIN_OFFSET_X = 181.0 / 25.4; // Robot 0,0 offset from field corner in inches
        public static double ROBOT_ORIGIN_OFFSET_Y = 182.0 / 25.4; // Robot 0,0 offset from field corner in inches
        public static double FIELD_WIDTH_Y = 144.0; // Field width in inches
        public static double AIM_ZONE_MIN_Y = 48.0; // Less than 48" Y for Hive Cell 1 target
        public static double AIM_ZONE_MAX_Y = 96.0; // Greater than 96" Y for Hive Cell 2 target
        public static double HIVE_CELL_X = 59.25;
        public static double HIVE_CELL_1_Y = 52.75;
        public static double HIVE_CELL_2_Y = 91.25;

        // PID values for holding angle (Tuned for snappy disturbance rejection without overshoot)
        public static double TURRET_P = -0.025; // High P for maximum speed and fast bump response
        public static double TURRET_I = 0.0;
        public static double TURRET_D = -0.0009; // Stronger derivative parachute to absorb kinetic energy and eliminate overshoot
        public static double TURRET_F = 0.0; // Feedforward
    }

    public static class TurretTuning {
        public static double turretP = Turret.TURRET_P;
        public static double turretI = Turret.TURRET_I;
        public static double turretD = Turret.TURRET_D;
        public static double turretF = Turret.TURRET_F;

        private static final String TUNING_FILE_PATH = "/sdcard/FIRST/turret_tuning.json";

        public static void load() {
            File file = new File(TUNING_FILE_PATH);
            if (file.exists()) {
                try (BufferedReader reader = new BufferedReader(new FileReader(file))) {
                    StringBuilder jsonBuilder = new StringBuilder();
                    String line;
                    while ((line = reader.readLine()) != null) {
                        jsonBuilder.append(line);
                    }
                    String json = jsonBuilder.toString();
                    
                    if (json.contains("\"turretP\"")) {
                        String[] parts = json.split("\"turretP\"");
                        String val = parts[1].split(":")[1].split(",")[0].replace("}", "").trim();
                        turretP = Double.parseDouble(val);
                    }
                    if (json.contains("\"turretI\"")) {
                        String[] parts = json.split("\"turretI\"");
                        String val = parts[1].split(":")[1].split(",")[0].replace("}", "").trim();
                        turretI = Double.parseDouble(val);
                    }
                    if (json.contains("\"turretD\"")) {
                        String[] parts = json.split("\"turretD\"");
                        String val = parts[1].split(":")[1].split(",")[0].replace("}", "").trim();
                        turretD = Double.parseDouble(val);
                    }
                    if (json.contains("\"turretF\"")) {
                        String[] parts = json.split("\"turretF\"");
                        String val = parts[1].split(":")[1].split(",")[0].replace("}", "").trim();
                        turretF = Double.parseDouble(val);
                    }
                } catch (Exception e) {
                    resetToDefaults();
                }
            } else {
                resetToDefaults();
            }
        }

        public static void resetToDefaults() {
            turretP = Turret.TURRET_P;
            turretI = Turret.TURRET_I;
            turretD = Turret.TURRET_D;
            turretF = Turret.TURRET_F;
        }

        public static void save() {
            File file = new File(TUNING_FILE_PATH);
            try (BufferedWriter writer = new BufferedWriter(new FileWriter(file))) {
                writer.write("{\n");
                writer.write("  \"turretP\": " + turretP + ",\n");
                writer.write("  \"turretI\": " + turretI + ",\n");
                writer.write("  \"turretD\": " + turretD + ",\n");
                writer.write("  \"turretF\": " + turretF + "\n");
                writer.write("}\n");
            } catch (Exception e) {
                // Ignore
            }
        }
    }

    public static void loadRobotConfiguration() {
        loadRobotConfiguration(null);
    }

    public static void loadRobotConfiguration(HardwareMap hardwareMap) {
        if (configLoaded && hardwareMap == null) return;
        
        RobotConfigFileManager configFileManager = new RobotConfigFileManager();
        RobotConfigFile activeConfig = configFileManager.getActiveConfig();
        String configName = activeConfig.getName().toLowerCase();
        
        boolean hasTurretHardware = hardwareMap != null && hardwareMap.dcMotor.contains(Turret.TURRET_NAME);

        if (configName.contains("tuffbot") || hasTurretHardware) {
            // === TUFFBOT CONFIGURATION ===
            Turret.HAS_TURRET = true;
            drivetrainConfig = new MecanumConfig(c -> {
                c.frontLeftName.set("frontLeft");
                c.frontRightName.set("frontRight");
                c.backLeftName.set("backLeft");
                c.backRightName.set("backRight");
                c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
                c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
                c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
            });

            localizerConfig = new OctoQuadConfig(c -> {
                c.name.set("octoquad");
                c.xPodPort.set(4);
                c.yPodPort.set(5);
                c.ticksPerUnit.set(505.316944406);
                c.xPodOffset.set(5.76771653543307);
                c.yPodOffset.set(0.07874015748031496);
                c.xPodDirection.set(OctoQuad.EncoderDirection.FORWARD);
                c.yPodDirection.set(OctoQuad.EncoderDirection.FORWARD);
                c.globalDistanceUnit.set(DistanceUnit.INCH);
                c.offsetUnits.set(DistanceUnit.INCH);
                c.i2cRecoveryMode.set(OctoQuad.I2cRecoveryMode.MODE_1_PERIPH_RST_ON_FRAME_ERR);
                c.headingScalar.set(1.0120417001396427);
            });
            
            Motors.SHOOTER_SHOOT_RPM = 4550.0;
            Motors.SHOOTER2_DIRECTION = DcMotorSimple.Direction.FORWARD; // Reversed polarity for Tuffbot dual-motor mounting
            Servos.STOPPER_OPEN_POS = 0.25;
            Servos.STOPPER_CLOSED_POS = 0.1;
        } else {
            // === JOHNBOT CONFIGURATION (Default) ===
            drivetrainConfig = new MecanumConfig(c -> {
                c.frontLeftName.set("frontLeft");
                c.frontRightName.set("frontRight");
                c.backLeftName.set("backLeft");
                c.backRightName.set("backRight");
                c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
            });

            localizerConfig = new OctoQuadConfig(c -> {
                c.name.set("octoquad");
                c.xPodPort.set(0);
                c.yPodPort.set(1);
                c.ticksPerUnit.set(505.316944406);
                c.xPodOffset.set(6.181102362204725);
                c.yPodOffset.set(1.5748031496062993);
                c.xPodDirection.set(OctoQuad.EncoderDirection.FORWARD);
                c.yPodDirection.set(OctoQuad.EncoderDirection.FORWARD);
                c.globalDistanceUnit.set(DistanceUnit.INCH);
                c.offsetUnits.set(DistanceUnit.INCH);
                c.i2cRecoveryMode.set(OctoQuad.I2cRecoveryMode.MODE_1_PERIPH_RST_ON_FRAME_ERR);
                c.headingScalar.set(1.0095375423565784);
            });
            
            Motors.SHOOTER_SHOOT_RPM = 4550.0;
            Motors.SHOOTER2_DIRECTION = DcMotorSimple.Direction.REVERSE; // Default polarity for Johnbot dual-motor mounting
            Servos.STOPPER_OPEN_POS = 0.5;
            Servos.STOPPER_CLOSED_POS = 0.3;
        }

        configLoaded = true;
    }

    public static void resetConfig() {
        configLoaded = false;
    }

    // Dynamic Adaptive Shooter PID Tuning & Logging Config
    public static class FeedTuning {
        public static boolean ENABLE_ADAPTIVE_TUNING = true;

        public static double targetIntervalSec = 0.35; // Ideal time between shots
        public static double kP = 0.5; // Proportional gain for interval error

        public static double transferPower = Motors.TRANSFER_SHOOTING_POWER;
        public static double feederPower = Servos.FEEDER_SHOOT_POWER_MAX;

        private static final String TUNING_FILE_PATH = "/sdcard/FIRST/feed_tuning.json";

        public static void load() {
            File file = new File(TUNING_FILE_PATH);
            if (file.exists()) {
                try (BufferedReader reader = new BufferedReader(new FileReader(file))) {
                    StringBuilder jsonBuilder = new StringBuilder();
                    String line;
                    while ((line = reader.readLine()) != null) {
                        jsonBuilder.append(line);
                    }
                    String json = jsonBuilder.toString();
                    
                    if (json.contains("\"transferPower\"")) {
                        String[] parts = json.split("\"transferPower\"");
                        String val = parts[1].split(":")[1].split(",")[0].replace("}", "").trim();
                        transferPower = Double.parseDouble(val);
                    }
                    if (json.contains("\"feederPower\"")) {
                        String[] parts = json.split("\"feederPower\"");
                        String val = parts[1].split(":")[1].split(",")[0].replace("}", "").trim();
                        feederPower = Double.parseDouble(val);
                        // Cap feeder speed to give flywheel time to recover
                        if (feederPower < -0.80) feederPower = -0.80;
                    }
                } catch (Exception e) {
                    resetToDefaults();
                }
            } else {
                resetToDefaults();
            }
        }

        public static void resetToDefaults() {
            transferPower = Motors.TRANSFER_SHOOTING_POWER;
            feederPower = -0.85;
        }

        public static void save() {
            File file = new File(TUNING_FILE_PATH);
            try (BufferedWriter writer = new BufferedWriter(new FileWriter(file))) {
                writer.write("{\n");
                writer.write("  \"transferPower\": " + transferPower + ",\n");
                writer.write("  \"feederPower\": " + feederPower + "\n");
                writer.write("}\n");
            } catch (Exception e) {
                // Ignore
            }
        }
    }

    public static class ShooterTuning {
        public static boolean ENABLE_ADAPTIVE_TUNING = true;

        // Dynamic PID values (adapted online)
        public static double shooterP = Motors.SHOOTER_P;
        public static double shooterI = Motors.SHOOTER_I;
        public static double shooterD = Motors.SHOOTER_D;
        public static double shooterFF = 1.0 / Motors.SHOOTER_MAX_RPM; // Feedforward constant

        private static final String TUNING_FILE_PATH = "/sdcard/FIRST/shooter_tuning.txt";

        public static void load() {
            File file = new File(TUNING_FILE_PATH);
            if (file.exists()) {
                try (BufferedReader reader = new BufferedReader(new FileReader(file))) {
                    String line;
                    while ((line = reader.readLine()) != null) {
                        String[] parts = line.split("=");
                        if (parts.length == 2) {
                            String key = parts[0];
                            double val = Double.parseDouble(parts[1]);
                            if (key.equals("P")) shooterP = val;
                            else if (key.equals("I")) shooterI = val;
                            else if (key.equals("D")) shooterD = val;
                            else if (key.equals("FF")) {
                                // If loaded FF matches old single-motor 5600 max RPM (~0.0001785), update to dual-motor 5200 max RPM
                                shooterFF = (val > 0.00017 && val < 0.00018) ? (1.0 / Motors.SHOOTER_MAX_RPM) : val;
                            }
                        }
                    }
                } catch (Exception e) {
                    resetToDefaults();
                }
            } else {
                resetToDefaults();
            }
        }

        public static void resetToDefaults() {
            shooterP = Motors.SHOOTER_P;
            shooterI = Motors.SHOOTER_I;
            shooterD = Motors.SHOOTER_D;
            shooterFF = 1.0 / Motors.SHOOTER_MAX_RPM;
        }

        public static void save() {
            File file = new File(TUNING_FILE_PATH);
            try (BufferedWriter writer = new BufferedWriter(new FileWriter(file))) {
                writer.write("P=" + shooterP + "\n");
                writer.write("I=" + shooterI + "\n");
                writer.write("D=" + shooterD + "\n");
                writer.write("FF=" + shooterFF + "\n");
            } catch (Exception e) {
                // Ignore
            }
        }
    }

    public static Follower create(HardwareMap h) {
        loadRobotConfiguration(h);
        return new Follower(
                new OctoQuadLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}