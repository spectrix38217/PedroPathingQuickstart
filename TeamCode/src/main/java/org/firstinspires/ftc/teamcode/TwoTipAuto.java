package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.through;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Locale;

/**
 * TwoTipAuto (2tipAuto) - Autonomous OpMode with +2.91 Y-offset adjustment.
 *
 * <p>Execution Flow:
 * 1. Start at (48.66, 2.91) facing 90°.
 * 2. Drive to shooting position (50.98, 7.00) facing 91.19°.
 * 3. Shoot for 3.5 seconds.
 * 4. Drive to intermediate position (21.69, 43.26) facing 180°.
 * 5. Wait 0.5s as bar lowers and intake turns ON.
 * 6. Drive to intake position (11.22, 43.26) facing 179.39° at 0.4x speed.
 * 7. Wait 1.5s, then turn intake OFF.
 * 8. Drive back to intermediate position (21.69, 43.26) facing 180° and raise bar.
 * 9. Drive to shooting position 2 (57.36, 120.94) facing 268.35° through waypoint (25, 97.91) facing 270°.
 * 10. Shoot for 3.5 seconds.
 * 11. Stay in place, turn to heading 90°, hold 0.5s, lower bar, and turn intake ON.
 * 12. Drive to intake position 2 (44.96, 121.93) facing 87.3° at 0.4x speed.
 * 13. Hold for 1.5 seconds, then turn intake OFF.
 * 13.5 Drive back to (57.36, 115) facing 90° to raise the bar.
 * 14. Drive back to shooting position 2 (57.36, 120.94) facing 268.35°.
 * 15. Shoot for 3.5 seconds.
 * 16. Drive to handoff position (6.7, 89.81) facing 0°, wait 1.0s after stopping, and hand off pose.
 */
@SuppressWarnings("unused")
@Autonomous(name = "2tipAuto", group = "Autonomous")
public class TwoTipAuto extends LinearOpMode {

    private Follower follower;
    private BallMechanism ballMechanism;

    @Override
    public void runOpMode() throws InterruptedException {
        follower = Constants.create(hardwareMap);
        ballMechanism = new BallMechanism(hardwareMap);
        AutoAim.load(hardwareMap.appContext);

        // Start pose: (48.66, 2.91) @ 90°
        Pose startPose = new Pose(48.66, 2.91, Math.toRadians(90));
        follower.setPose(startPose);

        // Path 1: Drive to shoot position 1: (50.98, 7.00)
        double shoot1Heading = AutoAim.getInterpolatedHeadingRadians(50.98, 7.00);
        double shoot1Rpm = AutoAim.getInterpolatedRpm(50.98, 7.00);
        ballMechanism.setTargetShootRpm(shoot1Rpm); // Set RPM for 1st shooting location

        Pose shootPose1 = new Pose(50.98, 7.00, shoot1Heading);
        Path pathShoot1 = line(startPose, shootPose1).linear(Math.toRadians(90), shoot1Heading);

        // Path 2: Drive to intermediate position 1: (21.69, 43.26) @ 180°
        Pose intermediatePose1 = new Pose(21.69, 43.26, Math.toRadians(180));
        Path pathIntermediate1 = line(shootPose1, intermediatePose1).linear(shoot1Heading, Math.toRadians(180));

        // Path 3: Drive to intake position 1: (11.22, 43.26) @ 179.39° at 0.4x speed
        Pose intakePose1 = new Pose(6, 43.26, Math.toRadians(179.39));
        Path pathIntake1 = line(intermediatePose1, intakePose1).linear(Math.toRadians(180), Math.toRadians(179.39))
                .with(Constants.foresightConfig.maxPathSpeed.at(0.40));

        // Path 5: Drive to shoot position 2: (53.36, 123.94) through waypoint (25, 97.91) @ 270°
        Pose waypoint1 = new Pose(25, 97.91, Math.toRadians(270));
        double shoot2Heading = AutoAim.getInterpolatedHeadingRadians(53.36, 127);
        double shoot2Rpm = AutoAim.getInterpolatedRpm(53.36, 123.94) + 20;
        Pose shootPose2 = new Pose(53.36, 127, shoot2Heading);
        Path pathShoot2 = through(intermediatePose1, waypoint1, shootPose2).linear(Math.toRadians(180), shoot2Heading);

        // Turn pose near shoot position 2: (45, 115) @ 90°
        Pose turnPose = new Pose(45, 115, Math.toRadians(90));

        // Path 6: Drive to intake position 2: (44.96, 121.93) @ 87.3° at 0.4x speed
        Pose intakePose2 = new Pose(44.96, 128, Math.toRadians(87.3));
        Path pathIntake2 = line(turnPose, intakePose2).linear(Math.toRadians(90), Math.toRadians(87.3))
                .with(Constants.foresightConfig.maxPathSpeed.at(0.40));

        // Raise bar target pose: (45, 115) @ 90°
        Pose barRaisePose2 = new Pose(45, 115, Math.toRadians(90));

        // Path 8: Drive to handoff position: (6.7, 84.81) @ 0°
        Pose handoffPose = new Pose(6.7, 94, Math.toRadians(0));
        Path pathHandoff = line(shootPose2, handoffPose).linear(shoot2Heading, Math.toRadians(0));

        telemetry.addData("Status", "2tipAuto Initialized & Ready!");
        telemetry.addData("Start Pose", startPose);
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // --- Action 1: Drive to shoot position 1 (50.98, 7.00) @ 91.19° ---
        followPath(pathShoot1, "1/16: Driving to Shoot Position 1 (50.98, 7.00)");

        // --- Action 2: Shoot 4 balls ---
        follower.hold(shootPose1);
        waitSeconds(0.1, "Settling before first shot");
        shootBalls(4, 5.0, "2/16: Shooting up to 4 balls");

        // --- Action 3: Drive to intermediate position 1 (21.69, 43.26) @ 180° ---
        followPath(pathIntermediate1, "3/16: Driving to Intermediate 1 (21.69, 43.26)");

        // --- Action 4: Wait 0.5s as bar lowers and intake turns ON ---
        follower.hold(intermediatePose1);
        ballMechanism.barDown();
        ballMechanism.startIntake();
        waitSeconds(0.3, "4/16: Lowering bar & starting intake");

        // --- Action 5: Drive to intake position 1 (11.22, 43.26) @ 179.39° at 0.4x speed (with 1.0s timeout if blocked) ---
        followPathWithTimeout(pathIntake1, "5/16: Driving to Intake 1 (11.22, 43.26) at 0.4x speed", 0.7);

        // --- Action 6: Intaking & Jiggle Sequence ---
        performIntakeJiggle("6", 0.25);

        // --- Action 7: Drive back to intermediate position 1 (21.69, 43.26) and raise bar ---
        Path pathBackToIntermediate1 = line(follower.pose(), intermediatePose1).linear(follower.pose().heading(), Math.toRadians(180));
        followPath(pathBackToIntermediate1, "7/16: Returning to Intermediate 1 (21.69, 43.26)");
        follower.hold(intermediatePose1);
        ballMechanism.barUp();

        // --- Action 8: Drive to shoot position 2 (57.36, 123.94) through waypoint (25, 97.91) ---
        ballMechanism.setTargetShootRpm(shoot2Rpm); // Set RPM for 2nd shooting location
        followPath(pathShoot2, "8/16: Driving to Shoot Position 2 (57.36, 123.94) via Waypoint (25, 97.91)");

        // --- Action 9: Shoot 4 balls ---
        follower.hold(shootPose2);
        waitSeconds(0.1, "Settling before second shot");
        shootBalls(4, 5.0, "9/16: Shooting up to 4 balls");

        // --- Action 10: Turn in place to heading 90°, hold 0.5s, lower bar, and start intake ---
        follower.hold(turnPose);
        ballMechanism.barDown();
        ballMechanism.startIntake();
        waitSeconds(0.3, "10/16: Turning to 90°, lowering bar & starting intake");

        // --- Action 11: Drive to intake position 2 (44.96, 121.93) @ 87.3° at 0.4x speed (with 1.0s timeout if blocked) ---
        followPathWithTimeout(pathIntake2, "11/17: Driving to Intake 2 (44.96, 121.93) at 0.4x speed", 0.7);

        // --- Action 12: Intaking & Jiggle Sequence ---
        performIntakeJiggle("12", 0.6);
        
        // --- Action 13: Drive back to (45, 115) @ 90° to raise the bar ---
        Path pathRaiseBar2 = line(follower.pose(), barRaisePose2).linear(follower.pose().heading(), Math.toRadians(90));
        followPath(pathRaiseBar2, "13/17: Driving to (45, 115) to raise bar");
        follower.hold(barRaisePose2);
        ballMechanism.barUp();
        waitSeconds(0.5, "13.5/17: Raising bar");

        // --- Action 14: Drive back to shoot position 2 (57.36, 123.94) ---
        Path pathBackToShoot2 = line(follower.pose(), shootPose2).linear(follower.pose().heading(), shoot2Heading);
        followPath(pathBackToShoot2, "14/17: Returning to Shoot Position 2 (57.36, 123.94)");

        // --- Action 15: Shoot 4 balls ---
        follower.hold(shootPose2);
        waitSeconds(0.1, "Settling before third shot");
        shootBalls(4, 5.0, "15/17: Shooting up to 4 balls");

        // --- Action 16: Drive to handoff position (6.7, 84.81) @ 0° ---
        followPathWithTimeout(pathHandoff, "16/17: Driving to Handoff Position (6.7, 84.81)", 1.5);

        // --- Action 17: Complete stop, wait 0.2s, and hand off pose ---
        follower.hold(handoffPose);
        waitSeconds(0.2, "17/17: Complete stop at handoff position");

        // Check if the robot was still moving right before handoff (e.g., if the 30s timer cut it off early)
        double linearSpeed = follower.velocity().toVector2D().magnitude();
        double angularSpeed = Math.abs(follower.velocity().omega);
        boolean wasMoving = (linearSpeed > 1.0 || angularSpeed > Math.toRadians(5.0));

        follower.stop();
        ballMechanism.idle();

        // Preserve end pose for TeleOp handoff (add offset to counter drift ONLY if it was still moving)
        Pose actualPose = follower.pose();
        double xOffset = wasMoving ? -0.15 : 0.0;
        double yOffset = wasMoving ? -4.0 : 0.0;
        Pose finalPose = new Pose(actualPose.x() + xOffset, actualPose.y() + yOffset, actualPose.heading());
        OpModeStorage.autonomousEndPose = finalPose;
        SpectrixTeleOp.startingPose = finalPose;

        // No while loop holding the opmode active, allow FTC SDK to exit naturally
        telemetry.addData("Status", "2tipAuto Complete!");
        telemetry.addData("Final Saved Pose", String.format(Locale.US, "X: %.2f in, Y: %.2f in, H: %.2f°", finalPose.x(), finalPose.y(), Math.toDegrees(finalPose.heading())));
        telemetry.update();
    }

    private void followPath(Path path, String stepName) {
        follower.follow(path);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            ballMechanism.update();

            Pose pose = follower.pose();
            telemetry.addData("Step", stepName);
            telemetry.addData("Position", String.format(Locale.US, "X: %.2f, Y: %.2f, H: %.2f°", pose.x(), pose.y(), Math.toDegrees(pose.heading())));
            telemetry.addData("Velocity", follower.velocity());
            telemetry.update();
        }
    }

    /**
     * Helper function to follow a path to completion or timeout when the robot gets stuck.
     */
    private void followPathWithTimeout(Path path, String stepName, double timeoutIfStuckSeconds) {
        follower.follow(path);
        ElapsedTime timer = new ElapsedTime();
        Pose lastPose = follower.pose();
        double lastMovedTime = timer.seconds();
        
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            ballMechanism.update();

            Pose pose = follower.pose();
            
            // Check if we've moved significantly (>0.5 inches)
            if (Math.hypot(pose.x() - lastPose.x(), pose.y() - lastPose.y()) > 0.5) {
                lastPose = pose;
                lastMovedTime = timer.seconds();
            } else if (timer.seconds() - lastMovedTime > timeoutIfStuckSeconds) {
                telemetry.addLine("ROBOT STUCK: Breaking path early.");
                follower.stop(); // stop moving and exit early
                break;
            }

            telemetry.addData("Step", stepName);
            telemetry.addData("Position", String.format(Locale.US, "X: %.2f, Y: %.2f, H: %.2f°", pose.x(), pose.y(), Math.toDegrees(pose.heading())));
            telemetry.addData("Velocity", follower.velocity());
            telemetry.update();
        }
    }

    private void shootBalls(int targetBalls, double timeoutSeconds, String stepName) {
        ballMechanism.startShooting();
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < timeoutSeconds && ballMechanism.getBallsShotCount() < targetBalls) {
            follower.update();
            ballMechanism.update();

            Pose pose = follower.pose();
            telemetry.addData("Step", stepName);
            telemetry.addData("Shooting Progress", String.format(Locale.US, "Balls: %d / %d (%.1f / %.1f sec)", ballMechanism.getBallsShotCount(), targetBalls, timer.seconds(), timeoutSeconds));
            telemetry.addData("Shooter RPM", String.format(Locale.US, "%.0f / %.0f RPM", ballMechanism.getCurrentShooterRpm(), ballMechanism.getTargetShootRpm()));
            telemetry.addData("Position", String.format(Locale.US, "X: %.2f, Y: %.2f, H: %.2f°", pose.x(), pose.y(), Math.toDegrees(pose.heading())));
            telemetry.update();
        }
        // Force the mechanism back to idle once all balls are shot or timeout hits
        ballMechanism.idle();
    }

    private void waitSeconds(double seconds, String stepName) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            follower.update();
            ballMechanism.update();

            telemetry.addData("Step", stepName);
            telemetry.addData("Wait Progress", String.format(Locale.US, "%.1f / %.1f sec", timer.seconds(), seconds));
            telemetry.addData("Position", String.format(Locale.US, "X: %.2f, Y: %.2f, H: %.2f°", follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading())));
            telemetry.update();
        }
    }

    private void performIntakeJiggle(String stepPrefix, double initialWaitSeconds) {
        // Wait before jiggle
        waitSeconds(initialWaitSeconds, stepPrefix + ".1: Intaking for " + initialWaitSeconds + " seconds");
        
        // Backward 4 inches
        Pose currentPose = follower.pose();
        Pose backwardPose = new Pose(
                currentPose.x() - 4.0 * Math.cos(currentPose.heading()),
                currentPose.y() - 4.0 * Math.sin(currentPose.heading()),
                currentPose.heading()
        );
        Path pathBackward = line(currentPose, backwardPose).linear(currentPose.heading(), backwardPose.heading())
                .with(Constants.foresightConfig.maxPathSpeed.at(0.40));
        followPathWithTimeout(pathBackward, stepPrefix + ".2: Driving backward 4 inches", 0.4);

        // Forward 4 inches
        Pose currentPoseAfterBack = follower.pose();
        Pose forwardPose = new Pose(
                currentPoseAfterBack.x() + 4.0 * Math.cos(currentPoseAfterBack.heading()),
                currentPoseAfterBack.y() + 4.0 * Math.sin(currentPoseAfterBack.heading()),
                currentPoseAfterBack.heading()
        );
        Path pathForward = line(currentPoseAfterBack, forwardPose).linear(currentPoseAfterBack.heading(), forwardPose.heading())
                .with(Constants.foresightConfig.maxPathSpeed.at(0.40));
        followPathWithTimeout(pathForward, stepPrefix + ".3: Driving forward 4 inches", 0.4);
        
        ballMechanism.idle(); // Turn intake off after jiggle
    }
}
