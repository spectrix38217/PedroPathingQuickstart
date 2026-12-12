package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import static com.pedropathing.api.Paths.line;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Locale;

/**
 * SpectrixAutoPositionA - Autonomous OpMode for Position A starting location.
 *
 * <p>Execution Flow:
 * 1. Drive to shooting position (33.39, -10.87) facing 70° heading.
 * 2. Shoot 4 times at 4500 RPM.
 * 3. Drive to waypoint (7, 40).
 * 4. Drive to final handoff position (4, 80) facing 0° heading and hand off.
 * 5. Save final pose to OpModeStorage & SpectrixTeleOp.startingPose upon completion.
 */
@SuppressWarnings("unused")
@Autonomous(name = "SpectrixAuto Position A", group = "Autonomous")
public class SpectrixAutoPositionA extends LinearOpMode {

    private Follower follower;
    private BallMechanism ballMechanism;

    @Override
    public void runOpMode() throws InterruptedException {
        follower = Constants.create(hardwareMap);
        ballMechanism = new BallMechanism(hardwareMap);
        AutoAim.load(hardwareMap.appContext);

        Pose startPose = new Pose(0, 22.64, 0); // Starting position for Position A
        follower.setPose(startPose);

        // Path 1: Drive to shooting position: X: 33.39 in, Y: 11.77 in
        double shootHeading = AutoAim.getInterpolatedHeadingRadians(33.39, 11.77);
        double shootRpm = AutoAim.getInterpolatedRpm(33.39, 11.77);
        ballMechanism.setTargetShootRpm(shootRpm); // Set shooting RPM

        Pose shootPose = new Pose(33.39, 11.77, shootHeading);
        Path pathShoot = line(startPose, shootPose).linear(0, shootHeading);

        // Path 2: Drive from shoot position to (19.53, 40.55)
        Pose intermediate1 = new Pose(19.53, 40.55, Math.toRadians(180));
        Path pathIntermediate1 = line(shootPose, intermediate1).linear(shootHeading, Math.toRadians(180));

        // Path 3: Drive to intake (11.3, 37.64) at 0.4x speed
        Pose intakePose = new Pose(11, 37.64, Math.toRadians(180));
        Path pathIntake = line(intermediate1, intakePose).linear(Math.toRadians(180), Math.toRadians(180))
                .with(Constants.foresightConfig.maxPathSpeed.at(0.40));



        // Path 5: Drive to handoff position: X: 6.0 in, Y: 88.64 in, Heading: 0°
        Pose handoffPose = new Pose(6, 88.64, 0);
        Path pathHandoff = line(intermediate1, handoffPose).linear(Math.toRadians(180), 0);

        telemetry.addData("Status", "SpectrixAuto Position A Initialized & Ready!");
        telemetry.addData("Start Pose", startPose);
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // --- Action 1: Drive to shooting position (33.39, -10.87) @ 62.5° ---
        followPath(pathShoot, "1/9: Driving to Shoot Position (33.39, -10.87) @ 62.5°");

        // Hold position during shooting to resist recoil
        follower.hold(shootPose);

        // --- Action 2: Shoot 4 times (runs shooter flywheel & feeds balls for 4.0 seconds) ---
        shootBalls(4.0, "2/9: Shooting 4 Balls");

        // --- Action 3: Drive to intermediate1 (19.53, -4.73) @ 180° ---
        followPath(pathIntermediate1, "3/9: Driving to (19.53, -4.73)");

        // --- Action 4: Lower bar, turn intake on, wait 1 second for bar to lower ---
        follower.hold(intermediate1);
        ballMechanism.barDown();
        ballMechanism.startIntake();
        waitSeconds(1.0, "4/9: Waiting for bar to lower");

        // --- Action 5: Drive to intake at 0.4x speed (with 1.0s timeout if blocked) ---
        followPathWithTimeout(pathIntake, "5/9: Driving to intake (11.3, -7.64) at 0.4x speed", 1.0);

        // --- Action 6: Intaking & Jiggle Sequence ---
        follower.hold(follower.pose());
        performIntakeJiggle("6", 1.5);

        // --- Action 7: Drive back to intermediate1 and raise bar ---
        Path pathBackToIntermediate = line(follower.pose(), intermediate1).linear(follower.pose().heading(), Math.toRadians(180));
        followPath(pathBackToIntermediate, "7/9: Driving back to (19.53, -4.73)");
        follower.hold(intermediate1);
        ballMechanism.barUp();

        // --- Action 8: Drive to handoff position (6, 43.36) @ 0° heading ---
        followPath(pathHandoff, "8/9: Driving to Handoff (6, 43.36)");

        // --- Action 9: Ensure we are facing 0° ---
        follower.hold(handoffPose);
        waitSeconds(1.5, "9/9: Holding 0° heading at handoff position");

        follower.stop();
        ballMechanism.idle();

        Pose finalPose = follower.pose();
        OpModeStorage.autonomousEndPose = finalPose;
        SpectrixTeleOp.startingPose = finalPose;

        while (opModeIsActive()) {
            follower.update();
            ballMechanism.update();
            ballMechanism.getRgbLight().cyclePurpleCyan(0.5);

            telemetry.addData("Status", "Autonomous Position A Complete!");
            telemetry.addData("Final Saved Pose", String.format(Locale.US, "X: %.2f in, Y: %.2f in, H: %.2f°", finalPose.x(), finalPose.y(), Math.toDegrees(finalPose.heading())));
            telemetry.update();
        }
    }

    /**
     * Helper function to follow a path to completion while continuously updating
     * the follower, localizer, and ball mechanism subsystem.
     */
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

    /**
     * Helper function to execute shooting sequence for a given duration.
     */
    @SuppressWarnings({"SameParameterValue", "unused"})
    private void shootBalls(double durationSeconds, String stepName) {
        ballMechanism.startShooting();
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < durationSeconds) {
            follower.update();
            ballMechanism.update();

            Pose pose = follower.pose();
            telemetry.addData("Step", stepName);
            telemetry.addData("Shooting Progress", String.format(Locale.US, "%.1f / %.1f sec", timer.seconds(), durationSeconds));
            telemetry.addData("Shooter RPM", String.format(Locale.US, "%.0f / %.0f RPM", ballMechanism.getCurrentShooterRpm(), ballMechanism.getTargetShootRpm()));
            telemetry.addData("Position", String.format(Locale.US, "X: %.2f, Y: %.2f, H: %.2f°", pose.x(), pose.y(), Math.toDegrees(pose.heading())));
            telemetry.update();
        }
        ballMechanism.idle();
    }

    /**
     * Helper function to pause execution for a given duration in seconds.
     * Keeps follower.update() running during pauses so odometry tracking remains active.
     */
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
