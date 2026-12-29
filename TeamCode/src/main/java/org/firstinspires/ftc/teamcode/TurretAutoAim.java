package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

public class TurretAutoAim {

    public static boolean isInArea(double robotPoseX, double robotPoseY, double robotHeadingDegrees) {
        double angle = getTargetAngleDegrees(robotPoseX, robotPoseY, robotHeadingDegrees);
        // The turret can shoot as long as it doesn't hit its physical rotation limits
        return angle >= Constants.Turret.TURRET_MIN_ANGLE && angle <= Constants.Turret.TURRET_MAX_ANGLE;
    }

    public static double getTargetAngleDegrees(double robotPoseX, double robotPoseY, double robotHeadingDegrees) {
        double fieldX = robotPoseX + Constants.Turret.ROBOT_ORIGIN_OFFSET_X;
        double fieldY = robotPoseY + Constants.Turret.ROBOT_ORIGIN_OFFSET_Y;

        double targetX = Constants.Turret.HIVE_CELL_X;
        double targetY;
        if (fieldY < Constants.Turret.FIELD_WIDTH_Y / 2.0) {
            targetY = Constants.Turret.HIVE_CELL_1_Y;
        } else {
            targetY = Constants.Turret.HIVE_CELL_2_Y;
        }

        double robotHeadingRads = Math.toRadians(robotHeadingDegrees);

        // Turret offset in field coordinates (rotated by robot heading)
        double turretFieldX = fieldX + (Constants.Turret.TURRET_OFFSET_X * Math.cos(robotHeadingRads) 
                                     - Constants.Turret.TURRET_OFFSET_Y * Math.sin(robotHeadingRads));
        double turretFieldY = fieldY + (Constants.Turret.TURRET_OFFSET_X * Math.sin(robotHeadingRads) 
                                     + Constants.Turret.TURRET_OFFSET_Y * Math.cos(robotHeadingRads));

        // Calculate angle to target from turret
        double deltaX = targetX - turretFieldX;
        double deltaY = targetY - turretFieldY;
        double targetFieldAngleRads = Math.atan2(deltaY, deltaX);
        
        double targetFieldAngleDegrees = Math.toDegrees(targetFieldAngleRads);
        // Invert relative angle calculation because on this turret hardware:
        // CCW direction = Negative degrees, CW direction = Positive degrees
        double turretRelativeAngleDegrees = robotHeadingDegrees - targetFieldAngleDegrees;
        
        // Normalize angle to [-180, 180]
        while (turretRelativeAngleDegrees > 180.0) turretRelativeAngleDegrees -= 360.0;
        while (turretRelativeAngleDegrees < -180.0) turretRelativeAngleDegrees += 360.0;
        
        return turretRelativeAngleDegrees;
    }

    public static double getTargetRpm(double robotPoseX, double robotPoseY) {
        // Fallback RPM; eventually this could be interpolated using distance to the cell.
        // If StaticAutoAim JSON has calibration data available, use its interpolated RPM.
        if (StaticAutoAim.isLoadedFromJson() && StaticAutoAim.isInArea(robotPoseX, robotPoseY)) {
            return StaticAutoAim.getInterpolatedRpm(robotPoseX, robotPoseY);
        }
        return 4250.0;
    }
}