package org.firstinspires.ftc.teamcode;

import android.content.Context;
import org.json.JSONArray;
import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.pedro.Constants;

public class TurretAutoAim {

    public static class DistanceRpmPoint {
        public double distance;
        public double rpm;

        public DistanceRpmPoint(double distance, double rpm) {
            this.distance = distance;
            this.rpm = rpm;
        }
    }

    private static List<DistanceRpmPoint> distanceRpmPoints = new ArrayList<>();
    static {
        distanceRpmPoints.add(new DistanceRpmPoint(31.0, 4400.0));
        distanceRpmPoints.add(new DistanceRpmPoint(37.0, 4450.0));
        distanceRpmPoints.add(new DistanceRpmPoint(51.0, 4550.0));
        distanceRpmPoints.add(new DistanceRpmPoint(67.0, 4750.0));
        distanceRpmPoints.add(new DistanceRpmPoint(72.0, 5050.0));
    }
    private static boolean loadedFromJson = false;

    private static final String EXTERNAL_CONFIG_PATH = "/sdcard/FIRST/turret_auto_aim_config.json";
    private static final String ASSET_CONFIG_NAME = "turret_auto_aim_config.json";

    public static boolean isInArea(double robotPoseX, double robotPoseY, double robotHeadingDegrees) {
        double fieldY = robotPoseY + Constants.Turret.ROBOT_ORIGIN_OFFSET_Y;
        if (fieldY >= Constants.Turret.AIM_ZONE_MIN_Y && fieldY <= Constants.Turret.AIM_ZONE_MAX_Y) {
            return false; // Center of field (48" - 96") is out of auto-aim zone
        }
        double angle = getTargetAngleDegrees(robotPoseX, robotPoseY, robotHeadingDegrees);
        if (Double.isNaN(angle)) return false;
        return angle >= Constants.Turret.TURRET_MIN_ANGLE && angle <= Constants.Turret.TURRET_MAX_ANGLE;
    }

    public static boolean isYInArea(double robotPoseY) {
        double fieldY = robotPoseY + Constants.Turret.ROBOT_ORIGIN_OFFSET_Y;
        return fieldY < Constants.Turret.AIM_ZONE_MIN_Y || fieldY > Constants.Turret.AIM_ZONE_MAX_Y;
    }

    public static boolean isAtPhysicalLimit(double robotPoseX, double robotPoseY, double robotHeadingDegrees) {
        double angle = getTargetAngleDegrees(robotPoseX, robotPoseY, robotHeadingDegrees);
        if (Double.isNaN(angle)) return false;
        return angle < Constants.Turret.TURRET_MIN_ANGLE || angle > Constants.Turret.TURRET_MAX_ANGLE;
    }

    public static double getTargetAngleDegrees(double robotPoseX, double robotPoseY, double robotHeadingDegrees) {
        double fieldX = robotPoseX + Constants.Turret.ROBOT_ORIGIN_OFFSET_X;
        double fieldY = robotPoseY + Constants.Turret.ROBOT_ORIGIN_OFFSET_Y;

        double targetX = Constants.Turret.HIVE_CELL_X;
        double targetY;
        if (fieldY < Constants.Turret.AIM_ZONE_MIN_Y) {
            targetY = Constants.Turret.HIVE_CELL_1_Y;
        } else if (fieldY > Constants.Turret.AIM_ZONE_MAX_Y) {
            targetY = Constants.Turret.HIVE_CELL_2_Y;
        } else {
            return Double.NaN; // Center zone (48" to 96") -> out of zone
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

    /**
     * Loads calibration configuration from JSON asset file (or /sdcard/FIRST/turret_auto_aim_config.json).
     */
    public static void load(Context context) {
        String jsonStr = null;

        // 1. Try reading external override on SD card
        File externalFile = new File(EXTERNAL_CONFIG_PATH);
        if (externalFile.exists()) {
            try (BufferedReader reader = new BufferedReader(new FileReader(externalFile))) {
                StringBuilder sb = new StringBuilder();
                String line;
                while ((line = reader.readLine()) != null) sb.append(line);
                jsonStr = sb.toString();
            } catch (Exception ignored) {}
        }

        // 2. Fall back to bundled APK asset
        if (jsonStr == null && context != null) {
            try (InputStream is = context.getAssets().open(ASSET_CONFIG_NAME);
                 BufferedReader reader = new BufferedReader(new InputStreamReader(is))) {
                StringBuilder sb = new StringBuilder();
                String line;
                while ((line = reader.readLine()) != null) sb.append(line);
                jsonStr = sb.toString();
            } catch (Exception ignored) {}
        }

        if (jsonStr != null) {
            try {
                JSONArray jsonArray = null;
                jsonStr = jsonStr.trim();
                if (jsonStr.startsWith("[")) {
                    jsonArray = new JSONArray(jsonStr);
                } else {
                    JSONObject root = new JSONObject(jsonStr);
                    if (root.has("distanceRpmMap")) {
                        jsonArray = root.getJSONArray("distanceRpmMap");
                    } else if (root.has("points")) {
                        jsonArray = root.getJSONArray("points");
                    }
                }
                if (jsonArray != null) {
                    List<DistanceRpmPoint> parsedPoints = parsePoints(jsonArray);
                    if (!parsedPoints.isEmpty()) {
                        Collections.sort(parsedPoints, (p1, p2) -> Double.compare(p1.distance, p2.distance));
                        distanceRpmPoints = parsedPoints;
                        loadedFromJson = true;
                    }
                }
            } catch (Exception ignored) {}
        }
    }

    private static List<DistanceRpmPoint> parsePoints(JSONArray jsonArray) throws Exception {
        List<DistanceRpmPoint> list = new ArrayList<>();
        for (int i = 0; i < jsonArray.length(); i++) {
            JSONObject obj = jsonArray.getJSONObject(i);
            double dist = obj.has("distance") ? obj.getDouble("distance") : obj.getDouble("x");
            double rpm = obj.has("rpm") ? obj.getDouble("rpm") : obj.getDouble("shootTargetRpm");
            list.add(new DistanceRpmPoint(dist, rpm));
        }
        return list;
    }

    public static boolean isLoadedFromJson() {
        return loadedFromJson;
    }

    public static double getInterpolatedRpmFromDistance(double distanceInches) {
        if (distanceRpmPoints == null || distanceRpmPoints.isEmpty()) {
            return 4250.0;
        }
        int n = distanceRpmPoints.size();
        if (distanceInches <= distanceRpmPoints.get(0).distance) {
            return distanceRpmPoints.get(0).rpm;
        }
        if (distanceInches >= distanceRpmPoints.get(n - 1).distance) {
            return distanceRpmPoints.get(n - 1).rpm;
        }

        for (int i = 0; i < n - 1; i++) {
            DistanceRpmPoint p1 = distanceRpmPoints.get(i);
            DistanceRpmPoint p2 = distanceRpmPoints.get(i + 1);
            if (distanceInches >= p1.distance && distanceInches <= p2.distance) {
                double span = p2.distance - p1.distance;
                if (Math.abs(span) < 1e-6) return p1.rpm;
                double t = (distanceInches - p1.distance) / span;
                return p1.rpm + t * (p2.rpm - p1.rpm);
            }
        }

        return distanceRpmPoints.get(n - 1).rpm;
    }

    public static double getTargetRpm(double robotPoseX, double robotPoseY, double robotHeadingDegrees) {
        double distance = getDistanceToTargetInches(robotPoseX, robotPoseY, robotHeadingDegrees);
        return getInterpolatedRpmFromDistance(distance);
    }

    public static double getTargetRpm(double robotPoseX, double robotPoseY) {
        return getTargetRpm(robotPoseX, robotPoseY, 0.0);
    }

    public static double getDistanceToTargetInches(double robotPoseX, double robotPoseY, double robotHeadingDegrees) {
        double fieldX = robotPoseX + Constants.Turret.ROBOT_ORIGIN_OFFSET_X;
        double fieldY = robotPoseY + Constants.Turret.ROBOT_ORIGIN_OFFSET_Y;

        double targetX = Constants.Turret.HIVE_CELL_X;
        double targetY;
        if (fieldY <= 72.0) {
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

        // Calculate distance to target from turret
        double deltaX = targetX - turretFieldX;
        double deltaY = targetY - turretFieldY;
        return Math.hypot(deltaX, deltaY);
    }
}
