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
import java.util.Arrays;
import java.util.Comparator;
import java.util.List;

public class AutoAim {

    public static class Point3D {
        public double x, y, headingDeg, shootTargetRpm;
        public Point3D(double x, double y, double headingDeg, double shootTargetRpm) {
            this.x = x;
            this.y = y;
            this.headingDeg = headingDeg;
            this.shootTargetRpm = shootTargetRpm;
        }
    }

    public static class Triangle {
        public Point3D p1, p2, p3;
        public Triangle(Point3D p1, Point3D p2, Point3D p3) {
            this.p1 = p1;
            this.p2 = p2;
            this.p3 = p3;
        }

        public boolean contains(double x, double y) {
            double denom = (p2.y - p3.y) * (p1.x - p3.x) + (p3.x - p2.x) * (p1.y - p3.y);
            if (Math.abs(denom) < 1e-9) return false;
            double l1 = ((p2.y - p3.y) * (x - p3.x) + (p3.x - p2.x) * (y - p3.y)) / denom;
            double l2 = ((p3.y - p1.y) * (x - p3.x) + (p1.x - p3.x) * (y - p3.y)) / denom;
            double l3 = 1.0 - l1 - l2;
            return l1 >= -1e-5 && l2 >= -1e-5 && l3 >= -1e-5;
        }

        public double interpolateHeading(double x, double y) {
            double denom = (p2.y - p3.y) * (p1.x - p3.x) + (p3.x - p2.x) * (p1.y - p3.y);
            double l1 = ((p2.y - p3.y) * (x - p3.x) + (p3.x - p2.x) * (y - p3.y)) / denom;
            double l2 = ((p3.y - p1.y) * (x - p3.x) + (p1.x - p3.x) * (y - p3.y)) / denom;
            double l3 = 1.0 - l1 - l2;
            return l1 * p1.headingDeg + l2 * p2.headingDeg + l3 * p3.headingDeg;
        }

        public double interpolateRpm(double x, double y) {
            double denom = (p2.y - p3.y) * (p1.x - p3.x) + (p3.x - p2.x) * (p1.y - p3.y);
            double l1 = ((p2.y - p3.y) * (x - p3.x) + (p3.x - p2.x) * (y - p3.y)) / denom;
            double l2 = ((p3.y - p1.y) * (x - p3.x) + (p1.x - p3.x) * (y - p3.y)) / denom;
            double l3 = 1.0 - l1 - l2;
            return l1 * p1.shootTargetRpm + l2 * p2.shootTargetRpm + l3 * p3.shootTargetRpm;
        }
    }

    // Default Fallback Calibration Points
    private static Point3D[] area1Points = new Point3D[] {
        new Point3D(3.39, 1.89, 39.29, 4550.0),
        new Point3D(16.50, 27.36, 24.84, 4350.0),
        new Point3D(51.65, -3.74, 90.00, 4350.0),
        new Point3D(54.61, 12.44, 84.80, 4250.0),
        new Point3D(101.38, -1.85, 137.90, 4550.0),
        new Point3D(96.02, 13.07, 140.81, 4350.0)
    };

    private static Point3D[] area2Points = new Point3D[] {
        new Point3D(7.01, 126.14, 317.21, 4650.0),
        new Point3D(57.20, 128.78, 268.96, 4350.0),
        new Point3D(56.46, 110.98, 267.05, 4250.0),
        new Point3D(13.15, 107.95, 326.78, 4350.0),
        new Point3D(105.16, 123.31, 222.72, 4650.0),
        new Point3D(95.24, 107.01, 213.33, 4450.0)
    };

    private static Triangle[] area1Triangles = createMeshTriangles(area1Points);
    private static Triangle[] area2Triangles = createMeshTriangles(area2Points);
    private static boolean loadedFromJson = false;

    private static final String EXTERNAL_CONFIG_PATH = "/sdcard/FIRST/auto_aim_config.json";
    private static final String ASSET_CONFIG_NAME = "auto_aim_config.json";

    /**
     * Loads calibration configuration from JSON asset file (or /sdcard/FIRST/auto_aim_config.json).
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
                JSONObject root = new JSONObject(jsonStr);
                if (root.has("area1")) {
                    area1Points = parsePoints(root.getJSONArray("area1"));
                    area1Triangles = createMeshTriangles(area1Points);
                }
                if (root.has("area2")) {
                    area2Points = parsePoints(root.getJSONArray("area2"));
                    area2Triangles = createMeshTriangles(area2Points);
                }
                loadedFromJson = true;
            } catch (Exception ignored) {}
        }
    }

    private static Point3D[] parsePoints(JSONArray jsonArray) throws Exception {
        Point3D[] pts = new Point3D[jsonArray.length()];
        for (int i = 0; i < jsonArray.length(); i++) {
            JSONObject obj = jsonArray.getJSONObject(i);
            pts[i] = new Point3D(
                obj.getDouble("x"),
                obj.getDouble("y"),
                obj.getDouble("headingDeg"),
                obj.getDouble("shootTargetRpm")
            );
        }
        return pts;
    }

    public static boolean isLoadedFromJson() {
        return loadedFromJson;
    }

    /**
     * Programmatically generates mesh triangles from a set of calibration points.
     * Sorts points into pairs along the X axis and builds non-overlapping triangles.
     */
    private static Triangle[] createMeshTriangles(Point3D[] rawPoints) {
        if (rawPoints == null || rawPoints.length < 4) return new Triangle[0];

        Point3D[] pts = rawPoints.clone();
        Arrays.sort(pts, Comparator.comparingDouble(p -> p.x));

        int numCols = pts.length / 2;
        Point3D[] bottom = new Point3D[numCols];
        Point3D[] top = new Point3D[numCols];

        for (int i = 0; i < numCols; i++) {
            Point3D p1 = pts[i * 2];
            Point3D p2 = pts[i * 2 + 1];
            bottom[i] = (p1.y <= p2.y) ? p1 : p2;
            top[i]    = (p1.y >  p2.y) ? p1 : p2;
        }

        List<Triangle> list = new ArrayList<>();
        for (int i = 0; i < numCols - 1; i++) {
            list.add(new Triangle(bottom[i], top[i], bottom[i + 1]));
            list.add(new Triangle(top[i], bottom[i + 1], top[i + 1]));
        }

        return list.toArray(new Triangle[0]);
    }

    /**
     * Checks if the given (x, y) position is inside any defined auto-aim area.
     */
    public static boolean isInArea(double x, double y) {
        for (Triangle t : area1Triangles) {
            if (t.contains(x, y)) return true;
        }
        for (Triangle t : area2Triangles) {
            if (t.contains(x, y)) return true;
        }
        return false;
    }

    /**
     * Calculates the interpolated heading in radians for the given (x, y) position
     * when inside a valid auto-aim area.
     */
    public static double getInterpolatedHeadingRadians(double x, double y) {
        for (Triangle t : area1Triangles) {
            if (t.contains(x, y)) return Math.toRadians(t.interpolateHeading(x, y));
        }
        for (Triangle t : area2Triangles) {
            if (t.contains(x, y)) return Math.toRadians(t.interpolateHeading(x, y));
        }
        return 0.0;
    }

    /**
     * Calculates the interpolated target RPM for the given (x, y) position
     * when inside a valid auto-aim area.
     */
    public static double getInterpolatedRpm(double x, double y) {
        for (Triangle t : area1Triangles) {
            if (t.contains(x, y)) return t.interpolateRpm(x, y);
        }
        for (Triangle t : area2Triangles) {
            if (t.contains(x, y)) return t.interpolateRpm(x, y);
        }
        return 4250.0;
    }
}
