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
import java.util.List;

public class StaticAutoAim {

    public static class Point3D {
        public double x, y, headingDeg, shootTargetRpm;
        public Point3D(double x, double y, double headingDeg, double shootTargetRpm) {
            this.x = x;
            this.y = y;
            this.headingDeg = headingDeg;
            this.shootTargetRpm = shootTargetRpm;
        }
    }

    public static class Edge {
        public Point3D p1, p2;
        public Edge(Point3D p1, Point3D p2) {
            this.p1 = p1;
            this.p2 = p2;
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

        public boolean circumcircleContains(Point3D p) {
            double ax = p1.x, ay = p1.y;
            double bx = p2.x, by = p2.y;
            double cx = p3.x, cy = p3.y;

            double d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by));
            if (Math.abs(d) < 1e-9) return false;

            double aSq = ax * ax + ay * ay;
            double bSq = bx * bx + by * by;
            double cSq = cx * cx + cy * cy;

            double ux = (aSq * (by - cy) + bSq * (cy - ay) + cSq * (ay - by)) / d;
            double uy = (aSq * (cx - bx) + bSq * (ax - cx) + cSq * (bx - ax)) / d;

            double rSq = (ax - ux) * (ax - ux) + (ay - uy) * (ay - uy);
            double distSq = (p.x - ux) * (p.x - ux) + (p.y - uy) * (p.y - uy);

            return distSq <= rSq + 1e-7;
        }

        public boolean hasEdge(Edge e) {
            return (p1 == e.p1 || p2 == e.p1 || p3 == e.p1) && (p1 == e.p2 || p2 == e.p2 || p3 == e.p2);
        }
    }

    private static Point3D[] area1Points = new Point3D[0];
    private static Point3D[] area2Points = new Point3D[0];
    private static Triangle[] area1Triangles = new Triangle[0];
    private static Triangle[] area2Triangles = new Triangle[0];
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
     * Generates a 2D Delaunay Triangulation mesh from an arbitrary set of calibration points using Bowyer-Watson.
     * Works for any number of points in any complex 2D layout.
     */
    private static Triangle[] createMeshTriangles(Point3D[] rawPoints) {
        if (rawPoints == null || rawPoints.length < 3) return new Triangle[0];

        // Super-triangle enclosing all 2D field coordinates
        Point3D s1 = new Point3D(-1000.0, -1000.0, 0, 0);
        Point3D s2 = new Point3D(1000.0, -1000.0, 0, 0);
        Point3D s3 = new Point3D(0.0, 1000.0, 0, 0);

        List<Triangle> triangulation = new ArrayList<>();
        triangulation.add(new Triangle(s1, s2, s3));

        for (Point3D p : rawPoints) {
            List<Triangle> badTriangles = new ArrayList<>();
            for (Triangle t : triangulation) {
                if (t.circumcircleContains(p)) {
                    badTriangles.add(t);
                }
            }

            List<Edge> polygon = new ArrayList<>();
            for (Triangle t : badTriangles) {
                Edge[] edges = new Edge[] {
                    new Edge(t.p1, t.p2),
                    new Edge(t.p2, t.p3),
                    new Edge(t.p3, t.p1)
                };
                for (Edge e : edges) {
                    boolean shared = false;
                    for (Triangle other : badTriangles) {
                        if (other == t) continue;
                        if (other.hasEdge(e)) {
                            shared = true;
                            break;
                        }
                    }
                    if (!shared) {
                        polygon.add(e);
                    }
                }
            }

            for (Triangle t : badTriangles) {
                triangulation.remove(t);
            }

            for (Edge e : polygon) {
                triangulation.add(new Triangle(e.p1, e.p2, p));
            }
        }

        // Filter out triangles sharing vertices with the Super-triangle
        List<Triangle> result = new ArrayList<>();
        for (Triangle t : triangulation) {
            if (t.p1 == s1 || t.p1 == s2 || t.p1 == s3 ||
                t.p2 == s1 || t.p2 == s2 || t.p2 == s3 ||
                t.p3 == s1 || t.p3 == s2 || t.p3 == s3) {
                continue;
            }
            result.add(t);
        }

        return result.toArray(new Triangle[0]);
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