package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

public class OpModeStorage {
    public static Pose autonomousEndPose = new Pose(0, 0, 0);
    // default pose to avoid null errors
    
    // Global Turret Calibration Preservation across OpModes (Auto to TeleOp handoff)
    public static boolean turretCalibrated = false;
    public static int turretEncoderOffset = 0;
}
