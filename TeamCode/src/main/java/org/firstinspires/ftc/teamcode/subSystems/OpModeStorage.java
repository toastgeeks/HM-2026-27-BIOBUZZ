package org.firstinspires.ftc.teamcode.subSystems;


import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.subSystems.Misc.Alliance;
public class OpModeStorage {
    public static Pose autonomousEndPose = new Pose(0, 0, 0);
    public static Alliance autonomousAlliance = Alliance.RED; // default pose to avoid null errors
    public static boolean autonomousAllianceSelected = false; //stores if an alliance has been selected to prevent disconnection reset errors
}
