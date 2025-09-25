package org.firstinspires.ftc.teamcode.Components;

public class GlobalData {

    /* =========================
       ENUMS
       ========================= */

    public enum Alliance {
        RED,
        BLUE
    }

    public enum OpModeType {
        AUTONOMOUS,
        TELEOP
    }

    public enum SampleColor {
        RED,
        BLUE,
        YELLOW,
        UNKNOWN
    }

    public enum RobotSystem {
        ARM, DRIVETRAIN, PAYLOAD
    }

    public static double x = 0;
    public static double y = 0;
    public static double heading = 0;

}
