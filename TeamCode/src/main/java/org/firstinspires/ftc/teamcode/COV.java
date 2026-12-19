package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

@Config
public class COV {
    /**
     * Use this space as storage for named poses of value to use for Pedro
     * Keep the naming convention the same to allow easy implementation in auto creation
     */
    // Start Pose (x, y in inches, heading in degrees)
    public static double STARTA_X = 54;
    public static double STARTA_Y = 6.5;
    public static double STARTA_HEADING = Math.toRadians(90);

    // ShootA Pose
    public static double SHOOTA_X = 58;
    public static double SHOOTA_Y = 16.5;
    public static double SHOOTA_HEADING = Math.toRadians(90);

    // AlignFlowerA
    public static double ALIGNFLOWERA_X = 22.5;
    public static double ALIGNFLOWERA_Y = 47;
    public static double ALIGNFLOWERA_HEADING = Math.toRadians(-180);

    // PickFlowerA
    public static double PICKFLOWERA_X = 17;
    public static double PICKFLOWERA_Y = 47;
    public static double PICKFLOWERA_HEADING = Math.toRadians(180);

    // ShootB Pose
    public static double SHOOTB_X = 58;
    public static double SHOOTB_Y = 127;
    public static double SHOOTB_HEADING = Math.toRadians(90);

    // AlignFlowerB  // TODO - This is a low value until tuned for safe flowerPicker extension and will need tuned
    public static double ALIGNFLOWERB_X = 47;
    public static double ALIGNFLOWERB_Y = 132;
    public static double ALIGNFLOWERB_HEADING = Math.toRadians(90);

    // RelocateA  // TODO - Decide follower pose relocation and coordinates
    public static double RELOCATEA_X = 12;
    public static double RELOCATEA_Y = 12;
    public static double RELOCATEA_HEADING = Math.toRadians(90);


}
