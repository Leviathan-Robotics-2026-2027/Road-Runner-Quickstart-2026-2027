package org.firstinspires.ftc.teamcode.ProgrammingBoards;

import com.acmerobotics.roadrunner.Pose2d;

//where auton ended, so teleop starts from there instead of the corner
public class AutonEnd {
    public static Pose2d pose = null; //null means no auton ran since the app started
    public static String side = ""; //which auton saved it, like "RedRight", only the teleop with the same side uses it
}
