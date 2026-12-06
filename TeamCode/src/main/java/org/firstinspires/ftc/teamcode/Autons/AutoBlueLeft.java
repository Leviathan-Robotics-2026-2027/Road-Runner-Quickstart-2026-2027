package org.firstinspires.ftc.teamcode.Autons;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

//same as AutoRedLeft turned around to the blue side, every x and y flipped and every heading turned 180
@Config
@Autonomous
public class AutoBlueLeft extends AutoRedLeft {
    public AutoBlueLeft() {
        startX = 58;
        shotX = 50;
        laneY = 12;
        startHeading = 180;
        parkX = 18;
        parkY = 62;
        allianceY = 1;
    }
}
