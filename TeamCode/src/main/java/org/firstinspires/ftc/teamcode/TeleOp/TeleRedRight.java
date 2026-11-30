package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

//same as TeleRedLeft, starts in the red right corner at (60, -60) and aims at the red hive
@TeleOp(name = "TeleRedRight")
public class TeleRedRight extends TeleRedLeft {
    public TeleRedRight() {
        allianceY = -1;
        startX = 60;
        startHeading = 180;
    }
}
