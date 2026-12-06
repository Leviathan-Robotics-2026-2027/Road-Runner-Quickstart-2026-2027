package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

//same as the blue teleops, but always starts in the blue left corner at (60, 60) facing 180, never where auton ended
@TeleOp(name = "TeleTestBlue")
public class TeleTestBlue extends TeleRedLeft {
    public TeleTestBlue() {
        allianceY = 1;
        startX = 60;
        startHeading = 180;
        useAutonEnd = false;
    }
}
