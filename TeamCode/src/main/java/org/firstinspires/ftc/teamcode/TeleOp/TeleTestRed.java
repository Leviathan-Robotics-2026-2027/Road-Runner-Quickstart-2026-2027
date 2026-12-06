package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

//same as the red teleops, but always starts in the red left corner at (-60, -60) facing 0, never where auton ended
@TeleOp(name = "TeleTestRed")
public class TeleTestRed extends TeleRedLeft {
    public TeleTestRed() {
        allianceY = -1;
        startX = -60;
        startHeading = 0;
        useAutonEnd = false;
    }
}
