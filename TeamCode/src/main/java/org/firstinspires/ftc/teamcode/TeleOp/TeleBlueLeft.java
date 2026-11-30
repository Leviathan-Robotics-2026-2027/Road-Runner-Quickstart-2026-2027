package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

//same as TeleRedLeft, starts in the blue left corner at (60, 60) and aims at the blue hive
@TeleOp(name = "TeleBlueLeft")
public class TeleBlueLeft extends TeleRedLeft {
    public TeleBlueLeft() {
        allianceY = 1;
        startX = 60;
        startHeading = 180;
    }
}
