package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

//same as TeleRedLeft, starts in the blue right corner at (-60, 60) and aims at the blue hive
@TeleOp(name = "TeleBlueRight")
public class TeleBlueRight extends TeleRedLeft {
    public TeleBlueRight() {
        allianceY = 1;
        startX = -60;
        startHeading = 0;
    }
}
