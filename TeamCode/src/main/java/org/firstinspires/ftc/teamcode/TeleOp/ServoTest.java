package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.ProgrammingBoards.Intake;

//tests the two flower ramp servos, positions shown are raw with no reversing
//gamepad 1 right bumper toggles the ramp up and down like teleop
//dpad up/down moves flowerRampRight, dpad left/right moves flowerRampLeft
//cross puts both at 0.5, triangle puts both at 1, square puts both at 0
@TeleOp(name = "ServoTest")
public class ServoTest extends LinearOpMode {
    private static final double speed = 0.5; //position change per second while the dpad is held

    @Override
    public void runOpMode() throws InterruptedException {
        Intake intake = new Intake(hardwareMap); //ramp starts straight up
        //the right servo is reversed in Intake, so 1 - position gives its raw position
        double leftPos = intake.rampLeft.getPosition();
        double rightPos = 1 - intake.rampRight.getPosition();
        boolean lastBumper = false;
        ElapsedTime loopTimer = new ElapsedTime();

        waitForStart();
        loopTimer.reset();

        while (opModeIsActive()) {
            double dt = loopTimer.seconds();
            loopTimer.reset();
            boolean moved = false;

            //right bumper toggles the ramp the same way teleop does
            if (gamepad1.right_bumper && !lastBumper) {
                intake.toggleRamp();
                leftPos = intake.rampLeft.getPosition();
                rightPos = 1 - intake.rampRight.getPosition();
            }
            lastBumper = gamepad1.right_bumper;

            //hold the dpad to move one servo
            if (gamepad1.dpad_up) { rightPos += speed * dt; moved = true; }
            if (gamepad1.dpad_down) { rightPos -= speed * dt; moved = true; }
            if (gamepad1.dpad_right) { leftPos += speed * dt; moved = true; }
            if (gamepad1.dpad_left) { leftPos -= speed * dt; moved = true; }

            //jump both to set spots
            if (gamepad1.cross) { leftPos = 0.5; rightPos = 0.5; moved = true; }
            if (gamepad1.triangle) { leftPos = 1; rightPos = 1; moved = true; }
            if (gamepad1.square) { leftPos = 0; rightPos = 0; moved = true; }

            leftPos = Range.clip(leftPos, 0, 1);
            rightPos = Range.clip(rightPos, 0, 1);
            //only sends positions when moved by hand, so the bumper toggle isn't undone
            if (moved) {
                intake.rampLeft.setPosition(leftPos);
                intake.rampRight.setPosition(1 - rightPos);
            }

            telemetry.addData("flowerRampLeft", "%.2f  (dpad left/right)", leftPos);
            telemetry.addData("flowerRampRight", "%.2f  (dpad up/down)", rightPos);
            telemetry.addData("left port", intake.rampLeft.getPortNumber());
            telemetry.addData("right port", intake.rampRight.getPortNumber());
            telemetry.update();
        }
    }
}
