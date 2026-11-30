package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.VelConstraint;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.BallSensor;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Flywheel;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Intake;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Turret;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Transfer;

//gamepad 1 drives and runs the ramp, gamepad 2 does everything else
//TeleRedRight, TeleBlueLeft and TeleBlueRight are this same teleop with a different start corner and alliance
@Config
@TeleOp(name = "TeleRedLeft")
public class TeleRedLeft extends LinearOpMode {
    //edit live in the dashboard config tab, flywheel pidf is under Flywheel

    //flywheel speeds up the farther the robot is from the goal
    public static boolean distanceSpeed = true; //false uses Flywheel.shotVelocity everywhere
    public static double closeDistance = 32; //inches, at or closer than this uses Flywheel.shotVelocity
    public static double farDistance = 72; //inches of the farthest shot distance
    public static double farVelocity = 820; //shot speed at farDistance
    public static double maxVelocity = 820; //speed never goes above this

    //driving speeds, 1 is full speed
    public static double driveSpeed = 0.8; //normal driving speed
    public static double brakeSpeed = 0.4; //speed with gamepad 1 right trigger all the way pressed

    //gamepad 2 triangle tag aim only works below these speeds
    public static double tagAimMaxSpeed = 3; //inches per second
    public static double tagAimMaxTurn = 10; //degrees per second

    //gamepad 1 triangle: drives to the shot spot, waits for gamepad 2 to shoot, then gives driving back
    private static final int DRIVING = 0; //gamepad 1 drives normally
    private static final int GOING = 1; //driving itself to the shot spot
    private static final int WAITING = 2; //at the shot spot, waiting for gamepad 2 to hold right bumper
    private static final int SHOOTING = 3; //gamepad 2 is holding right bumper
    private static final double shotSpeed = 2.5; //speed multiplier for driving to the shot spot
    private static final double freezeSpeed = 24; //inches per second while gamepad 2 holds the dpad during the freeze, 0.5 sec is 12 inches
    private Flywheel flywheel;
    private Intake intake;
    private Transfer transfer;
    private Turret turret;
    private BallSensor ballSensor;

    //which side this teleop is for, the other teleops change these
    protected double allianceY = -1; //-1 is red (y < 0), 1 is blue (y > 0)
    protected double startX = -60; //start corner x
    protected double startHeading = 0; //start heading in degrees

    @Override
    public void runOpMode() throws InterruptedException {
        //aims at this alliance's hive, put back after so the other opmodes keep the red value
        double savedGoalY = Turret.goalY;
        Turret.goalY = Math.abs(savedGoalY) * allianceY;
        try {
            runTeleOp();
        } finally {
            Turret.goalY = savedGoalY;
        }
    }

    private void runTeleOp() throws InterruptedException {

        //sends telemetry to both driver station and ftc dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(startX, 60 * allianceY, Math.toRadians(startHeading)));
        flywheel = new Flywheel(hardwareMap);
        intake = new Intake(hardwareMap); //ramp starts straight up
        transfer = new Transfer(hardwareMap);
        turret = new Turret(hardwareMap);
        ballSensor = new BallSensor(hardwareMap);

        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();
        double speed = 1; //flywheel speed
        turret.resetAngle(); //turret must face robot forward at init
        boolean lastRampButton = false;
        boolean lastCircle = false;
        boolean lastSquare = false;
        boolean outtaking = false;
        boolean lastTriangle = false;
        int shotMode = DRIVING;
        Action goToShot = null;
        //goes shotSpeed times faster than the normal road runner limits
        VelConstraint fastVel = new MinVelConstraint(Arrays.asList(
                drive.kinematics.new WheelVelConstraint(MecanumDrive.PARAMS.maxWheelVel * shotSpeed),
                new AngularVelConstraint(MecanumDrive.PARAMS.maxAngVel * shotSpeed)));
        AccelConstraint fastAccel = new ProfileAccelConstraint(
                MecanumDrive.PARAMS.minProfileAccel * shotSpeed, MecanumDrive.PARAMS.maxProfileAccel * shotSpeed);
        ElapsedTime outtakeTimer = new ElapsedTime();
        ElapsedTime yellowTimer = new ElapsedTime(); //time yellow has been seen without a break
        ElapsedTime rejectTimer = new ElapsedTime(); //time since red or blue was last seen
        boolean rejecting = false;
        boolean intakeFull = false; //yellow was seen long enough, intake stays off
        boolean lastLeftBumper = false;

        telemetry.addData("test", "upload 6");
        telemetry.update();
        waitForStart();
        ElapsedTime matchTimer = new ElapsedTime(); //teleop is 2 minutes
        boolean warnedEnd = false;
        boolean findingStart = turret.canFindStart();

        while (!isStopRequested() && opModeIsActive()) {
            //teleop is over at 2 minutes, rumbles until it's stopped
            if (!warnedEnd && matchTimer.seconds() >= 120) {
                gamepad1.rumble(Gamepad.RUMBLE_DURATION_CONTINUOUS);
                gamepad2.rumble(Gamepad.RUMBLE_DURATION_CONTINUOUS);
                warnedEnd = true;
            }

            PoseVelocity2d robotVel = drive.updatePoseEstimate();
            Pose2d currentPose = drive.localizer.getPose();
            //true while the robot drives or turns, blocks gamepad 2 triangle so the shoot on move aim is used
            boolean moving = Math.hypot(robotVel.linearVel.x, robotVel.linearVel.y) > tagAimMaxSpeed
                    || Math.abs(Math.toDegrees(robotVel.angVel)) > tagAimMaxTurn;

            //circle resets the location to the corner on the side the robot is on, heading stays from odometry
            if (gamepad2.circle && !lastCircle) {
                double cornerX = currentPose.position.x > Turret.sideLineX ? 60 : -60;
                currentPose = new Pose2d(cornerX, 60 * allianceY, currentPose.heading.toDouble());
                drive.localizer.setPose(currentPose);
                gamepad1.rumble(500); //half second rumble on both so everyone knows the reset happened
                gamepad2.rumble(500);
            }
            lastCircle = gamepad2.circle;

            //gamepad 1 triangle drives to the shot spot on this side, press again to cancel
            if (gamepad1.triangle && !lastTriangle) {
                if (shotMode == DRIVING) {
                    Vector2d shotSpot = new Vector2d(currentPose.position.x > Turret.sideLineX ? 54 : -54, 11 * allianceY);
                    //turns on the way so it ends up facing the goal on that side
                    double faceGoal = Math.atan2(Turret.goalY - shotSpot.y, Turret.getGoalX(new Pose2d(shotSpot, 0)) - shotSpot.x);
                    Pose2d shotTarget = new Pose2d(shotSpot, faceGoal);
                    goToShot = drive.actionBuilder(currentPose)
                            .strafeToLinearHeading(shotTarget.position, shotTarget.heading, fastVel, fastAccel)
                            .build();
                    shotMode = GOING;
                } else if (shotMode == GOING || shotMode == WAITING) {
                    shotMode = DRIVING; //cancelled
                    drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
                }
            }
            lastTriangle = gamepad1.triangle;

            boolean sticksReleased = Math.abs(gamepad1.left_stick_y) < 0.05
                    && Math.abs(gamepad1.left_stick_x) < 0.05
                    && Math.abs(gamepad1.right_stick_x) < 0.05;
            if (shotMode == GOING) {
                if (!goToShot.run(new TelemetryPacket())) {
                    drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
                    shotMode = WAITING;
                    gamepad2.rumble(500); //tells gamepad 2 to hold right bumper and shoot
                }
            } else if (shotMode == WAITING) {
                drive.setDrivePowers(freezeDrive(battery.getVoltage())); //only the gamepad 2 dpad moves it
                if (gamepad2.right_bumper) {
                    shotMode = SHOOTING;
                }
            } else if (shotMode == SHOOTING) {
                drive.setDrivePowers(freezeDrive(battery.getVoltage())); //gamepad 1 can't drive while gamepad 2 shoots, the dpad still moves it
                if (!gamepad2.right_bumper) {
                    shotMode = DRIVING;
                    gamepad1.rumble(300); //driving is back
                }
            } else {
                //gamepad 1 drives
                //same driving as localization test, full speed, sticks released stops and brakes
                //drives at driveSpeed, right trigger is a brake, all the way pressed is brakeSpeed
                double brake = driveSpeed - (driveSpeed - brakeSpeed) * gamepad1.right_trigger;
                drive.setDrivePowers(new PoseVelocity2d(
                        new Vector2d(-gamepad1.left_stick_y * brake, -gamepad1.left_stick_x * brake),
                        -gamepad1.right_stick_x * brake));
            }
            double distanceToGoal = Turret.getDistanceToGoal(currentPose);
            //no distance speed during the sweep, the location isn't known yet
            double shotVelocity = distanceSpeed && !findingStart ? velocityForDistance(distanceToGoal) : Flywheel.shotVelocity;
            flywheel.update(speed * shotVelocity, battery.getVoltage());

            //gamepad 1 right bumper toggles the ramp up and down
            if (gamepad1.right_bumper && !lastRampButton) {
                intake.toggleRamp();
            }
            lastRampButton = gamepad1.right_bumper;

            //right trigger is like the old stick pushed right, left trigger like pushed left
            double manualTurret = gamepad2.right_trigger - gamepad2.left_trigger;

            //any stick or trigger cancels the startup sweep
            if (findingStart && (!sticksReleased || Math.abs(manualTurret) > 0.1)) {
                findingStart = false;
            }

            if (findingStart) {
                Pose2d startPose = turret.findStartPose();
                if (startPose != null) {
                    drive.localizer.setPose(startPose);
                    findingStart = false;
                }
            } else if (Math.abs(manualTurret) > 0.1) {
                turret.spinTurret(manualTurret);
            } else if (gamepad2.triangle && !moving && turret.aimAtTag(currentPose)) {
                //holding triangle points the turret straight at the april tags
            } else {
                turret.aimAtGoal(currentPose, robotVel);
            }

            //gamepad 2 runs the intake and transfer
            //only feeds while the flywheel is up to speed, see Transfer speedGate
            boolean feeding = transfer.feed(gamepad2.right_bumper, flywheel.returnVel(), speed * shotVelocity);

            //color sensor runs the intake
            int color = ballSensor.getColor();

            //yellow seen long enough means the intake is full, stops it and rumbles both once
            if (color != BallSensor.YELLOW) {
                yellowTimer.reset();
            } else if (yellowTimer.seconds() >= BallSensor.yellowStopTime && !intakeFull) {
                intakeFull = true;
                gamepad1.rumble(200);
                gamepad2.rumble(200);
            }
            //pressing gamepad 2 left bumper again starts the intake back up
            if (gamepad2.left_bumper && !lastLeftBumper) {
                intakeFull = false;
                yellowTimer.reset();
            }
            lastLeftBumper = gamepad2.left_bumper;

            //red or blue gets spit back out right away
            if (color == BallSensor.RED || color == BallSensor.BLUE) {
                rejecting = true;
                rejectTimer.reset();
            } else if (rejectTimer.seconds() >= BallSensor.rejectTime) {
                rejecting = false;
            }

            if (rejecting) {
                intake.runIntake(-1);
            } else if (intakeFull) {
                intake.runIntake(0);
            } else {
                intake.runIntake(gamepad2.left_bumper ? 1 : 0);
            }


            //square outtakes the intake for 0.08 seconds to spit out one ball, same if tapped or held
            if (gamepad2.square && !lastSquare) {
                outtaking = true;
                outtakeTimer.reset();
            }
            lastSquare = gamepad2.square;
            if (outtaking && outtakeTimer.seconds() < 0.08) {
                intake.runIntake(-1);
            } else {
                outtaking = false;
            }

            telemetry.addData("velocity", flywheel.returnVel());
            telemetry.addData("targetVelocity", speed * shotVelocity);
            telemetry.addData("feeding", feeding ? 1 : 0);
            telemetry.addData("test", "upload 6");
            telemetry.update();
        }
    }

    //during the freeze, gamepad 2 dpad up/down drives forward/back and left/right strafes, nothing held stays still
    //uses the drive's tuned kS and kV to turn freezeSpeed into motor power, strafing needs more power for the same speed
    private PoseVelocity2d freezeDrive(double batteryVoltage) {
        double forward = gamepad2.dpad_up ? 1 : gamepad2.dpad_down ? -1 : 0;
        double left = gamepad2.dpad_left ? 1 : gamepad2.dpad_right ? -1 : 0;
        if (forward == 0 && left == 0) {
            return new PoseVelocity2d(new Vector2d(0, 0), 0);
        }
        double speed = freezeSpeed;
        if (forward != 0 && left != 0) {
            speed /= Math.sqrt(2); //diagonal goes the same speed, not faster
        }
        double forwardVolts = MecanumDrive.PARAMS.kS + MecanumDrive.PARAMS.kV / MecanumDrive.PARAMS.inPerTick * speed;
        double leftVolts = MecanumDrive.PARAMS.kS + MecanumDrive.PARAMS.kV / MecanumDrive.PARAMS.lateralInPerTick * speed;
        double forwardPower = forward * Math.min(1, forwardVolts / batteryVoltage);
        double leftPower = left * Math.min(1, leftVolts / batteryVoltage);
        return new PoseVelocity2d(new Vector2d(forwardPower, leftPower), 0);
    }

    //straight line through the close and far speeds, kept between the close speed and maxVelocity
    static double velocityForDistance(double distance) {
        double slope = (farVelocity - Flywheel.shotVelocity) / (farDistance - closeDistance);
        double velocity = Flywheel.shotVelocity + slope * (distance - closeDistance);
        return Math.max(Flywheel.shotVelocity, Math.min(maxVelocity, velocity));
    }
}
