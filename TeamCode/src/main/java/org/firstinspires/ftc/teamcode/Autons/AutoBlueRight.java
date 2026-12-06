package org.firstinspires.ftc.teamcode.Autons;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.VelConstraint;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.AutonEnd;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.BallSensor;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Flywheel;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Intake;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Transfer;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Turret;

@Config
@Autonomous
//same as AutoRedRight mirrored to the opposite corner, every x and y flipped and every angle turned 180
public class AutoBlueRight extends LinearOpMode {
    public static double pickupDistance = 17; //inches it drives forward into the flower after the ramp drops
    public static double firstShotMaxWait = 1; //most seconds it waits for the flywheel before the first shot
    public static double firstShotExtraWait = 0.2; //extra seconds before the first shot
    public static double readyTolerance = 20; //ticks per second off the target that counts as up to speed
    public static double readyHoldTime = 0.15; //seconds it has to stay up to speed, so passing through the target on the way up doesn't count
    public static double cornerWait = 0; //seconds it sits in the corner
    public static double preShootWait = 0.25; //seconds it waits before the transfer turns on for every shot
    public static double farFlowerShotExtraWait = 0.15; //extra wait before the shot after the second flower
    public static double firstRampEarlyTime = 0.5; //seconds before reaching the first flower that the ramp starts dropping
    public static double rampEarlyTime = 0.75; //same for the second flower
    public static double rampRetractDistance = 6; //inches out of the flower before the ramp goes up, happens while moving so it adds no time
    public static double grabTime = 1.05; //seconds it sits in the first flower before backing out and raising the ramp
    public static double farGrabTime = 1.05; //same for the second flower
    public static double tagConfirmTime = 0.1; //seconds a tag has to stay in view to count, stops quick false sightings
    public static double scanTime = 0.25; //seconds to look for a tag on the hive before giving up
    public static double shootTime = 1.25; //seconds the transfer runs to shoot
    public static double farPickupDistance = 13; //inches it moves into the far flower
    public static double cornerSpeed = 1.25; //speed multiplier for the corner pickup moves, 1.25 saves about 0.5 seconds
    public static double tippedFarShotDrop = 10; //flywheel ticks per second lower for the second flower shot when the hive was tipped
    public static double secondShotWait = 1; //extra seconds before the second shot
    public static double lastShotTurn = 3; //degrees the turret aims right of the goal for the last shot
    public static double crossSpeed = 0.75; //speed multiplier for crossing sides, lower keeps the wheels from slipping on the curve

    private Flywheel flywheel;
    private Turret turret;
    private MecanumDrive drive;
    private Intake intakeBoard;
    private Transfer transferBoard;
    private BallSensor ballSensor;
    private boolean rejecting = false; //spitting out a red or blue ball
    private final ElapsedTime rejectTimer = new ElapsedTime(); //time since red or blue was last seen
    private boolean intake = false; //true spins the intake
    private Pose2d farFlower;
    private Pose2d afterFlowerShot; //where it shoots after the second flower and the corner, same as farShot
    private boolean transfer = false; //true spins the transfer
    private boolean crossed = false; //true once it's on the other side, shots there re-aim with the limelight
    private boolean tagAim = false; //true points the turret at the april tags when it sees them
    private boolean tagLocked = false; //tags were seen during this shot, so it holds the tag aim if they drop out
    private double velocityDrop = 0; //taken off the flywheel target
    private VoltageSensor battery;
    private FtcDashboard dashboard;
    private java.util.List<LynxModule> hubs; //manual bulk reads, one read of every hub per loop

    @Override
    public void runOpMode() {
        //aim at the blue goal, put back to red when the auton ends so teleop isn't affected
        double redGoalY = Turret.goalY;
        Turret.goalY = Math.abs(redGoalY);
        try {
            runAuton();
        } finally {
            Turret.goalY = redGoalY;
        }
    }

    private void runAuton() {
        flywheel = new Flywheel(hardwareMap);
        turret = new Turret(hardwareMap);
        turret.resetAngle(); //turret must face robot forward at init
        intakeBoard = new Intake(hardwareMap);
        transferBoard = new Transfer(hardwareMap);
        ballSensor = new BallSensor(hardwareMap);
        battery = hardwareMap.voltageSensor.iterator().next();
        dashboard = FtcDashboard.getInstance();

        Pose2d startPose = new Pose2d(-58, 12, Math.toRadians(0));
        drive = new MecanumDrive(hardwareMap, startPose);
        //reads each hub once per loop instead of again every time a value is read twice
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        //each path starts where the last one ends
        Pose2d pose0 = new Pose2d(-50, 12, Math.toRadians(0)); //8 inches forward from the start, first shot
        Pose2d pose1 = new Pose2d(-24, 60, Math.toRadians(90)); //at the flower
        Pose2d facingFlower = new Pose2d(-24, 60 - pickupDistance, Math.toRadians(90)); //stops short, facing the flower
        Pose2d scanPose = new Pose2d(-48, 12, Math.toRadians(0)); //scans and shoots again here
        farFlower = new Pose2d(48, 31, Math.toRadians(0)); //second flower, stays facing 0 so it doesn't turn
        Pose2d farShot = new Pose2d(farFlower.position.x + 10, 22, Math.toRadians(-180)); //where the cross ends when it shoots, facing 180, -180 so the 180 turns go the same way as red
        afterFlowerShot = new Pose2d(farShot.position.x, 20, Math.toRadians(-180)); //shoots here after the flower and the corner
        Vector2d midway = new Vector2d(20, 10); //first strafe of the cross

        Action path0 = drive.actionBuilder(startPose)
                .strafeTo(pose0.position)
                .build();
        Action path1 = drive.actionBuilder(pose0)
                .splineToLinearHeading(facingFlower, Math.toRadians(70))
                .build();
        Action pickup = drive.actionBuilder(facingFlower)
                .strafeTo(pose1.position)
                .build();
        //goes straight back to the scan spot, turning on the way, ramp goes up once it's out of the flower
        Action backToHive = drive.actionBuilder(pose1)
                .afterDisp(rampRetractDistance, () -> intakeBoard.rampUp())
                .strafeToLinearHeading(scanPose.position, scanPose.heading)
                .build();
        //crossing sides goes crossSpeed times faster than the other paths
        VelConstraint crossVel = new MinVelConstraint(Arrays.asList(
                drive.kinematics.new WheelVelConstraint(MecanumDrive.PARAMS.maxWheelVel * crossSpeed),
                new AngularVelConstraint(MecanumDrive.PARAMS.maxAngVel * crossSpeed)));
        AccelConstraint crossAccel = new ProfileAccelConstraint(
                MecanumDrive.PARAMS.minProfileAccel * crossSpeed, MecanumDrive.PARAMS.maxProfileAccel * crossSpeed);

        //cross for a tipped hive, it starts this right away and scans on the way
        Action toFarShot = drive.actionBuilder(scanPose) //both moves in one, no stop between
                .strafeToLinearHeading(midway, Math.toRadians(0), crossVel, crossAccel) //no turn during the strafe
                //second strafe as a spline so it rounds the corner instead of stopping
                .splineToSplineHeading(farShot, arcEndTangent(scanPose.position, midway, farShot.position), crossVel, crossAccel) //turn eases in and out
                .build();

        waitForStart();
        if (isStopRequested()) return;

        run(path0);
        waitForFlywheel(firstShotMaxWait); //shoots as soon as the flywheel is up to speed
        run(new SleepAction(firstShotExtraWait));
        intake = true; //intake starts after the 6 inches
        shoot(); //done shooting, intake keeps going
        runRampEarly(path1, firstRampEarlyTime); //stops facing the flower, ramp drops on the way
        run(pickup); //drives forward into the flower
        run(new SleepAction(grabTime)); //a little longer to grab the balls
        run(backToHive); //back to where it shot the first time
        //starts crossing right away and scans on the way, only stops to shoot if the hive is still standing
        boolean hiveStanding = runAndScan(toFarShot);
        if (hiveStanding) {
            run(new SleepAction(secondShotWait));
            shoot(); //intake still on
            intake = false; //intake off while crossing sides
            Pose2d here = drive.localizer.getPose();
            runRampEarly(rampEarlyTime, drive.actionBuilder(here)
                    .strafeToLinearHeading(midway, Math.toRadians(0), crossVel, crossAccel) //same strafe as the tipped cross, no turn
                    .splineToSplineHeading(farFlower, arcEndTangent(here.position, midway, farFlower.position), crossVel, crossAccel)
                    .build());
            intake = true; //movement done, intake back on
            crossed = true;
            turret.addAimOffset(-lastShotTurn); //last shot aims a little right, counterclockwise is positive
            farFlowerAndShoot(); //picks up, turns around on the way to the shot spot and shoots
            turret.addAimOffset(lastShotTurn);

            //corner pickup off for now, goes straight to park
            //cornerPickup(afterFlowerShot, null);
            //shoot();
        } else {
            intake = true; //cross is done, intake back on
            crossed = true;
            run(new SleepAction(0.5)); //lets the flywheel settle before shooting
            run(new SleepAction(secondShotWait));
            shoot(); //shoots the balls from the first flower

            //turns around on the way to the second flower, then the same flower and corner steps as the other case
            runRampEarly(rampEarlyTime, drive.actionBuilder(farShot)
                    .strafeToLinearHeading(farFlower.position, farFlower.heading)
                    .build());
            velocityDrop = tippedFarShotDrop; //lower speed for this shot only
            turret.addAimOffset(-lastShotTurn); //last shot aims a little right, counterclockwise is positive
            farFlowerAndShoot(); //picks up, turns around on the way to the shot spot and shoots
            turret.addAimOffset(lastShotTurn);
            velocityDrop = 0;
            //corner pickup off for now, goes straight to park
            //cornerPickup(afterFlowerShot, null); //ends at the shot spot facing 180
            //shoot(); //shoots on this side either way
        }

        //parks at the end
        run(drive.actionBuilder(afterFlowerShot)
                .strafeTo(new Vector2d(50, 62))
                .build());

        AutonEnd.pose = drive.localizer.getPose(); //teleop starts here
        AutonEnd.side = getClass().getSimpleName().replace("Auto", ""); //only the matching teleop uses it
        flywheel.update(0, battery.getVoltage());
        intakeBoard.runIntake(0);
        transferBoard.run(0);
    }

    //corner pickup, starts and ends at the shot spot facing 180, intake stays on
    //backOut is a spot to back up to first, null goes straight there
    private void cornerPickup(Pose2d start, Vector2d backOut) {
        Vector2d cornerFront = new Vector2d(44, 60);
        Vector2d corner = new Vector2d(44, 68); //pushes into the wall
        //corner moves go cornerSpeed times faster than the other paths
        VelConstraint cornerVel = new MinVelConstraint(Arrays.asList(
                drive.kinematics.new WheelVelConstraint(MecanumDrive.PARAMS.maxWheelVel * cornerSpeed),
                new AngularVelConstraint(MecanumDrive.PARAMS.maxAngVel * cornerSpeed)));
        AccelConstraint cornerAccel = new ProfileAccelConstraint(
                MecanumDrive.PARAMS.minProfileAccel * cornerSpeed, MecanumDrive.PARAMS.maxProfileAccel * cornerSpeed);
        TrajectoryActionBuilder toCorner = drive.actionBuilder(start);
        if (backOut != null) {
            toCorner = toCorner.strafeTo(backOut, cornerVel, cornerAccel);
        }
        run(toCorner
                .strafeToLinearHeading(cornerFront, Math.toRadians(90), cornerVel, cornerAccel)
                .strafeTo(corner, cornerVel, cornerAccel)
                .build());
        run(new SleepAction(cornerWait));
        //goes back exactly the way it came
        run(drive.actionBuilder(new Pose2d(corner, Math.toRadians(90)))
                .strafeTo(cornerFront, cornerVel, cornerAccel)
                .strafeToLinearHeading(afterFlowerShot.position, afterFlowerShot.heading, cornerVel, cornerAccel)
                .build());
    }

    //at the far flower facing 0: ramp drops, drives in, grabs, backs out, turns around on the way to the shot spot and shoots
    private void farFlowerAndShoot() {
        Vector2d pickupSpot = new Vector2d(farFlower.position.x + farPickupDistance, farFlower.position.y);
        run(drive.actionBuilder(farFlower)
                .strafeTo(pickupSpot) //forward into the flower
                .build());
        run(new SleepAction(farGrabTime)); //a little longer to grab the balls
        //ramp goes up once it's out of the flower, still before the turn
        run(drive.actionBuilder(new Pose2d(pickupSpot, farFlower.heading))
                .afterDisp(rampRetractDistance, () -> intakeBoard.rampUp())
                .strafeTo(farFlower.position) //backs out
                .strafeToLinearHeading(afterFlowerShot.position, afterFlowerShot.heading) //turns around on the way to the shot spot
                .build());
        run(new SleepAction(farFlowerShotExtraWait));
        shoot();
    }

    //waits preShootWait, then runs the transfer for shootTime
    //after the cross the turret locks onto the april tags during the wait and the shot, odometry aim otherwise
    private void shoot() {
        tagAim = crossed;
        tagLocked = false; //odometry aim until the tags are seen this shot
        run(new SleepAction(preShootWait));
        transfer = true;
        run(new SleepAction(shootTime));
        transfer = false;
        tagAim = false;
    }

    //end direction that makes the spline after a strafe one smooth curve instead of an s-bend
    private static double arcEndTangent(Vector2d start, Vector2d corner, Vector2d end) {
        double chord = directionTo(corner, end);
        double into = directionTo(start, corner);
        double bend = Math.atan2(Math.sin(chord - into), Math.cos(chord - into));
        return chord + bend;
    }

    //direction in radians pointing from one spot to another
    private static double directionTo(Vector2d from, Vector2d to) {
        return Math.atan2(to.y - from.y, to.x - from.x);
    }

    //runs the intake, red or blue gets spit back out like teleop, no yellow stop
    private void runIntake() {
        int color = ballSensor.getColor();
        if (color == BallSensor.RED || color == BallSensor.BLUE) {
            rejecting = true;
            rejectTimer.reset();
        } else if (rejectTimer.seconds() >= BallSensor.rejectTime) {
            rejecting = false;
        }
        intakeBoard.runIntake(rejecting ? -1 : intake ? 1 : 0);
    }

    //waits until the flywheel stays up to speed for readyHoldTime, or maxWait runs out
    private void waitForFlywheel(double maxWait) {
        ElapsedTime waitTimer = new ElapsedTime();
        ElapsedTime readyTimer = new ElapsedTime();
        boolean ready = false;
        while (opModeIsActive() && waitTimer.seconds() < maxWait) {
            clearCache();
            drive.updatePoseEstimate();
            Pose2d pose = drive.localizer.getPose();
            double target = Flywheel.shotVelocity - velocityDrop;
            flywheel.update(target, battery.getVoltage());
            turret.aimAtGoal(pose, new PoseVelocity2d(new Vector2d(0, 0), 0));
            runIntake();
            transferBoard.run(transfer ? 1 : 0);
            if (Math.abs(target - flywheel.returnVel()) <= readyTolerance) {
                if (!ready) {
                    ready = true;
                    readyTimer.reset();
                }
                if (readyTimer.seconds() >= readyHoldTime) {
                    return;
                }
            } else {
                ready = false;
            }
        }
    }

    //runs the action and looks for the hive tag during the first scanTime
    //sees it: stops right there and returns true, doesn't see it: intake turns off and the action finishes, returns false
    private boolean runAndScan(Action action) {
        ElapsedTime scanTimer = new ElapsedTime();
        ElapsedTime seenTimer = new ElapsedTime();
        boolean seeing = false;
        boolean scanning = true;
        boolean running = true;
        while (opModeIsActive() && running) {
            clearCache();
            TelemetryPacket packet = new TelemetryPacket();
            running = action.run(packet);

            flywheel.update(Flywheel.shotVelocity - velocityDrop, battery.getVoltage());
            Pose2d pose = drive.localizer.getPose();
            turret.aimAtGoal(pose, new PoseVelocity2d(new Vector2d(0, 0), 0));
            runIntake();
            transferBoard.run(transfer ? 1 : 0);
            dashboard.sendTelemetryPacket(packet);

            if (scanning) {
                if (scanTimer.seconds() >= scanTime) {
                    scanning = false;
                    intake = false; //no tag, it's crossing now
                } else if (turret.seesGoalTag(pose)) {
                    //the tag has to stay in view the whole tagConfirmTime, one flicker doesn't count
                    if (!seeing) {
                        seeing = true;
                        seenTimer.reset();
                    }
                    if (seenTimer.seconds() >= tagConfirmTime) {
                        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0)); //stops to shoot
                        return true;
                    }
                } else {
                    seeing = false;
                }
            }
        }
        return false;
    }

    //how long a built path takes, road runner wraps paths in a sequential action so this looks inside
    private static double moveTime(Action action) {
        if (action instanceof MecanumDrive.FollowTrajectoryAction) {
            return ((MecanumDrive.FollowTrajectoryAction) action).timeTrajectory.duration;
        }
        if (action instanceof SequentialAction) {
            double total = 0;
            for (Action a : ((SequentialAction) action).getInitialActions()) {
                total += moveTime(a);
            }
            return total;
        }
        return 0;
    }

    private void runRampEarly(double early, Action action) {
        runRampEarly(action, early);
    }

    //same as run, but the ramp starts dropping early seconds before the move ends
    private void runRampEarly(Action action, double early) {
        double dropAt = Math.max(0, moveTime(action) - early);
        ElapsedTime moveTimer = new ElapsedTime();
        boolean dropped = false;
        boolean running = true;
        while (opModeIsActive() && running) {
            clearCache();
            TelemetryPacket packet = new TelemetryPacket();
            running = action.run(packet);
            if (!dropped && moveTimer.seconds() >= dropAt) {
                intakeBoard.rampDown();
                dropped = true;
            }

            flywheel.update(Flywheel.shotVelocity - velocityDrop, battery.getVoltage());
            Pose2d pose = drive.localizer.getPose();
            turret.aimAtGoal(pose, new PoseVelocity2d(new Vector2d(0, 0), 0));
            runIntake();
            transferBoard.run(transfer ? 1 : 0);
            dashboard.sendTelemetryPacket(packet);
        }
        intakeBoard.rampDown(); //makes sure it's down even if the move was cut short
    }

    //runs one action until it's done, keeps the flywheel updated like version 1
    private void run(Action action) {
        boolean running = true;
        while (opModeIsActive() && running) {
            clearCache();
            TelemetryPacket packet = new TelemetryPacket();
            running = action.run(packet);

            double flywheelTarget = Flywheel.shotVelocity - velocityDrop;
            flywheel.update(flywheelTarget, battery.getVoltage());
            Pose2d pose = drive.localizer.getPose();
            if (tagAim && turret.aimAtTag(pose)) {
                tagLocked = true;
            } else if (tagAim && tagLocked) {
                turret.holdTarget(); //tags dropped out for a moment, keeps the last tag aim instead of jumping to odometry
            } else {
                turret.aimAtGoal(pose, new PoseVelocity2d(new Vector2d(0, 0), 0));
            }
            runIntake();
            transferBoard.run(transfer ? 1 : 0);

            packet.put("Velocity", flywheel.returnVel());
            packet.put("targetVelocity", flywheelTarget);
            dashboard.sendTelemetryPacket(packet);
        }
    }

    //new hub readings for this loop
    private void clearCache() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
    }
}
