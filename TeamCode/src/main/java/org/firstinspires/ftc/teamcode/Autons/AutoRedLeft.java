package org.firstinspires.ftc.teamcode.Autons;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.AutonEnd;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Flywheel;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Intake;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Transfer;
import org.firstinspires.ftc.teamcode.ProgrammingBoards.Turret;

//waits for the hive tags, then moves up 8 inches, shoots and parks
//AutoBlueLeft is this turned around to the blue side
@Config
@Autonomous
public class AutoRedLeft extends LinearOpMode {
    public static double tagConfirmTime = 0.1; //seconds a tag has to stay in view to count, stops quick false sightings
    public static double maxTagWait = 20; //most seconds it waits for the tags, then it skips the shot and just parks
    public static double afterTagWait = 1; //seconds it waits after seeing the tags before moving
    public static double firstShotMaxWait = 1; //most seconds it waits for the flywheel before the shot
    public static double readyTolerance = 20; //ticks per second off the target that counts as up to speed
    public static double readyHoldTime = 0.15; //seconds it has to stay up to speed
    public static double preShootWait = 0.25; //seconds it waits before the transfer turns on
    public static double shootTime = 1.25; //seconds the transfer runs to shoot

    //positions, AutoBlueLeft flips these
    protected double startX = -58;
    protected double shotX = -50; //8 inches forward from the start
    protected double laneY = -12;
    protected double startHeading = 0; //degrees
    protected double parkX = -18;
    protected double parkY = -62;
    protected double allianceY = -1; //-1 aims at the red hive, 1 at the blue hive

    private Flywheel flywheel;
    private Turret turret;
    private MecanumDrive drive;
    private Intake intakeBoard;
    private Transfer transferBoard;
    private VoltageSensor battery;
    private FtcDashboard dashboard;
    private java.util.List<LynxModule> hubs; //manual bulk reads, one read of every hub per loop
    private boolean intake = false; //true spins the intake
    private boolean transfer = false; //true spins the transfer

    @Override
    public void runOpMode() {
        //aims at this alliance's hive, put back after so the other opmodes keep the red value
        double savedGoalY = Turret.goalY;
        Turret.goalY = Math.abs(savedGoalY) * allianceY;
        try {
            runAuton();
        } finally {
            Turret.goalY = savedGoalY;
        }
    }

    private void runAuton() {
        flywheel = new Flywheel(hardwareMap);
        turret = new Turret(hardwareMap);
        turret.resetAngle(); //turret must face robot forward at init
        intakeBoard = new Intake(hardwareMap);
        transferBoard = new Transfer(hardwareMap);
        battery = hardwareMap.voltageSensor.iterator().next();
        dashboard = FtcDashboard.getInstance();

        Pose2d startPose = new Pose2d(startX, laneY, Math.toRadians(startHeading));
        drive = new MecanumDrive(hardwareMap, startPose);
        //reads each hub once per loop instead of again every time a value is read twice
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        Pose2d shotPose = new Pose2d(shotX, laneY, Math.toRadians(startHeading));

        Action toShot = drive.actionBuilder(startPose)
                .strafeTo(shotPose.position)
                .build();
        Action park = drive.actionBuilder(shotPose)
                .strafeTo(new Vector2d(parkX, parkY))
                .build();

        waitForStart();
        if (isStopRequested()) return;

        boolean sawTags = waitForTags();
        if (sawTags) {
            run(new SleepAction(afterTagWait));
            run(toShot);
            waitForFlywheel(firstShotMaxWait);
            intake = true;
            shoot();
            intake = false;
            run(park);
        } else {
            //never saw the tags, parks from the start spot
            run(drive.actionBuilder(startPose)
                    .strafeTo(new Vector2d(parkX, parkY))
                    .build());
        }

        AutonEnd.pose = drive.localizer.getPose(); //teleop starts here
        AutonEnd.side = getClass().getSimpleName().replace("Auto", ""); //only the matching teleop uses it
        flywheel.update(0, battery.getVoltage());
        intakeBoard.runIntake(0);
        transferBoard.run(0);
    }

    //sits still with the turret on the hive until a tag stays in view for tagConfirmTime
    //returns false if maxTagWait runs out first
    private boolean waitForTags() {
        ElapsedTime waitTimer = new ElapsedTime();
        ElapsedTime seenTimer = new ElapsedTime();
        boolean seeing = false;
        while (opModeIsActive() && waitTimer.seconds() < maxTagWait) {
            clearCache();
            drive.updatePoseEstimate();
            Pose2d pose = drive.localizer.getPose();
            updateMechanisms(pose);
            if (turret.seesGoalTag(pose)) {
                if (!seeing) {
                    seeing = true;
                    seenTimer.reset();
                }
                if (seenTimer.seconds() >= tagConfirmTime) {
                    return true;
                }
            } else {
                seeing = false;
            }
            telemetry.addData("waiting for hive tags", "%.1f s", waitTimer.seconds());
            telemetry.update();
        }
        return false;
    }

    //waits until the flywheel stays up to speed for readyHoldTime, or maxWait runs out
    private void waitForFlywheel(double maxWait) {
        ElapsedTime waitTimer = new ElapsedTime();
        ElapsedTime readyTimer = new ElapsedTime();
        boolean ready = false;
        while (opModeIsActive() && waitTimer.seconds() < maxWait) {
            clearCache();
            drive.updatePoseEstimate();
            updateMechanisms(drive.localizer.getPose());
            if (Math.abs(Flywheel.shotVelocity - flywheel.returnVel()) <= readyTolerance) {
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

    //waits preShootWait, then runs the transfer for shootTime
    private void shoot() {
        run(new SleepAction(preShootWait));
        transfer = true;
        run(new SleepAction(shootTime));
        transfer = false;
    }

    //flywheel, turret aim, intake and transfer, every loop
    private void updateMechanisms(Pose2d pose) {
        flywheel.update(Flywheel.shotVelocity, battery.getVoltage());
        turret.aimAtGoal(pose, new PoseVelocity2d(new Vector2d(0, 0), 0));
        intakeBoard.runIntake(intake ? 1 : 0);
        transferBoard.run(transfer ? 1 : 0);
    }

    //runs one action until it's done, keeps everything else updated
    private void run(Action action) {
        boolean running = true;
        while (opModeIsActive() && running) {
            clearCache();
            TelemetryPacket packet = new TelemetryPacket();
            running = action.run(packet);
            updateMechanisms(drive.localizer.getPose());
            packet.put("Velocity", flywheel.returnVel());
            packet.put("targetVelocity", Flywheel.shotVelocity);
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
