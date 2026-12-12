package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.cdarobotics.cdalib.opmodes.ModularOpMode;
import com.cdarobotics.cdalib.tasks.DeferredTask;
import com.cdarobotics.cdalib.tasks.FollowPathTask;
import com.cdarobotics.cdalib.tasks.ParallelTask;
import com.cdarobotics.cdalib.tasks.SequentialTask;
import com.cdarobotics.cdalib.tasks.SleepTask;
import com.cdarobotics.cdalib.tasks.Task;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.devices.FusedTurretAngleSource;
import org.firstinspires.ftc.teamcode.pedropathing.Constants;
import org.firstinspires.ftc.teamcode.pedropathing.Paths.RedFlowerPaths;
import org.firstinspires.ftc.teamcode.subsystems.AutoAimSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.FollowerPoseSource;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LauncherSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.tasks.Tasks;
import org.firstinspires.ftc.teamcode.util.PoseStorage;
import org.firstinspires.ftc.teamcode.util.PoseStorage.Alliance;

// Red Flower (Dec 6: replaces the wait-12-s, shoot-the-preload, park program). For sharing the field with a partner. Starts in the middle of the third column of tiles,
// facing the far wall with its front against it. Waits (15 s by default; dpad up / down on either gamepad during
// INIT changes it by 1 s), shoots the preload from the start, backs off and slides across into the far flower, picks up and
// shoots there like Red Garden, then parks in the top half of the loading zone.
// No @Photon: PhotonCore swaps in motors without their configured type, reversing every goBILDA 5202 (drive included).
@Autonomous(name = "Red Flower", group = "0Competition")
public class RedFlowerAutonomous extends ModularOpMode {

    private Follower follower;
    private IntakeSubsystem intakeSubsystem;
    private TransferSubsystem transferSubsystem;
    private LauncherSubsystem launcherSubsystem;
    private Tasks tasks;
    private AutoAimSubsystem autoAimSubsystem;
    private TurretSubsystem turretSubsystem;

    // Blue runs this same program (see the Blue subclass): the Follower is given the same Red poses and drives the
    // same Red paths, in a frame turned 180 deg about the field centre (70.75, 70.75), which is how Blue's side of
    // the field looks from Blue's start. Only what needs the true field pose is told it turned back, through
    // poseSource: the auto-aim, the TurretAim log and the pose saved for TeleOp. On Red nothing changes.
    protected Alliance alliance() { return Alliance.RED; }
    private FollowerPoseSource poseSource;

    // Start wait in seconds: set during INIT with dpad up / down on gamepad 1 or 2, 1 s per press.
    public static final int DEFAULT_START_WAIT_SEC = 15;
    public static final int MAX_START_WAIT_SEC = 25;
    private int startWaitSec = DEFAULT_START_WAIT_SEC;
    private boolean waitUpWasPressed, waitDownWasPressed;

    // The drive from the start into the far flower (about 40 in, with a half turn) is dropped after this long (robot
    // stuck) and the program carries on with the shot.
    public static final long FAR_FLOWER_DRIVE_DEADLINE_MS = 3500;
    // Shooting from the flower: how long the gate stays open while the intake keeps feeding from the flower.
    public static final long FLOWER_SHOOT_GATE_OPEN_MS = 3500;   // Dec 6: was 2000; the bar came up too early

    @Override
    protected void preload() {
        follower = Constants.createFollower(hardwareMap);
        follower.setPose(RedFlowerPaths.WAIT_START);   // re-applied in start() after the Pinpoint IMU recalibration

        intakeSubsystem = new IntakeSubsystem(hardwareMap, telemetry, "intakeMotor", "leftExtenderServo", "rightExtenderServo", "wedgeServo");
        transferSubsystem = new TransferSubsystem(hardwareMap, "transferMotor", "pollenGateServo");
        launcherSubsystem = new LauncherSubsystem(hardwareMap, telemetry, "pollenLauncherMotor");

        // Flywheel speed from the shooting table (AutoAimSubsystem's shot map) at the robot's current position, as is,
        // no boost. (Dec 5: was the launcher's fixed default, 1460.) autoAimSubsystem is created further down; the
        // lambda only reads it once the OpMode is running.
        tasks = new Tasks(follower, intakeSubsystem, transferSubsystem, launcherSubsystem, bindingManager,
                () -> autoAimSubsystem.getPollenBaseVelocity());

        registerSubsystem(intakeSubsystem);
        registerSubsystem(transferSubsystem);
        registerSubsystem(launcherSubsystem);
        // Turret: the same two subsystems, built and registered the same way as in Competition TeleOp, and driven by
        // the same updateTurret() below. The only difference is where the pose comes from (the Follower).
        poseSource = new FollowerPoseSource(follower, this::alliance, () -> alliance() == Alliance.BLUE);
        autoAimSubsystem = new AutoAimSubsystem(poseSource);
        registerSubsystem(autoAimSubsystem);
        turretSubsystem = new TurretSubsystem(hardwareMap, "pollenLauncherServo",
                new FusedTurretAngleSource(hardwareMap, "frontRightDriveMotor", "pollenLauncherServoVoltage"));
        turretSubsystem.setMoveInInit(true);   // home and aim during INIT, so the first shot does not wait for the turret
        registerSubsystem(turretSubsystem);
        tasks.setTurretOnTarget(turretSubsystem::isOnTarget);   // shots wait for the turret

        taskMaster.addTask(
            new SequentialTask(

                // The start wait. Deferred, so the SleepTask is only built when Play is pressed and uses the wait as
                // it was set on the gamepads during INIT.
                new DeferredTask(() -> new SleepTask(startWaitSec * 1000L)),

                tasks.autoGetLaunchAllTask(),

                // Far flower: start firing as soon as the robot is in position, intaking from the flower at the same
                // time; the robot stays there and the bar stays down.
                tasks.autoGetFlowerIntakeAndLaunchTask(
                        RedFlowerPaths.waitStartToFarFlower(),
                        FAR_FLOWER_DRIVE_DEADLINE_MS, FLOWER_SHOOT_GATE_OPEN_MS),

                // Then stop the intake, back out of the flower and park. The intake only stops once the bar is raised
                // (IntakeSubsystem runs it for as long as the bar is down, and 0.5 s after), so the bar goes up here.
                new ParallelTask(
                        tasks.autoGetStopIntakeTask(),
                        tasks.autoGetPollenBarUpTask(),
                        new FollowPathTask(follower, RedFlowerPaths.farFlowerToFlowerPark()))
            )
        );
    }

    /** INIT only: dpad up / down on gamepad 1 or 2 changes the start wait by 1 s per press. */
    private void adjustStartWait() {
        boolean up = gamepad1.dpad_up || gamepad2.dpad_up;
        boolean down = gamepad1.dpad_down || gamepad2.dpad_down;
        if (up && !waitUpWasPressed) startWaitSec = Math.min(MAX_START_WAIT_SEC, startWaitSec + 1);
        if (down && !waitDownWasPressed) startWaitSec = Math.max(0, startWaitSec - 1);
        waitUpWasPressed = up;
        waitDownWasPressed = down;
        telemetry.addData("Start wait", "%d s  (dpad up / down, gamepad 1 or 2)", startWaitSec);
    }

    /** Turret commands for this loop, copied from Competition TeleOp (no gamepad trim / re-home). */
    private void updateTurret() {
        if (turretSubsystem.isHomed() && autoAimSubsystem.isAvailable()) {
            turretSubsystem.setAimDeg(autoAimSubsystem.getTurretTargetDeg());   // unwinds when it must
        } else if (turretSubsystem.isHomed()) {
            turretSubsystem.setTargetDeg(TurretSubsystem.homeAngleDeg);
        }
    }

    private void addTurretTelemetry() {
        autoAimSubsystem.addTelemetry(telemetry);
        turretSubsystem.addTelemetry(telemetry);
    }

    /** One line per loop in the robot log, so the aim can be checked after a run (grep TurretAim). */
    private void logTurretAim(String phase) {
        android.util.Log.d("TurretAim", String.format("%s t_ms=%d x=%.1f y=%.1f h=%.1f aim=%.1f target=%.1f angle=%.1f power=%.2f on_target=%d",
                phase, System.nanoTime() / 1_000_000L, poseSource.getX(), poseSource.getY(),
                Math.toDegrees(poseSource.getHeading()), autoAimSubsystem.getTurretTargetDeg(),
                turretSubsystem.getTargetDeg(), turretSubsystem.getAngleDeg(), turretSubsystem.getPower(),
                turretSubsystem.isOnTarget() ? 1 : 0));
    }

    @Override
    public void init_loop() {
        // ModularOpMode only refreshes the hubs' bulk data in loop(), not during INIT. Without this the turret encoder
        // reading stays frozen through INIT, so a turret that moves in INIT never sees itself arrive and keeps turning
        // (Dec 5: that is what happened after setMoveInInit(true) was added).
        for (com.qualcomm.hardware.lynx.LynxModule hub : hardwareMap.getAll(com.qualcomm.hardware.lynx.LynxModule.class)) {
            hub.clearBulkCache();
        }
        updateTurret();   // before Start: aim from the start pose as soon as the turret has homed
        super.init_loop();
        adjustStartWait();
        addTurretTelemetry();
        follower.update();
        // logTurretAim("init");   // Dec 11: per-loop log off for loop speed; uncomment to bring it back
    }

    @Override
    public void start() {
        follower.setPose(RedFlowerPaths.WAIT_START);
        super.start();
    }

    @Override
    public void loop() {
        updateTurret();
        super.loop();
        addTurretTelemetry();
        follower.update();
        // logTurretAim("run");   // Dec 11: per-loop log off for loop speed; uncomment to bring it back
        // TeleOp picks this up at INIT: the true field pose and the alliance.
        PoseStorage.save(poseSource.getX(), poseSource.getY(), poseSource.getHeading(), alliance(),
                PoseStorage.Source.AUTONOMOUS);
    }
}
