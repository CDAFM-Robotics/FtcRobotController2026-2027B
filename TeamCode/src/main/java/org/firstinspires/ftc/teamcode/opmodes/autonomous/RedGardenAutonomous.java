package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.cdarobotics.cdalib.opmodes.ModularOpMode;
import com.cdarobotics.cdalib.tasks.DeferredTask;
import com.cdarobotics.cdalib.tasks.FollowPathTask;
import com.cdarobotics.cdalib.tasks.InstantTask;
import com.cdarobotics.cdalib.tasks.ParallelTask;
import com.cdarobotics.cdalib.tasks.SequentialTask;
import com.cdarobotics.cdalib.tasks.SleepTask;
import com.cdarobotics.cdalib.tasks.Task;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.devices.FusedTurretAngleSource;
import org.firstinspires.ftc.teamcode.pedropathing.Constants;
import org.firstinspires.ftc.teamcode.pedropathing.Paths.RedGardenPaths;
import org.firstinspires.ftc.teamcode.subsystems.AutoAimSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.FollowerPoseSource;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LauncherSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.tasks.Tasks;
import org.firstinspires.ftc.teamcode.util.PoseStorage;
import org.firstinspires.ftc.teamcode.util.PoseStorage.Alliance;

// Red Garden cycle auto (Dec 1: replaces the shoot-the-preload-then-park program). Starts one tile from the Garden corner
// facing the red wall, then: drive into the wall and sweep the ball out of the corner, cross to the far side, cycle the
// far flower, cross back, cycle the near flower, park. The intake extends and runs on each leg into a flower and stops
// once the robot is back. This program does not shoot.
// No @Photon: PhotonCore swaps in motors without their configured type, reversing every goBILDA 5202 (drive included).
@Autonomous(name = "Red Garden", group = "0Competition")
public class RedGardenAutonomous extends ModularOpMode {

    private Follower follower;
    private IntakeSubsystem intakeSubsystem;
    private TransferSubsystem transferSubsystem;
    private LauncherSubsystem launcherSubsystem;
    private Tasks tasks;
    private AutoAimSubsystem autoAimSubsystem;
    private TurretSubsystem turretSubsystem;

    // Deadlines. A pickup run-in that has not finished after this long (robot stuck against a ball or the Flower) is
    // dropped and the program carries on with the rest of that pickup and its return path.
    private static final long GARDEN_PICKUP_DEADLINE_MS = 3500;       // about 35 in of curve at normal speed
    private static final long FAR_FLOWER_PICKUP_DEADLINE_MS = 2000;   // 12 in
    private static final long NEAR_FLOWER_PICKUP_DEADLINE_MS = 3500;  // 43 in
    // Whole-run clock (30 s autonomous). A Flower cycle is only started if there is still time to finish it, shoot
    // and park; otherwise the robot goes straight to the parking zone. Estimates, not yet timed on the robot.
    private static final double FAR_FLOWER_LATEST_START_SEC = 20;    // needs about 6 s + 2.5 s to park
    private static final double NEAR_FLOWER_LATEST_START_SEC = 16;   // needs about 12.5 s: cross, cycle, shoot, park
    private final ElapsedTime autoTimer = new ElapsedTime();         // reset on Start
    // How long the intake stays extended and running on the Garden balls before it is retracted.
    private static final long GARDEN_INTAKE_EXTENDED_MS = 1000;
    // How long the intake and the transfer keep running after the Garden retract is commanded. The first 500 ms of it
    // are spent standing at the pickup spot, the rest while already driving to the far side.
    private static final long GARDEN_INTAKE_AFTER_RETRACT_MS = 1000;

    @Override
    protected void preload() {
        follower = Constants.createFollower(hardwareMap);
        follower.setPose(RedGardenPaths.START);   // re-applied in start() after the Pinpoint IMU recalibration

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
        autoAimSubsystem = new AutoAimSubsystem(new FollowerPoseSource(follower, Alliance.RED));
        registerSubsystem(autoAimSubsystem);
        turretSubsystem = new TurretSubsystem(hardwareMap, "pollenLauncherServo",
                new FusedTurretAngleSource(hardwareMap, "frontRightDriveMotor", "pollenLauncherServoVoltage"));
        turretSubsystem.setMoveInInit(true);   // home and aim during INIT, so the first shot does not wait for the turret
        registerSubsystem(turretSubsystem);
        tasks.setTurretOnTarget(turretSubsystem::isOnTarget);   // shots wait for the turret

        taskMaster.addTask(
            new SequentialTask(

                tasks.autoGetLaunchAllTask(),

                // Garden pickup: curve round to the +y side of the balls (intake still in), then extend the intake onto
                // them with the intake already running, retract after a moment, and keep the intake and the transfer
                // running for GARDEN_INTAKE_AFTER_RETRACT_MS after the retract (the last part of that overlaps the drive).
                new FollowPathTask(follower, RedGardenPaths.gardenPickup())
                        .raceWith(new SleepTask(GARDEN_PICKUP_DEADLINE_MS)),     // stuck: carry on
                tasks.autoGetStartIntakeTask(),          // intake and belt on first, so the rollers are already turning
                tasks.autoGetStartIntakeTransferTask(),  // when the intake reaches the balls
                tasks.autoGetExtendIntakeTask(),
                new SleepTask(GARDEN_INTAKE_EXTENDED_MS),
                tasks.autoGetRetractIntakeTask(),
                new SleepTask(500),                                              // still intaking; time for the retract
                // Not retracted after that half second (feedback): the extender servos have most likely shut themselves
                // off from pushing against the wall or a ball. Restart them (signal off 0.5 s, then on again at the
                // retracted position), the same thing gp1 Triangle does in Whole Bot Test.
                new DeferredTask(() -> {
                    boolean retracted = intakeSubsystem.isRetracted();
                    android.util.Log.d("GardenPickup", "after retract + 500 ms: retracted=" + retracted);
                    return retracted ? new SleepTask(0) : new SequentialTask(
                            new InstantTask(intakeSubsystem::restartExtender),
                            new SleepTask(900));
                }),

                new ParallelTask(
                    new FollowPathTask(follower, RedGardenPaths.wallToFar()),
                    tasks.autoGetSpinUpLauncherTask(1100),   // pre-spin on the way; the gate stays closed
                    new SequentialTask(                      // intake + transfer stay on until 2 s after the retract
                        new SleepTask(GARDEN_INTAKE_AFTER_RETRACT_MS - 500),
                        tasks.autoGetStopIntakeTask(),
                        tasks.autoGetStopIntakeTransferTask()
                    )
                ),

                tasks.autoGetLaunchAllTask()



                /*

                // Far flower, then the near flower, then park - each only if there is time left (see the constants).
                new DeferredTask(() -> autoTimer.seconds() < FAR_FLOWER_LATEST_START_SEC
                        ? new SequentialTask(
                                flowerCycle(RedGardenPaths.pickupFarFlower(), RedGardenPaths.farFlowerToFar(), FAR_FLOWER_PICKUP_DEADLINE_MS),
                                tasks.autoGetLaunchAllTask(),
                                new DeferredTask(() -> autoTimer.seconds() < NEAR_FLOWER_LATEST_START_SEC
                                        ? new SequentialTask(
                                                new FollowPathTask(follower, RedGardenPaths.farToNear()),
                                                flowerCycle(RedGardenPaths.pickupNearFlower(), RedGardenPaths.nearFlowerToNear(), NEAR_FLOWER_PICKUP_DEADLINE_MS),
                                                tasks.autoGetLaunchAllTask(),
                                                new FollowPathTask(follower, RedGardenPaths.nearToPark()))
                                        : new FollowPathTask(follower, RedGardenPaths.farToPark())))
                        : new FollowPathTask(follower, RedGardenPaths.farToPark()))

                 */
            )
        );
    }

    /**
     * One Flower pickup, in the same shape as the Garden pickup above: bar down and intake on, drive in (with a
     * deadline), wait for the balls, bar up and intake off, drive back; the flywheel pre-spins at the shooting-table
     * speed on the way back. The caller shoots afterwards.
     */
    private Task flowerCycle(Path toFlower, Path back, long deadlineMs) {
        return new ParallelTask(
            new SequentialTask(
                tasks.autoGetPollenBarDownTask(),
                tasks.autoGetStartIntakeTask(),
                tasks.autoGetStartIntakeTransferTask(),
                new FollowPathTask(follower, toFlower)
                        .raceWith(new SleepTask(deadlineMs)),        // stuck: carry on to the return path
                new SleepTask(500),                                  // let the intake pull the balls in
                tasks.autoGetPollenBarUpTask(),
                tasks.autoGetStopIntakeTask(),
                tasks.autoGetStopIntakeTransferTask(),
                new FollowPathTask(follower, back)
            ),
            new SequentialTask(
                new SleepTask(1500),
                tasks.autoGetSpinUpLauncherTask()
            )
        );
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
                phase, System.nanoTime() / 1_000_000L, follower.pose().x(), follower.pose().y(),
                Math.toDegrees(follower.pose().heading()), autoAimSubsystem.getTurretTargetDeg(),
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
        addTurretTelemetry();
        follower.update();
        logTurretAim("init");
    }

    @Override
    public void start() {
        follower.setPose(RedGardenPaths.START);
        autoTimer.reset();
        super.start();
    }

    @Override
    public void loop() {
        updateTurret();
        super.loop();
        addTurretTelemetry();
        follower.update();
        logTurretAim("run");
        PoseStorage.saveFromAutonomous(follower.pose(), Alliance.RED);   // TeleOp picks this up at INIT
    }
}
