package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.cdarobotics.cdalib.opmodes.ModularOpMode;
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

// Red Garden cycle auto (Dec 8). Starts at the shoot pose one tile from the Garden corner, then:
//   1. shoots the preloads from there;
//   2. shootToGarden: Garden pickup in the corner, then shoots those balls from the corner;
//   3. near flower: curves out to a lineup spot facing it, drives straight in, picks up, backs straight out,
//      then drives to the far shoot pose;
//   4. shoots there;
//   5. farShootToFarFlower: into the far flower, picking up and shooting at the same time;
//   6. farFlowerToPark: parks.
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

    // Blue runs this same program (see the Blue subclass): the Follower is given the same Red poses and drives the
    // same Red paths, in a frame turned 180 deg about the field centre (70.75, 70.75), which is how Blue's side of
    // the field looks from Blue's start. Only what needs the true field pose is told it turned back, through
    // poseSource: the auto-aim, the TurretAim log and the pose saved for TeleOp. On Red nothing changes.
    protected Alliance alliance() { return Alliance.RED; }
    private FollowerPoseSource poseSource;

    // Deadlines. A pickup run-in that has not finished after this long (robot stuck against a ball or the Flower) is
    // dropped and the program carries on with the rest of that pickup. Each is about 1 s per 10 in of path plus the
    // turn, the same allowance as the Garden pickup (35 in with a 187 deg turn in 3.5 s).

    public static final long GARDEN_PICKUP_DEADLINE_MS = 3500;       // shootToGarden: 35 in, 187 deg turn
    // lineupToNearFlower: 14.5 in straight, no turn. The drive in never ends by itself (Dec 8 22:47 log: the robot
    // reached the flower about 0.5 s in and then sat there until this deadline), so this is the time spent in the
    // flower. Dec 8: 1500 (was 2500), 1 s less pickup time at the red wall flower: about 1 s in the flower.
    public static final long NEAR_FLOWER_PICKUP_DEADLINE_MS = 1500;
    public static final long FAR_FLOWER_PICKUP_DEADLINE_MS = 3500;   // farShootToFarFlower: 36 in, 180 deg turn (Dec 8: was 2000)

    public static final long GARDEN_INTAKE_EXTENDED_MS = 500;
    // Intake and belt keep running this long after the intake is pulled back in at the corner, before the corner
    // volley. Dec 8: 750 (was 2500, from Red Garden with Hive): the wait in the corner was far too long. The intake
    // runs on through the volley, so a ball still on its way in is fed up while the gate is open.
    private static final long GARDEN_INTAKE_AFTER_RETRACT_MS = 750;
    // Corner volley: how long the gate stays open, with the intake running. Dec 8: 2000 (was 3000, from Red Garden
    // with Hive): too long a wait after the shots. On Dec 6 the Hive auto left a ball behind at 2 s, so watch for one.
    private static final long CORNER_GATE_OPEN_MS = 2000;

    // Near flower (red wall flower). Dec 8: 2 s less pickup time there: no wait in the flower (was 1000; the bar is
    // down and the intake running from the start of the path out of the Garden), and the intake runs on for 500 ms of
    // the back-out instead of 1500, so the robot no longer sits at the lineup spot waiting for that to finish.
    public static final long FLOWER_PICKUP_BAR_DOWN_MS = 0;          // near flower: wait in the flower
    private static final long FLOWER_INTAKE_AFTER_DRIVE_MS = 500;    // near flower: intake run-on on the back-out
    // Shooting from the far flower: how long the gate stays open while the intake keeps feeding from the flower.
    public static final long FLOWER_SHOOT_GATE_OPEN_MS = 2000;

    private static final double FAR_PRE_SPIN_VELOCITY = 1100;
    // Dec 8: every shot waits for the wheel to reach its full target velocity (the default allows 30 ticks/s below),
    // then 0.5 s more to settle (was 0.2), before the gate opens. If the wheel never quite reaches its target, the
    // wait ends at the 3 s spin-up timeout in Tasks. Dec 8 LauncherVelocity log: once the wheel first reaches its
    // target it stays within about +/-20 ticks/s (one velocity-reading step) with no overshoot, so the settle time is
    // margin rather than something the wheel needs.
    private static final double LAUNCHER_AT_SPEED_TOLERANCE = 0;
    private static final long PRE_SHOT_DELAY_MS = 500;        // flywheel pre-spin on the drive to FAR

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
        poseSource = new FollowerPoseSource(follower, this::alliance, () -> alliance() == Alliance.BLUE);
        autoAimSubsystem = new AutoAimSubsystem(poseSource);
        registerSubsystem(autoAimSubsystem);
        turretSubsystem = new TurretSubsystem(hardwareMap, "pollenLauncherServo",
                new FusedTurretAngleSource(hardwareMap, "frontRightDriveMotor", "pollenLauncherServoVoltage"));
        turretSubsystem.setMoveInInit(true);   // home and aim during INIT, so the first shot does not wait for the turret
        registerSubsystem(turretSubsystem);
        tasks.setTurretOnTarget(turretSubsystem::isOnTarget);   // shots wait for the turret
        tasks.setLauncherAtSpeedTolerance(LAUNCHER_AT_SPEED_TOLERANCE);   // shots wait for the full target velocity
        tasks.setPreShotDelayMs(PRE_SHOT_DELAY_MS);

        taskMaster.addTask(
            new SequentialTask(

                // 1. Preloads, from the start (shoot) pose.
                tasks.autoGetLaunchAllTask(),

                // 2. Garden pickup in the corner. The flywheel spins up while the intake finishes (the gate is closed,
                //    so nothing reaches it), then the corner volley: intake on so every Garden ball comes up.
                tasks.autoGetGardenIntakeTask(
                        RedGardenPaths.shootToGarden(),
                        GARDEN_PICKUP_DEADLINE_MS, GARDEN_INTAKE_EXTENDED_MS, GARDEN_INTAKE_AFTER_RETRACT_MS,
                        tasks.autoGetSpinUpLauncherTask()),   // pre-spin at the shooting-table speed for the corner
                tasks.autoGetStartIntakeTask(),
                tasks.autoGetLaunchAllTask(CORNER_GATE_OPEN_MS),
                tasks.autoGetStopIntakeTask(),

                // 3. Near flower: curve out of the corner to the lineup spot, already facing the flower, with the bar
                //    coming down at the start of that curve; then the pickup drives STRAIGHT in and backs STRAIGHT out to the lineup spot
                //    (bar up 0.5 s into it, intake on for 1.5 s). No turning with the bar near the flower. Then the
                //    drive to the far shoot pose, pre-spinning the flywheel on the way.
                new ParallelTask(
                        new FollowPathTask(follower, RedGardenPaths.gardenToNearFlowerLineup()),
                        tasks.autoGetPollenBarDownTask()),   // Dec 8: bar down from the start of this path
                tasks.autoGetFlowerIntakeTask(
                        RedGardenPaths.lineupToNearFlower(), RedGardenPaths.nearFlowerToLineup(),
                        NEAR_FLOWER_PICKUP_DEADLINE_MS, FLOWER_PICKUP_BAR_DOWN_MS, FLOWER_INTAKE_AFTER_DRIVE_MS),
                new ParallelTask(
                        new FollowPathTask(follower, RedGardenPaths.nearFlowerLineupToFarShoot()),
                        tasks.autoGetSpinUpLauncherTask(FAR_PRE_SPIN_VELOCITY)),

                // 4. Shoot from the far shoot pose.
                tasks.autoGetLaunchAllTask(),

                // 5. Far flower: start firing as soon as the robot is in position, intaking from the flower at the
                //    same time; the robot stays there and the bar stays down.
                tasks.autoGetFlowerIntakeAndLaunchTask(
                        RedGardenPaths.farShootToFarFlower(),
                        FAR_FLOWER_PICKUP_DEADLINE_MS, FLOWER_SHOOT_GATE_OPEN_MS),

                // 6. Stop the intake, back out of the flower and park. The intake only stops once the bar is raised
                //    (IntakeSubsystem runs it for as long as the bar is down, and 0.5 s after), so the bar goes up here.
                new ParallelTask(
                        tasks.autoGetStopIntakeTask(),
                        tasks.autoGetPollenBarUpTask(),
                        new FollowPathTask(follower, RedGardenPaths.farFlowerToPark()))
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
        addTurretTelemetry();
        follower.update();
        // logTurretAim("init");   // Dec 11: per-loop log off for loop speed; uncomment to bring it back
    }

    @Override
    public void start() {
        follower.setPose(RedGardenPaths.START);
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
