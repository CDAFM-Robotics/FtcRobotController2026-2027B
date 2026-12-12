package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.cdarobotics.cdalib.opmodes.ModularOpMode;
import com.cdarobotics.cdalib.tasks.DeferredTask;
import com.cdarobotics.cdalib.tasks.FollowPathTask;
import com.cdarobotics.cdalib.tasks.InstantTask;
import com.cdarobotics.cdalib.tasks.ParallelTask;
import com.cdarobotics.cdalib.tasks.SequentialTask;
import com.cdarobotics.cdalib.tasks.SleepTask;
import com.cdarobotics.cdalib.tasks.Task;
import com.cdarobotics.cdalib.tasks.WaitUntilTask;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.devices.FusedTurretAngleSource;
import org.firstinspires.ftc.teamcode.pedropathing.Constants;
import org.firstinspires.ftc.teamcode.pedropathing.Paths.RedFlowerPaths;
import org.firstinspires.ftc.teamcode.pedropathing.Paths.RedGardenPaths;
import org.firstinspires.ftc.teamcode.subsystems.AutoAimSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.FollowerPoseSource;
import org.firstinspires.ftc.teamcode.subsystems.HiveVisionSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.HiveVisionSubsystem.HiveSide;
import org.firstinspires.ftc.teamcode.subsystems.HiveVisionSubsystem.Mode;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LauncherSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.tasks.Tasks;
import org.firstinspires.ftc.teamcode.util.PoseStorage;
import org.firstinspires.ftc.teamcode.util.PoseStorage.Alliance;

// AUTO MENU (Dec 10): one autonomous program for every routine in the game strategy (doc/game-strategy.md, section 4),
// chosen during INIT on the Driver Station with either gamepad:
//   dpad up / down     move between the options
//   dpad left / right  change the value of the option the ">" is on
// Options: Alliance (RED / BLUE), Routine, Start delay (0-25 s). Under them the screen says where to put the robot.
// The choice is taken when Play is pressed and is remembered for the next INIT (until the robot app restarts).
//
// Routines (the single-routine programs they come from are still there as a fallback and are not changed by this):
//   Garden with Hive   RedGardenAutoWithHive: preload volley, Hive look, Garden corner (or not), red wall flower, far
//                      volley, far flower, park-and-shoot in the top half of the LOADING ZONE.
//   Flower             RedFlowerAutonomous, but it waits at the far wall until the camera sees the Hive tipped
//                      toward the far side (instead of a fixed 15 s): then preload volley, far flower pickup, and
//                      the flower balls shot from the park spot in the top half. No tip by 15 s after Play: it parks without shooting.
//   Garden Side Only   NEW, not run on the robot yet: preload volley, Hive look, Garden corner pickup and volley
//                      (skipped if the Hive tipped), red wall flower, park in the bottom half, and a volley from
//                      there only if the camera sees the cell up and still.
// There is no Garden Push here: a partner that cannot move is pushed into the LOADING ZONE in TELEOP, and AUTO runs
// Garden with Hive (the Red Garden Push program is still on the Driver Station).
// The timings below are COPIES of those programs' numbers: a tuning change there has to be repeated here.
//
// BLUE: the field is the same turned 180 deg about its centre, so on Blue the robot drives the RED paths in a turned
// frame: the Follower is given the Red start pose and never knows the difference. Only what needs the real field
// pose is given it turned back (x -> 141.5 - x, y -> 141.5 - y, heading + 180): the auto-aim (FollowerPoseSource),
// the pose handed to TeleOp, and the TurretAim log. Blue has not been tuned or run.
// No @Photon: PhotonCore swaps in motors without their configured type, reversing every goBILDA 5202 (drive included).
@Autonomous(name = "Auto Menu", group = "0Competition")
public class AutoMenuAutonomous extends ModularOpMode {

    // ---- The menu ----
    private enum Routine {
        GARDEN_WITH_HIVE("Garden with Hive", 0),
        FLOWER("Flower", 0),   // Dec 10: 0 (was 15): it now waits for the Hive to tip, see flowerRoutine()
        GARDEN_SIDE_ONLY("Garden Side Only", 0);

        final String label;
        final int defaultDelaySec;
        Routine(String label, int defaultDelaySec) {
            this.label = label;
            this.defaultDelaySec = defaultDelaySec;
        }
    }

    public static final int MAX_START_DELAY_SEC = 25;
    // The choices. Static, so the next INIT starts from the last choice (until the robot app restarts).
    private static Alliance alliance = Alliance.RED;
    private static Routine routine = Routine.GARDEN_WITH_HIVE;
    private static int startDelaySec = Routine.GARDEN_WITH_HIVE.defaultDelaySec;

    private static final int ROW_ALLIANCE = 0, ROW_ROUTINE = 1, ROW_DELAY = 2, ROW_COUNT = 3;
    private int cursorRow = ROW_ALLIANCE;
    private boolean started = false;

    // ---- The robot ----
    private Follower follower;
    private IntakeSubsystem intakeSubsystem;
    private TransferSubsystem transferSubsystem;
    private LauncherSubsystem launcherSubsystem;
    private Tasks tasks;
    private AutoAimSubsystem autoAimSubsystem;
    private TurretSubsystem turretSubsystem;
    private HiveVisionSubsystem hive;
    private HiveStartLook startLook;
    private HiveUpLook upLook;
    private HiveUpLook tipLook;
    private boolean flowerTipSeen = false;
    private String flowerTipText = "";
    private final ElapsedTime runTimer = new ElapsedTime();   // since Play

    // Hive telemetry and log, as in RedGardenAutoWithHive.
    private static final double HIVE_LOOK_SPOT_RADIUS_IN = 4.0;
    private String lastHiveReport = "";
    private int lastHiveFrames = -1;
    private final ElapsedTime hiveClock = new ElapsedTime();
    private final ElapsedTime hiveLogTimer = new ElapsedTime();

    // ---- Garden with Hive and Garden Side Only: RedGardenAutoWithHive's numbers (copied Dec 10; see the notes there) ----
    private static final long GARDEN_PICKUP_DEADLINE_MS = 3500;
    private static final long NEAR_FLOWER_PICKUP_DEADLINE_MS = 1500;
    private static final long FAR_FLOWER_PICKUP_DEADLINE_MS = 3500;
    private static final long GARDEN_INTAKE_EXTENDED_MS = 500;
    private static final long GARDEN_INTAKE_AFTER_RETRACT_MS = 750;
    private static final long FIRST_VOLLEY_GATE_OPEN_MS = 1000;   // do not go below about 900
    private static final long CORNER_GATE_OPEN_MS = 1200;
    private static final long FLOWER_PICKUP_BAR_DOWN_MS = 300;   // Dec 11: 300 (was 0): the wall flower pickup was a little too short
    private static final long FLOWER_PULL_IN_MS = 500;
    private static final long FLOWER_INTAKE_AFTER_DRIVE_MS = 1500;
    // Far flower: the wait in the flower is 500, as in RedGardenAutoWithHive (1000 was tried on Dec 10 and taken back).
    // Dec 10, this program only: the intake and belt run 0.5 s longer after leaving it (RedGardenAutoWithHive: 1500).
    private static final long FAR_FLOWER_PICKUP_WAIT_MS = 800;   // Dec 11: 800 (was 500): the far flower pickup was a little too short
    private static final long FAR_FLOWER_INTAKE_AFTER_DRIVE_MS = 2000;
    private static final double FAR_PRE_SPIN_VELOCITY = 1320;    // drive to the far shoot pose (shot speed 1326)
    private static final double PARK_PRE_SPIN_VELOCITY = 1335;   // back-out to PARK_SHOOT (shot speed 1344)
    private static final double HIVE_LAUNCHER_AT_SPEED_TOLERANCE = 0;
    private static final long HIVE_PRE_SHOT_DELAY_MS = 200;

    // ---- Garden Side Only ----
    // Lineup spot to the park spot, 51 in with a quarter turn. Dec 11: 7000 (was 5000), so that a slow drive is not
    // cut off short of the zone.
    private static final long GARDEN_SIDE_PARK_DEADLINE_MS = 7000;

    // ---- Flower: the wait for the Hive to tip (Dec 10) ----
    // The robot waits at the start spot until the camera sees our far-side cell up and holding still, which means the
    // partner on the Garden side has tipped the Hive toward us. If that has not happened this long after Play, it
    // parks without shooting. 15 s: the rest of the routine (two volleys, the flower and the park) ran in the 15 s
    // left after Red Flower's 15 s wait. With no camera the robot shoots at this time, as Red Flower does.
    private static final double FLOWER_TIP_DEADLINE_SEC = 15;
    // With no tip the robot does not move until 4 s are left of the 30 s (the park drive is about 48 in).
    private static final double FLOWER_NO_TIP_PARK_AT_SEC = 26;

    // Flower, the park-and-shoot spot only (Dec 10): wait this long after arriving, before the volley starts. The
    // turret was still shaking when the shot was taken straight off the drive.
    private static final long FLOWER_PARK_SHOOT_SETTLE_MS = 500;

    // ---- Flower: RedFlowerAutonomous's numbers ----
    private static final long FLOWER_ROUTINE_DRIVE_DEADLINE_MS = 3500;

    // ---- Flower: the Tasks defaults that program runs with ----
    private static final double DEFAULT_LAUNCHER_AT_SPEED_TOLERANCE = 30;
    private static final long DEFAULT_PRE_SHOT_DELAY_MS = 0;

    @Override
    protected void preload() {
        follower = Constants.createFollower(hardwareMap);

        intakeSubsystem = new IntakeSubsystem(hardwareMap, telemetry, "intakeMotor", "leftExtenderServo", "rightExtenderServo", "wedgeServo");
        transferSubsystem = new TransferSubsystem(hardwareMap, "transferMotor", "pollenGateServo");
        launcherSubsystem = new LauncherSubsystem(hardwareMap, telemetry, "pollenLauncherMotor");

        // Flywheel speed from the shooting table at the robot's current position, as is, no boost.
        tasks = new Tasks(follower, intakeSubsystem, transferSubsystem, launcherSubsystem, bindingManager,
                () -> autoAimSubsystem.getPollenBaseVelocity());

        registerSubsystem(intakeSubsystem);
        registerSubsystem(transferSubsystem);
        registerSubsystem(launcherSubsystem);
        // The auto-aim reads the alliance from the menu, and on Blue the pose turned back to the real field.
        autoAimSubsystem = new AutoAimSubsystem(
                new FollowerPoseSource(follower, () -> alliance, () -> alliance == Alliance.BLUE));
        registerSubsystem(autoAimSubsystem);
        turretSubsystem = new TurretSubsystem(hardwareMap, "pollenLauncherServo",
                new FusedTurretAngleSource(hardwareMap, "frontRightDriveMotor", "pollenLauncherServoVoltage"));
        turretSubsystem.setMoveInInit(true);   // home and aim during INIT, so the first shot does not wait for the turret
        registerSubsystem(turretSubsystem);
        tasks.setTurretOnTarget(turretSubsystem::isOnTarget);   // shots wait for the turret

        hive = new HiveVisionSubsystem(hardwareMap, hiveAlliance());
        hive.setMode(Mode.OFF);    // switched on only for the looks: Garden with Hive after its first volley, Garden Side Only before its last
        registerSubsystem(hive);
        startLook = new HiveStartLook(hive, launcherSubsystem::getPollenCurrentVelocity, this::aimedAt);
        upLook = new HiveUpLook(hive, this::aimedAt, "last volley");
        tipLook = new HiveUpLook(hive, this::aimedAt, "waiting for the tip");

        applySelection();   // start pose for the choice remembered from last time

        // Built when Play is pressed, from what the menu shows then.
        taskMaster.addTask(new DeferredTask(() -> new SequentialTask(
                new SleepTask(startDelaySec * 1000L),
                buildRoutine())));
    }

    // =====================================================================================================
    // Menu
    // =====================================================================================================

    /** INIT only: reads the dpads of both gamepads, changes the choice and draws the menu. */
    private void updateMenu() {
        // "|", not "||": both gamepads' presses have to be read every loop, or a press is kept for later.
        boolean up = gamepad1.dpadUpWasPressed() | gamepad2.dpadUpWasPressed();
        boolean down = gamepad1.dpadDownWasPressed() | gamepad2.dpadDownWasPressed();
        boolean left = gamepad1.dpadLeftWasPressed() | gamepad2.dpadLeftWasPressed();
        boolean right = gamepad1.dpadRightWasPressed() | gamepad2.dpadRightWasPressed();

        if (up) cursorRow = (cursorRow + ROW_COUNT - 1) % ROW_COUNT;
        if (down) cursorRow = (cursorRow + 1) % ROW_COUNT;
        int step = (right ? 1 : 0) - (left ? 1 : 0);
        if (step != 0) {
            if (cursorRow == ROW_ALLIANCE) {
                alliance = alliance == Alliance.RED ? Alliance.BLUE : Alliance.RED;
                applySelection();
            } else if (cursorRow == ROW_ROUTINE) {
                int n = Routine.values().length;
                routine = Routine.values()[(routine.ordinal() + step + n) % n];
                startDelaySec = routine.defaultDelaySec;   // each routine comes with its own usual delay
                applySelection();
            } else {
                startDelaySec = Math.max(0, Math.min(MAX_START_DELAY_SEC, startDelaySec + step));
            }
        }
        drawMenu();
    }

    private void drawMenu() {
        telemetry.addLine("=== AUTO MENU ===   dpad up/down: option   left/right: value   (gamepad 1 or 2)");
        telemetry.addLine(menuRow(ROW_ALLIANCE, "Alliance", alliance.toString()));
        telemetry.addLine(menuRow(ROW_ROUTINE, "Routine", routine.label));
        telemetry.addLine(menuRow(ROW_DELAY, "Start delay", startDelaySec + " s"));
        telemetry.addLine("   Start at: " + startPositionText());
        telemetry.addLine("");
    }

    private String menuRow(int row, String name, String value) {
        return (row == cursorRow ? "> " : "   ") + name + ":  < " + value + " >";
    }

    /** The choice as one line, shown while the routine runs. */
    private String selectionText() {
        return alliance + "  " + routine.label + "  (start delay " + startDelaySec + " s)";
    }

    /** Takes a new alliance or routine into use: the start pose (so the turret aims from it during INIT) and the Hive
     *  camera's alliance. */
    private void applySelection() {
        follower.setPose(startPose());
        if (hive != null) hive.setAlliance(hiveAlliance());
    }

    /** The start pose of the chosen routine, in the frame the Follower drives in (the Red one, also on Blue). */
    private Pose startPose() {
        switch (routine) {
            case FLOWER:      return RedFlowerPaths.MENU_FLOWER_START;
            default:          return RedGardenPaths.START;
        }
    }

    /** Where to put the robot, in words, with the real field position and heading. */
    private String startPositionText() {
        String ownWall = alliance == Alliance.RED ? "red" : "blue";
        // On Red the Garden corner is at the audience wall; on Blue everything is turned half a turn.
        String gardenWall = alliance == Alliance.RED ? "audience" : "far";
        String flowerWall = alliance == Alliance.RED ? "far" : "audience";
        String where;
        switch (routine) {
            case FLOWER:
                where = "Flower side, middle of the 3rd tile from the " + ownWall + " wall, BACK against the "
                        + flowerWall + " wall, facing the field";
                break;
            default:
                where = "Garden side, 2nd tile from the " + ownWall + " wall, BACK against the " + gardenWall
                        + " wall, facing the field";
        }
        Pose p = startPose();
        double h = Math.toDegrees(fieldHeading(p.heading()));
        return String.format("%s  (x %.1f, y %.1f, facing %.0f deg)", where, fieldX(p.x()), fieldY(p.y()), h);
    }

    // ---- Real field pose from the Follower's (see BLUE at the top) ----
    private double fieldX(double x) { return alliance == Alliance.BLUE ? FollowerPoseSource.FIELD_SIZE_IN - x : x; }
    private double fieldY(double y) { return alliance == Alliance.BLUE ? FollowerPoseSource.FIELD_SIZE_IN - y : y; }
    private double fieldHeading(double h) {
        return alliance == Alliance.BLUE ? Math.atan2(-Math.sin(h), -Math.cos(h)) : h;
    }

    private HiveVisionSubsystem.Alliance hiveAlliance() {
        return alliance == Alliance.RED ? HiveVisionSubsystem.Alliance.RED : HiveVisionSubsystem.Alliance.BLUE;
    }

    // =====================================================================================================
    // Routines
    // =====================================================================================================

    /** Called when Play is pressed. */
    private Task buildRoutine() {
        RobotLog.dd("AutoMenu", "running %s", selectionText());
        switch (routine) {
            case FLOWER:           return flowerRoutine();
            case GARDEN_SIDE_ONLY: return gardenSideOnlyRoutine();
            default:               return gardenWithHiveRoutine();
        }
    }

    /** RedGardenAutoWithHive, step for step. */
    private Task gardenWithHiveRoutine() {
        tasks.setLauncherAtSpeedTolerance(HIVE_LAUNCHER_AT_SPEED_TOLERANCE);
        tasks.setPreShotDelayMs(HIVE_PRE_SHOT_DELAY_MS);
        return new SequentialTask(
                // 1. Preloads from the start pose. The camera is switched on (FAST) so that frames are coming in
                //    when the look after the volley starts.
                new InstantTask(() -> hive.setMode(Mode.FAST)),
                tasks.autoGetLaunchAllTask(FIRST_VOLLEY_GATE_OPEN_MS),
                new InstantTask(() -> hive.saveFrame("hive-start-spot")),

                // 1b. Look at the Hive from the start spot (HiveStartLook). Camera OFF afterwards.
                new InstantTask(startLook::begin),
                new WaitUntilTask(startLook::isDone),
                new InstantTask(() -> hive.setMode(Mode.OFF)),

                // 2 and 3. Hive tipped by the first volley: skip the Garden corner and go straight to the red wall
                //    flower. Otherwise the Garden corner and its volley first. Both end at the far shoot pose.
                new DeferredTask(() -> startLook.isTipped()
                        ? new SequentialTask(
                                new ParallelTask(
                                        new FollowPathTask(follower, RedGardenPaths.startToNearFlowerLineup()),
                                        tasks.autoGetPollenBarDownTask()),
                                nearFlowerThenFar())
                        : new SequentialTask(
                                gardenCornerVolley(),
                                gardenCornerToNearFlowerLineup(),
                                nearFlowerThenFar())),

                // 4. Shoot from the far shoot pose.
                tasks.autoGetLaunchAllTask(),

                // 5. Far flower, pickup only, then back out to PARK_SHOOT (inside the LOADING ZONE), pre-spinning.
                flowerDriveIn(RedGardenPaths.farShootToFarFlower(),
                        FAR_FLOWER_PICKUP_DEADLINE_MS, FAR_FLOWER_PICKUP_WAIT_MS),
                flowerBackOut(new ParallelTask(
                        new FollowPathTask(follower, RedGardenPaths.farFlowerToParkShoot()),
                        tasks.autoGetSpinUpLauncherTask(PARK_PRE_SPIN_VELOCITY)), FAR_FLOWER_INTAKE_AFTER_DRIVE_MS),

                // 6. Shoot the flower balls from the park spot.
                tasks.autoGetLaunchAllTask());
    }

    /** For a partner whose auto needs the far side: everything stays on the Garden side until the park (Dec 11
     *  version; not run on the robot yet).
     *   1. Preload volley from the start spot, then a look at the Hive (HiveStartLook, as Garden with Hive).
     *   2. Hive tipped by that volley: straight to the red wall flower. Not tipped: Garden corner pickup and volley
     *      first, then the red wall flower.
     *   3. Park in the bottom half of the LOADING ZONE (GARDEN_SIDE_PARK).
     *   4. From the park spot, look at the cell the turret is aimed at there, the far one (HiveUpLook, 1 s): up and
     *      still = shoot the flower balls into it; down, tipping or unreadable = no shot. No camera: shoot. */
    private Task gardenSideOnlyRoutine() {
        tasks.setLauncherAtSpeedTolerance(HIVE_LAUNCHER_AT_SPEED_TOLERANCE);
        tasks.setPreShotDelayMs(HIVE_PRE_SHOT_DELAY_MS);
        return new SequentialTask(
                // 1. The camera is switched on (FAST) so that frames are coming in when the look starts.
                new InstantTask(() -> hive.setMode(Mode.FAST)),
                tasks.autoGetLaunchAllTask(FIRST_VOLLEY_GATE_OPEN_MS),
                new InstantTask(() -> hive.saveFrame("hive-start-spot")),
                new InstantTask(startLook::begin),
                new WaitUntilTask(startLook::isDone),
                new InstantTask(() -> hive.setMode(Mode.OFF)),

                // 2. To the lineup spot in front of the red wall flower, by the Garden corner or straight there.
                new DeferredTask(() -> startLook.isTipped()
                        ? new ParallelTask(
                                new FollowPathTask(follower, RedGardenPaths.startToNearFlowerLineup()),
                                tasks.autoGetPollenBarDownTask())
                        : new SequentialTask(
                                gardenCornerVolley(),
                                gardenCornerToNearFlowerLineup())),
                flowerDriveIn(RedGardenPaths.lineupToNearFlowerHive(),
                        NEAR_FLOWER_PICKUP_DEADLINE_MS, FLOWER_PICKUP_BAR_DOWN_MS),

                // 3. Back out and drive to the park spot. The flywheel stays at rest (the camera cannot read the
                //    Hive's tags while it spins) and the camera is switched on for the look that follows.
                flowerBackOut(new SequentialTask(
                        new FollowPathTask(follower, RedGardenPaths.nearFlowerToLineupHive()),
                        new InstantTask(() -> hive.setMode(Mode.FAST)),
                        // Given up after the deadline, so a robot held up short of the spot still carries on.
                        new FollowPathTask(follower, RedGardenPaths.nearFlowerLineupToGardenSidePark())
                                .raceWith(new SleepTask(GARDEN_SIDE_PARK_DEADLINE_MS)))),

                // 4. The look, then the volley if the cell is up. The robot stays parked either way.
                tasks.autoGetWaitForTurretTask(),
                new InstantTask(upLook::begin),
                new WaitUntilTask(upLook::isDone),
                new InstantTask(() -> {
                    hive.saveFrame("hive-last-volley");
                    hive.setMode(Mode.OFF);
                }),
                new DeferredTask(() -> upLook.isUp() ? tasks.autoGetLaunchAllTask() : new InstantTask(() -> { })));
    }

    /** RedFlowerAutonomous, but instead of its fixed wait it waits for the Hive to tip toward the far side (Dec 10).
     *  After the start delay the camera watches the cell the turret is aimed at, one HiveUpLook after another, with
     *  the flywheel at rest. As soon as a look says "up and still" the routine runs: preload volley, far flower pickup,
     *  and the flower balls shot from the park spot in the top half (Dec 10: was shot at the flower). No such look by FLOWER_TIP_DEADLINE_SEC after Play: no shot at all; it stays
     *  where it is until FLOWER_NO_TIP_PARK_AT_SEC and then drives to the park. Only the first volley waits for the Hive; the volley from the park spot follows without a check. */
    private Task flowerRoutine() {
        tasks.setLauncherAtSpeedTolerance(DEFAULT_LAUNCHER_AT_SPEED_TOLERANCE);
        tasks.setPreShotDelayMs(DEFAULT_PRE_SHOT_DELAY_MS);
        return new SequentialTask(
                new InstantTask(() -> hive.setMode(Mode.FAST)),
                tasks.autoGetWaitForTurretTask(),
                new InstantTask(tipLook::begin),
                new WaitUntilTask(this::flowerTipWaitDone),
                new InstantTask(() -> {
                    hive.saveFrame("hive-flower-wait");
                    hive.setMode(Mode.OFF);
                }),
                new DeferredTask(() -> flowerTipSeen
                        ? flowerShootAndPark()
                        // No tip: stay at the start spot until FLOWER_NO_TIP_PARK_AT_SEC, then park.
                        : new SequentialTask(
                                new WaitUntilTask(() -> runTimer.seconds() >= FLOWER_NO_TIP_PARK_AT_SEC),
                                new FollowPathTask(follower, RedFlowerPaths.waitStartToFlowerPark()))));
    }

    /** Asked every loop while the Flower routine waits at its start spot: true once it knows whether to shoot
     *  (flowerTipSeen). The deadline is only checked when a look ends, so the last look is always finished. */
    private boolean flowerTipWaitDone() {
        if (!hive.isConnected()) {   // no camera: shoot at the deadline, by the clock, as Red Flower does
            if (runTimer.seconds() < FLOWER_TIP_DEADLINE_SEC) return false;
            return endFlowerTipWait(true, "no camera: shooting by the clock");
        }
        if (!tipLook.isDone()) return false;
        if (tipLook.isUp()) return endFlowerTipWait(true, "Hive tipped toward us: shooting");
        if (runTimer.seconds() >= FLOWER_TIP_DEADLINE_SEC) return endFlowerTipWait(false, "no tip seen: no shot, parking with 4 s left");
        tipLook.begin();   // not up yet: look again
        return false;
    }

    private boolean endFlowerTipWait(boolean shoot, String text) {
        flowerTipSeen = shoot;
        flowerTipText = String.format("%s (%.1f s after Play)", text, runTimer.seconds());
        RobotLog.dd("HiveAuto", "FLOWER %s", flowerTipText);
        return true;
    }

    /** The Flower routine once the Hive has tipped: preload volley, far flower pickup, then park and shoot. */
    private Task flowerShootAndPark() {
        return new SequentialTask(
                tasks.autoGetLaunchAllTask(),
                // Far flower, pickup only (Dec 10: no longer shot from the flower): drive in with the bar down and
                // the intake on, wait, then back out to PARK_SHOOT, the park-and-shoot spot in the top half of the
                // LOADING ZONE, pre-spinning the flywheel on the way. The same steps as Garden with Hive's far flower.
                flowerDriveIn(RedFlowerPaths.menuFlowerStartToFarFlower(),
                        FLOWER_ROUTINE_DRIVE_DEADLINE_MS, FAR_FLOWER_PICKUP_WAIT_MS),
                flowerBackOut(new ParallelTask(
                        new FollowPathTask(follower, RedFlowerPaths.farFlowerToParkShoot()),
                        tasks.autoGetSpinUpLauncherTask(PARK_PRE_SPIN_VELOCITY)), FAR_FLOWER_INTAKE_AFTER_DRIVE_MS),
                // Let the robot and the turret come to rest at the park spot (this pose only), then shoot the flower
                // balls from it; the robot stays there, parked. The flywheel keeps its pre-spin during the wait.
                new SleepTask(FLOWER_PARK_SHOOT_SETTLE_MS),
                tasks.autoGetLaunchAllTask());
    }

    // ---- Pieces shared by Garden with Hive and Garden Side Only (from RedGardenAutoWithHive) ----

    /** Garden corner pickup with the flywheel pre-spinning from the retract on, then the corner volley with the
     *  intake running. */
    private Task gardenCornerVolley() {
        return new SequentialTask(
                tasks.autoGetGardenIntakeTask(
                        RedGardenPaths.shootToGardenSquare(),
                        GARDEN_PICKUP_DEADLINE_MS, GARDEN_INTAKE_EXTENDED_MS, GARDEN_INTAKE_AFTER_RETRACT_MS,
                        tasks.autoGetSpinUpLauncherTask()),   // pre-spin at the shooting-table speed for the corner
                tasks.autoGetStartIntakeTask(),
                tasks.autoGetLaunchAllTask(CORNER_GATE_OPEN_MS),
                tasks.autoGetStopIntakeTask());
    }

    /** From the Garden corner to the red wall flower's lineup spot, the bar coming down on the way. */
    private Task gardenCornerToNearFlowerLineup() {
        return new ParallelTask(
                new FollowPathTask(follower, RedGardenPaths.gardenSquareToNearFlowerLineup()),
                tasks.autoGetPollenBarDownTask());
    }

    /** Red wall flower pickup from the lineup spot, then back out and on to the far shoot pose without stopping. */
    private Task nearFlowerThenFar() {
        return new SequentialTask(
                flowerDriveIn(RedGardenPaths.lineupToNearFlowerHive(),
                        NEAR_FLOWER_PICKUP_DEADLINE_MS, FLOWER_PICKUP_BAR_DOWN_MS),
                flowerBackOut(new SequentialTask(
                        new FollowPathTask(follower, RedGardenPaths.nearFlowerToLineupHive()),
                        new ParallelTask(
                                new FollowPathTask(follower, RedGardenPaths.nearFlowerLineupToFarShootClear()),
                                tasks.autoGetSpinUpLauncherTask(FAR_PRE_SPIN_VELOCITY)))));
    }

    /** The way into a flower: drive in with the bar down and the intake and belt on (given up after deadlineMs, so
     *  the routine carries on), then wait waitMs there. */
    private Task flowerDriveIn(Path driveIn, long deadlineMs, long waitMs) {
        return new SequentialTask(
                new ParallelTask(
                        new FollowPathTask(follower, driveIn).raceWith(new SleepTask(deadlineMs)),
                        tasks.autoGetStartIntakeTask(),
                        tasks.autoGetPollenBarDownTask(),
                        tasks.autoGetStartIntakeTransferTask()),
                new SleepTask(waitMs));
    }

    /** The way out of the red wall flower: flowerBackOut with FLOWER_INTAKE_AFTER_DRIVE_MS. */
    private Task flowerBackOut(Task drive) {
        return flowerBackOut(drive, FLOWER_INTAKE_AFTER_DRIVE_MS);
    }

    /** The way out of a flower: the drive given, and from its start the extender pulled in for FLOWER_PULL_IN_MS and
     *  the intake and belt kept on for intakeAfterMs, with the Pollen bar DOWN for that same time; the bar goes up at
     *  the moment the intake and belt are switched off (Dec 10; it used to go up as the back-out started).
     *  Shooting comes first: this ends when the DRIVE ends, never later. If the intake time is not over by then it is
     *  cut short there: bar up, intake and belt off, so the volley that follows does not wait for them. */
    private Task flowerBackOut(Task drive, long intakeAfterMs) {
        return new SequentialTask(
                new ParallelTask(drive, tasks.autoGetPullIntakeInTask(FLOWER_PULL_IN_MS))
                        .raceWith(new SequentialTask(
                                new SleepTask(intakeAfterMs),
                                tasks.autoGetPollenBarUpTask(),
                                tasks.autoGetStopIntakeTask(),
                                tasks.autoGetStopIntakeTransferTask(),
                                new WaitUntilTask(() -> false))),   // never ends the race: only the drive does
                // The same three again, for when the drive ended first (they do nothing the second time).
                tasks.autoGetPollenBarUpTask(),
                tasks.autoGetStopIntakeTask(),
                tasks.autoGetStopIntakeTransferTask());
    }

    // =====================================================================================================
    // Every loop
    // =====================================================================================================

    /** The cell the turret follows: the one on the robot's half of the field, of the chosen alliance. */
    private HiveSide aimedAt() {
        boolean audience = autoAimSubsystem.getTargetCell() == AutoAimSubsystem.CellSide.AUDIENCE;
        if (alliance == Alliance.RED) return audience ? HiveSide.RED_AUDIENCE : HiveSide.RED_SCORING;
        return audience ? HiveSide.BLUE_AUDIENCE : HiveSide.BLUE_SCORING;
    }

    /** Tells the Hive vision where the camera is aimed, then shows and logs what it reports. */
    private void updateHive() {
        // In the Follower's frame, which is also the frame of RedGardenPaths.
        double x = follower.pose().x(), y = follower.pose().y();
        boolean atSpot = Math.hypot(x - RedGardenPaths.START.x(), y - RedGardenPaths.START.y()) <= HIVE_LOOK_SPOT_RADIUS_IN
                || Math.hypot(x - RedGardenPaths.FAR.x(), y - RedGardenPaths.FAR.y()) <= HIVE_LOOK_SPOT_RADIUS_IN;
        HiveSide aimedAt = aimedAt();
        boolean looking = atSpot && turretSubsystem.isOnTarget();
        hive.setLookingAtHive(looking, aimedAt);

        String report = !hive.isConnected() ? "camera not configured: Garden with Hive takes the Hive as not tipped"
                : String.format("%s  up: %s  %s (%s)  ready: %s", hive.getMode(), hive.getTargetSide(), hive.getState(),
                        hive.getEvidence(), hive.isReadyToShoot() ? "YES" : "no");
        telemetry.addData("Hive", report);
        if (hive.isConnected()) telemetry.addData("Hive camera exposure", HiveVisionSubsystem.getCameraSettingText());
        if (!startLook.getResultText().isEmpty()) telemetry.addData("Hive check", startLook.getResultText());
        if (!upLook.getResultText().isEmpty()) telemetry.addData("Hive check", upLook.getResultText());
        if (!tipLook.getResultText().isEmpty()) telemetry.addData("Hive check", tipLook.getResultText());
        if (!flowerTipText.isEmpty()) telemetry.addData("Flower", flowerTipText);

        // Log (tag "HiveAuto"): a line whenever the answer changes, and a line for each new camera frame, at most one
        // every 0.4 s. t = seconds since INIT; "run" = after Start.
        boolean changed = !report.equals(lastHiveReport);
        boolean newFrame = hive.getFramesProcessed() != lastHiveFrames && hiveLogTimer.seconds() >= 0.4;
        if (changed || newFrame) {
            lastHiveReport = report;
            lastHiveFrames = hive.getFramesProcessed();
            hiveLogTimer.reset();
            RobotLog.dd("HiveAuto",
                    "t=%.2f %s | %s | frame %d: %s | seen %.1f s ago | pose (%.1f, %.1f) | aimed at %s, turret %s, %s",
                    hiveClock.seconds(), started ? "run" : "init", report, hive.getFramesProcessed(),
                    hive.getLastFrameText(), hive.getSecSinceSeen(), fieldX(x), fieldY(y), aimedAt,
                    turretSubsystem.isOnTarget() ? "on target" : "moving", looking ? "LOOKING (no tags = down)" : "not looking");
        }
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

    /** One line per loop in the robot log, so the aim can be checked after a run (grep TurretAim). Real field pose. */
    private void logTurretAim(String phase) {
        android.util.Log.d("TurretAim", String.format("%s %s t_ms=%d x=%.1f y=%.1f h=%.1f aim=%.1f target=%.1f angle=%.1f power=%.2f on_target=%d",
                phase, alliance, System.nanoTime() / 1_000_000L, fieldX(follower.pose().x()), fieldY(follower.pose().y()),
                Math.toDegrees(fieldHeading(follower.pose().heading())), autoAimSubsystem.getTurretTargetDeg(),
                turretSubsystem.getTargetDeg(), turretSubsystem.getAngleDeg(), turretSubsystem.getPower(),
                turretSubsystem.isOnTarget() ? 1 : 0));
    }

    @Override
    public void init_loop() {
        // ModularOpMode only refreshes the hubs' bulk data in loop(), not during INIT. Without this the turret encoder
        // reading stays frozen through INIT, so a turret that moves in INIT never sees itself arrive and keeps turning.
        for (com.qualcomm.hardware.lynx.LynxModule hub : hardwareMap.getAll(com.qualcomm.hardware.lynx.LynxModule.class)) {
            hub.clearBulkCache();
        }
        updateMenu();     // first, so the menu is at the top of the Driver Station screen
        updateTurret();   // before Start: aim from the start pose as soon as the turret has homed
        updateHive();
        super.init_loop();
        addTurretTelemetry();
        follower.update();
        logTurretAim("init");
    }

    @Override
    public void start() {
        started = true;
        runTimer.reset();
        follower.setPose(startPose());   // again, after the Pinpoint IMU recalibration
        super.start();                   // builds the routine from the menu's choice (the DeferredTask in preload)
    }

    @Override
    public void loop() {
        telemetry.addData("Auto Menu", selectionText());
        updateTurret();
        updateHive();
        super.loop();
        addTurretTelemetry();
        follower.update();
        logTurretAim("run");
        // The real field pose and the chosen alliance; TeleOp picks this up at INIT.
        PoseStorage.save(fieldX(follower.pose().x()), fieldY(follower.pose().y()),
                fieldHeading(follower.pose().heading()), alliance, PoseStorage.Source.AUTONOMOUS);
    }
}
