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
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.devices.FusedTurretAngleSource;
import org.firstinspires.ftc.teamcode.pedropathing.Constants;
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

// RED GARDEN WITH HIVE: Red Garden (RedGardenAutonomous) with the Hive camera added. Dec 9: copied again from Red
// Garden as it is now (the Dec 8 cycle and its timings); the first version was a copy of the Dec 6 program.
// The routine is Red Garden's, and the camera decides one thing, whether to shoot from the Garden corner:
//   1. preloads from the start (shoot) pose, no Hive check;
//   1b. (Dec 9, 23:40) a short look from the start spot right after that volley: if the Hive is seen tipping or
//      tipped, the Garden corner is skipped: red wall flower pickup, far shoot pose, and on from step 4;
//   2. otherwise (Hive not seen tipped, or no camera) Red Garden's corner routine, with no second look (the look at
//      the corner was taken out on Dec 9, 23:35): Garden pickup with the flywheel pre-spinning, corner volley;
//   3. red wall flower pickup, drive to the far shoot pose;
//   4. shoots at the far shoot pose, without a Hive check (a look there was tried on Dec 9 and taken out: the
//      flywheel is already spinning when the robot arrives, and the camera cannot read the tags while it spins);
//   5. farShootToFarFlower: into the far flower, picking up only (Dec 9: no shot from the flower, the turret cannot
//      reach the CELL from there);
//   6. farFlowerToParkShoot: backs out to PARK_SHOOT, which is inside the LOADING ZONE, and shoots from there.
// No @Photon: PhotonCore swaps in motors without their configured type, reversing every goBILDA 5202 (drive included).
@Autonomous(name = "Red Garden with Hive", group = "0Competition")
public class RedGardenAutoWithHive extends ModularOpMode {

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

    // ---- Hive camera (Dec 6) ----
    // The turret camera reports which side of our Hive is up. Checking starts only after the first volley: the camera
    // is OFF in INIT, for the first volley (which shoots without waiting) and for the drive into the corner.
    // Decision at the pickup corner (Dec 6, 22:25): the camera is OFF through the first volley and the drive into
    // the corner. On arriving it is switched to FAST, and the Garden-side (Red Audience) cell is watched during the
    // last HIVE_CONFIRM_MS of the pickup, while the intake finishes, so the look costs no extra time. The robot shoots
    // from the corner only if that cell's tags are in nearly every frame AND their tilt angle does not drift by more
    // than HIVE_STEADY_DEG over the look (averages of the first and last third of the readings). No tags, or a tilt that is changing (the Hive is tipping): it
    // drives to the far side, at once, without waiting out a tip.
    // The intake is still running during that look. If the look sees the tags but cannot call the cell still, it is
    // repeated once after the intake has stopped, so a reading shaken by the intake does not send the robot away.
    // SLOW mode is not used: its frames 0.5 s apart were too few to see a tip start, and it saved no loop time (21:24
    // run: 24 ms camera OFF during a volley, 29 ms SLOW during the pickup drive, 20 ms FAST standing still).
    // Why the tilt has to hold still: in the 21:24 run the first volley tipped the Hive. At the corner the tags were
    // still read and the tracker said "settled", from frames 0.4 s apart, while the tilt went 23.5 -> 24.0 -> 26.8 ->
    // 29.0 deg in 1.3 s: the slow start of a tip. The robot spun the wheel up for 2 s and shot into a cell that had
    // gone down.
    // The earlier rule "tags read in the last 8 s count as up" is gone: it came from the runs where the camera could
    // not read from the corner, which was a wrong turret home, fixed at 20:07.
    // The flywheel is at rest during the corner look: the camera cannot read the tags while it spins (Dec 9, 20:41).
    // After the decision the camera is OFF and the routine is Red Garden's (with the near flower only after a corner
    // volley). The later volleys are not checked against the Hive.
    private HiveVisionSubsystem hive;
    /** Length of the look that decides whether to shoot: the last part of the pickup (about 22 frames a second at the
     *  saved 2 ms exposure, so about 18 counted frames). A full second, because a tip starts slowly: the one of 21:24
     *  moved only about 0.5 deg in its first 0.4 s. */
    private static final long HIVE_CONFIRM_MS = 1000;
    /** The first part of the look is not counted: a frame taken before it started may still be on its way. */
    private static final double HIVE_CONFIRM_SKIP_SEC = 0.2;
    /** Holding still = over the look the tilt drifts no more than this (deg), measured as the average of the last third
     *  of the readings against the average of the first third. The tip of 21:24 drifted 5.5 deg in 1.3 s. */
    private static final double HIVE_STEADY_DEG = 1.0;
    /** A change this big (deg) between any two readings ends the look at once as "moving".
     *  It is not the test for holding still, because single readings jump: in the 21:58 run, with the Hive at rest
     *  and two tags in view, the tilt read 22.7, 24.1, 24.1, 22.9, 23.4, 23.2, and a 1.2 deg limit on the jump called
     *  that "moving" after 0.3 s. */
    private static final double HIVE_JUMP_DEG = 3.0;
    /** Fewest counted frames for an answer, and the share of them that must show the cell's tags. */
    private static final int HIVE_CONFIRM_MIN_FRAMES = 5;
    private static final double HIVE_CONFIRM_MIN_SHARE = 0.8;
    // "No tags = that side is down" is only believed while the turret is on target and the robot stands within this
    // many inches of START or FAR, or at the Garden pickup corner once the pickup path has ended.
    private static final double HIVE_LOOK_SPOT_RADIUS_IN = 4.0;
    private boolean lookFromHere = false;       // at the pickup corner, path ended
    // The FAST look in progress (see startConfirm / updateConfirm).
    private boolean confirmActive = false;
    private boolean confirmedUp = false;
    private boolean confirmDoubtful = false;    // the look saw the cell's tags but could not call it still
    private String confirmText = "";
    private HiveSide confirmSide;
    private final ElapsedTime confirmTimer = new ElapsedTime();
    private int confirmLastFrame, confirmFrames, confirmHits;
    private double confirmMinPitch, confirmMaxPitch;
    // One reading more than HIVE_JUMP_DEG away from the one before is set aside (Dec 9, 20:41: a single frame read
    // -45.5 deg between readings of 22-23). Only when the next reading is also away from the last good one does the
    // look end as "moving".
    private double confirmOddPitch = Double.NaN;
    private double confirmWindowSec = HIVE_CONFIRM_MS / 1000.0;   // length of the look in progress
    private boolean confirmJumped = false;
    private final java.util.List<Double> confirmPitches = new java.util.ArrayList<>();
    private String lastHiveReport = "";
    private int lastHiveFrames = -1;
    private boolean started = false;
    private String hiveCheckResults = "";      // the check results, shown on the Driver Station
    private final ElapsedTime hiveClock = new ElapsedTime();
    private final ElapsedTime hiveLogTimer = new ElapsedTime();

    // ---- Red Garden's own settings, copied Dec 9. Keep them the same as in RedGardenAutonomous. ----
    // Deadlines. A pickup run-in that has not finished after this long (robot stuck against a ball or the Flower) is
    // dropped and the program carries on with the rest of that pickup.
    public static final long GARDEN_PICKUP_DEADLINE_MS = 3500;       // shootToGarden: 35 in, 187 deg turn
    // lineupToNearFlower: the drive in never ends by itself, so this is the stay at the red wall flower. 1500, as in
    // Red Garden (1000 was tried on Dec 9 and went back with the rest of the flower pickup).
    public static final long NEAR_FLOWER_PICKUP_DEADLINE_MS = 1500;
    public static final long FAR_FLOWER_PICKUP_DEADLINE_MS = 3500;   // farShootToFarFlower: 36 in, 180 deg turn

    // Garden corner: the intake stays extended this long after the robot arrives, then is pulled in at once.
    public static final long GARDEN_INTAKE_EXTENDED_MS = 500;
    // Intake and belt keep running this long after the intake is pulled back in at the corner, as in Red Garden; the
    // flywheel spins up during it. (It was 1000 while the Hive look ran here; that look was taken out at 23:35.)
    private static final long GARDEN_INTAKE_AFTER_RETRACT_MS = 750;
    // First volley: how long the gate stays open. 1000, the usual volley. Dec 9: 600 was tried for two runs (22:43,
    // 22:46) and the fourth preload was left behind in both. The wheel log shows why: the balls reach the wheel about
    // 0.3 s after the gate opens and take until about 0.65 s to get through (21:10 run: gate at about 2.36 s, wheel
    // dip 2.62-2.99 s), so a 600 ms gate shut on the last ball. Do not go below about 900.
    private static final long FIRST_VOLLEY_GATE_OPEN_MS = 1000;
    // Corner volley: how long the gate stays open, with the intake running. Dec 9: 1200 here (Red Garden uses 2000).
    // In the 21:10 run the last Garden ball was through the wheel 0.7 s after the gate opened. On Dec 6 a ball was
    // left behind at 2000, so watch for one.
    private static final long CORNER_GATE_OPEN_MS = 1200;

    public static final long FLOWER_PICKUP_BAR_DOWN_MS = 0;          // near flower: wait in the flower
    // Both flowers, the back-out (Dec 9, 23:10): the bar goes up as the back-out starts, the extender is pulled in to
    // INIT (furthest in, what gp1 RT does in Whole Bot Test) for the first FLOWER_PULL_IN_MS, and the intake and the
    // belt keep running for FLOWER_INTAKE_AFTER_DRIVE_MS, all while the robot drives; it does not wait for them.
    // Red Garden: bar up after 0.5 s, intake 0.5 s, no pull-in. The way in is Red Garden's.
    private static final long FLOWER_PULL_IN_MS = 500;
    private static final long FLOWER_INTAKE_AFTER_DRIVE_MS = 1500;
    // Far flower (Dec 9, this program only): wait in the flower with the bar down, before backing out to PARK_SHOOT.
    // Kept short: when the robot comes by way of the near flower the last volley starts at about 27 s.
    public static final long FAR_FLOWER_PICKUP_WAIT_MS = 500;

    // Flywheel pre-spin on the two long drives. Dec 9: just under the shot speed at the end of each drive (Red
    // Garden pre-spins at 1100). In the 21:10 run the wheel arrived at 1100 and took 0.5 s more to reach 1326 at the
    // far shoot pose and 0.7 s to reach 1344 at the park-and-shoot spot. If the shot map changes, change these too.
    private static final double FAR_PRE_SPIN_VELOCITY = 1320;    // drive to the far shoot pose (shot speed 1326)
    private static final double PARK_PRE_SPIN_VELOCITY = 1335;   // back-out to PARK_SHOOT (shot speed 1344)
    // Every shot waits for the wheel to reach its full target velocity, then 0.5 s more, before the gate opens.
    private static final double LAUNCHER_AT_SPEED_TOLERANCE = 0;
    // Dec 9: 200 here (Red Garden uses 500). In the 21:10 run the wheel sat steady at its target through the wait.
    private static final long PRE_SHOT_DELAY_MS = 200;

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

        hive = new HiveVisionSubsystem(hardwareMap, alliance() == Alliance.BLUE
                ? HiveVisionSubsystem.Alliance.BLUE : HiveVisionSubsystem.Alliance.RED);
        hive.setMode(Mode.OFF);    // no Hive checking until the first volley is done
        registerSubsystem(hive);

        taskMaster.addTask(
            new SequentialTask(

                // 1. Preloads, from the start (shoot) pose: no Hive check. The camera is switched on (FAST) so that
                //    frames are coming in when the look after the volley starts.
                new InstantTask(() -> hive.setMode(Mode.FAST)),
                tasks.autoGetLaunchAllTask(FIRST_VOLLEY_GATE_OPEN_MS),
                new InstantTask(() -> hive.saveFrame("hive-start-spot")),   // picture from the start spot, to look at after the run

                // 1b. Look at the Hive from the start spot (Dec 9, 23:40): see beginStartLook(). Camera OFF afterwards.
                new InstantTask(this::beginStartLook),
                new WaitUntilTask(this::startLookDone),
                new InstantTask(() -> hive.setMode(Mode.OFF)),

                // 2 and 3. Hive tipped by the first volley: skip the Garden corner, go straight to the red wall
                //    flower (bar coming down on the way), pick up, and on to the far shoot pose. Otherwise the
                //    Garden corner and its volley first (gardenRoute()). Both end at the far shoot pose.
                new DeferredTask(() -> startTipped
                        ? new SequentialTask(
                                new ParallelTask(
                                        new FollowPathTask(follower, RedGardenPaths.startToNearFlowerLineup()),
                                        tasks.autoGetPollenBarDownTask()),
                                nearFlowerThenFar())
                        : gardenRoute()),

                // 4. Shoot from the far shoot pose. No Hive check.
                tasks.autoGetLaunchAllTask(),

                // 5. Far flower, pickup only (Dec 9): drive in with the bar down and the intake on, wait, then back out
                //    to PARK_SHOOT (see flowerBackOut), pre-spinning the flywheel on the way.
                //    PARK_SHOOT is inside the LOADING ZONE, so the robot is parked from here on.
                flowerDriveIn(RedGardenPaths.farShootToFarFlower(),
                        FAR_FLOWER_PICKUP_DEADLINE_MS, FAR_FLOWER_PICKUP_WAIT_MS),
                flowerBackOut(new ParallelTask(
                        new FollowPathTask(follower, RedGardenPaths.farFlowerToParkShoot()),
                        tasks.autoGetSpinUpLauncherTask(PARK_PRE_SPIN_VELOCITY))),

                // 6. Shoot the flower balls from the park spot. No Hive check on this volley.
                tasks.autoGetLaunchAllTask()
            )
        );
    }

    /** Steps 2 and 3 when the Hive was not seen tipped from the start spot (Dec 9, 23:35): Red Garden's own corner
     *  routine, with no second Hive look. Garden pickup with the flywheel pre-spinning from the retract on, corner
     *  volley with the intake running, then the red wall flower and on to the far shoot pose. */
    private Task gardenRoute() {
        return new SequentialTask(
                tasks.autoGetGardenIntakeTask(
                        RedGardenPaths.shootToGardenSquare(),
                        GARDEN_PICKUP_DEADLINE_MS, GARDEN_INTAKE_EXTENDED_MS, GARDEN_INTAKE_AFTER_RETRACT_MS,
                        tasks.autoGetSpinUpLauncherTask()),   // pre-spin at the shooting-table speed for the corner
                tasks.autoGetStartIntakeTask(),
                tasks.autoGetLaunchAllTask(CORNER_GATE_OPEN_MS),
                tasks.autoGetStopIntakeTask(),
                new ParallelTask(
                        new FollowPathTask(follower, RedGardenPaths.gardenSquareToNearFlowerLineup()),
                        tasks.autoGetPollenBarDownTask()),
                nearFlowerThenFar());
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

    // ---- Look from the start spot, after the first volley (Dec 9; rewritten 23:50) ----
    // The camera watches the Garden-side cell for START_LOOK_MS after the volley ends and the robot leaves early, for
    // the red wall flower, as soon as it sees the Hive tip:
    //   - the tilt has moved more than START_TILT_CHANGE_DEG from where it was at the start of the look, in two
    //     readings in a row (the start value is the median of the readings in the first START_BASELINE_SEC); or
    //   - the cell's tags have been out of sight for START_TAGS_LOST_SEC with the flywheel below START_LOOK_WHEEL_MAX
    //     (the camera loses the tags while the wheel is fast; after a volley it is below 900 in about 0.8 s).
    // If neither happens by the end of the look the Hive counts as not tipped and the robot goes to the Garden.
    // Why this long: the first version looked for 0.8 s and missed the tip of the 23:36 run. The preloads go through
    // the wheel until about 0.7 s before the volley ends and fly for about 1 s, so they had only just landed when
    // that look ended (tilt 17.6, then 18.9 deg, in its last two frames, after 15.3-17.2 before the volley).
    // On Dec 6 a tip was still creeping, 5.5 deg in 1.3 s, when the robot reached the corner at about 6 s.
    // With no camera there is no wait.
    private static final long START_LOOK_MS = 3000;   // Dec 10: 3 s (was 2 s), to catch a slow tip
    private static final double START_BASELINE_SEC = 0.5;
    private static final double START_TILT_CHANGE_DEG = 3.0;
    // A "creep" test (average tilt of the last 0.5 s against the first 0.5 s, limit 0.8 deg) was tried at 23:55 and
    // taken out: it called a tip on a run where the Hive stayed up. The creep is still worked out and logged.
    private final java.util.List<double[]> startReadings = new java.util.ArrayList<>();   // {seconds, tilt}
    private static final double START_TAGS_LOST_SEC = 0.6;
    private static final double START_LOOK_WHEEL_MAX = 900;
    private final ElapsedTime startLookTimer = new ElapsedTime();
    private final java.util.List<Double> startBaseReadings = new java.util.ArrayList<>();
    private double startBaseline = Double.NaN;
    private int startAwayCount = 0, startGoodFrames = 0, startLastFrame = -1;
    private double startLastSeenSec = 0, startMaxChange = 0;
    private boolean startTipped = false;

    private void beginStartLook() {
        startLookTimer.reset();
        startBaseReadings.clear();
        startReadings.clear();
        startBaseline = Double.NaN;
        startAwayCount = 0;
        startGoodFrames = 0;
        startLastFrame = hive.getFramesProcessed();
        startLastSeenSec = 0;
        startMaxChange = 0;
        startTipped = false;
    }

    /** Asked every loop after the first volley: true once the start-spot look has its answer (in startTipped). */
    private boolean startLookDone() {
        if (!hive.isConnected()) {
            endStartLook(false, "no camera: taken as not tipped");
            return true;
        }
        double t = startLookTimer.seconds();
        boolean wheelSlow = launcherSubsystem.getPollenCurrentVelocity() < START_LOOK_WHEEL_MAX;
        if (!wheelSlow) startLastSeenSec = t;   // while the wheel is fast, missing tags mean nothing
        if (hive.getFramesProcessed() != startLastFrame) {   // at most one camera frame a loop
            startLastFrame = hive.getFramesProcessed();
            double pitch = hive.getLastPitchDeg();
            if (hive.getLastSeenSide() == startLookSide() && !Double.isNaN(pitch)) {
                startGoodFrames++;
                startLastSeenSec = t;
                startReadings.add(new double[] {t, pitch});
                if (Double.isNaN(startBaseline)) {
                    startBaseReadings.add(pitch);
                    if (t >= START_BASELINE_SEC && startBaseReadings.size() >= 3) {
                        java.util.List<Double> sorted = new java.util.ArrayList<>(startBaseReadings);
                        java.util.Collections.sort(sorted);
                        startBaseline = sorted.get(sorted.size() / 2);
                    }
                } else {
                    double change = Math.abs(pitch - startBaseline);
                    startMaxChange = Math.max(startMaxChange, change);
                    startAwayCount = change > START_TILT_CHANGE_DEG ? startAwayCount + 1 : 0;
                }
                RobotLog.dd("HiveAuto", "start look t=%.2f tilt %.1f (%d tags) start value %.1f wheel %.0f",
                        t, pitch, hive.getLastTagCount(), startBaseline, launcherSubsystem.getPollenCurrentVelocity());
            }
        }
        if (startAwayCount >= 2) {
            endStartLook(true, String.format("TIPPING after %.1f s (tilt %.1f deg from its start value %.1f)",
                    t, startMaxChange, startBaseline));
            return true;
        }
        double creep = startCreep(t);   // logged only: as a tip test it was wrong (see START_TILT_CREEP_DEG)
        if (wheelSlow && t - startLastSeenSec >= START_TAGS_LOST_SEC) {
            endStartLook(true, String.format("TIPPED after %.1f s (no tags for %.1f s, %d readings before)",
                    t, t - startLastSeenSec, startGoodFrames));
            return true;
        }
        if (t * 1000 >= START_LOOK_MS) {
            endStartLook(false, String.format("not tipped (%d readings in %.1f s, tilt moved at most %.1f deg, creep %+.1f deg)",
                    startGoodFrames, t, startMaxChange, creep));
            return true;
        }
        return false;
    }

    /** Average tilt of the last START_BASELINE_SEC minus the average of the first START_BASELINE_SEC of the look; 0
     *  until the two stretches no longer overlap and each has at least 3 readings. */
    private double startCreep(double now) {
        if (now < 2 * START_BASELINE_SEC) return 0;
        double first = 0, last = 0;
        int nFirst = 0, nLast = 0;
        for (double[] r : startReadings) {
            if (r[0] <= START_BASELINE_SEC) { first += r[1]; nFirst++; }
            if (r[0] > now - START_BASELINE_SEC) { last += r[1]; nLast++; }
        }
        return nFirst >= 3 && nLast >= 3 ? last / nLast - first / nFirst : 0;
    }

    private void endStartLook(boolean tipped, String text) {
        startTipped = tipped;
        hiveCheckResults += (hiveCheckResults.isEmpty() ? "" : "  |  ") + "start spot: " + text;
        RobotLog.dd("HiveAuto", "CHECK start spot: %s -> %s", text, tipped ? "red wall flower" : "Garden corner");
    }

    /** The way into a flower, as in tasks.autoGetFlowerIntakeTask(): drive in with the bar down and the intake and
     *  belt on (given up after deadlineMs, so the routine carries on), then wait waitMs there. */
    private Task flowerDriveIn(Path driveIn, long deadlineMs, long waitMs) {
        return new SequentialTask(
                new ParallelTask(
                        new FollowPathTask(follower, driveIn).raceWith(new SleepTask(deadlineMs)),
                        tasks.autoGetStartIntakeTask(),
                        tasks.autoGetPollenBarDownTask(),
                        tasks.autoGetStartIntakeTransferTask()),
                new SleepTask(waitMs));
    }

    /** The way out of a flower: the drive given, and from its start the bar up, the extender pulled in for
     *  FLOWER_PULL_IN_MS, and the intake and belt on for FLOWER_INTAKE_AFTER_DRIVE_MS. Ends when the drive ends
     *  (the drives here are all longer than the intake time). */
    private Task flowerBackOut(Task drive) {
        return new ParallelTask(
                drive,
                tasks.autoGetPollenBarUpTask(),
                tasks.autoGetPullIntakeInTask(FLOWER_PULL_IN_MS),
                new SequentialTask(
                        new SleepTask(FLOWER_INTAKE_AFTER_DRIVE_MS),
                        tasks.autoGetStopIntakeTask(),
                        tasks.autoGetStopIntakeTransferTask()));
    }

    /** Starts watching the cell the turret is aimed at, for HIVE_CONFIRM_MS. With no camera it ends at once with "up"
     *  (Dec 9: without a camera the robot shoots from the corner, the same routine as Red Garden). */
    private void startConfirm() {
        startConfirm(HIVE_CONFIRM_MS / 1000.0);
    }

    /** The same look with its own length (the look from the start spot is shorter). */
    private void startConfirm(double windowSec) {
        confirmWindowSec = windowSec;
        confirmSide = aimedAt();
        confirmedUp = false;
        confirmDoubtful = false;
        if (!hive.isConnected()) {
            confirmActive = false;
            confirmedUp = true;
            confirmText = "no camera: taken as up";
            return;
        }
        confirmActive = true;   // the caller has switched the camera to FAST
        confirmTimer.reset();
        confirmLastFrame = hive.getFramesProcessed();
        confirmFrames = 0;
        confirmHits = 0;
        confirmMinPitch = Double.POSITIVE_INFINITY;
        confirmMaxPitch = Double.NEGATIVE_INFINITY;
        confirmPitches.clear();
        confirmOddPitch = Double.NaN;
        confirmJumped = false;
    }

    /** Counts the frames of the look and ends it: as soon as the answer is clear, or after HIVE_CONFIRM_MS. */
    private void updateConfirm() {
        if (!confirmActive) return;
        double t = confirmTimer.seconds();
        if (t >= HIVE_CONFIRM_SKIP_SEC && hive.getFramesProcessed() != confirmLastFrame) {   // at most one frame a loop
            confirmFrames++;
            if (hive.getLastSeenSide() == confirmSide && !Double.isNaN(hive.getLastPitchDeg())) {
                confirmHits++;
                double pitch = hive.getLastPitchDeg();
                boolean farFromLast = !confirmPitches.isEmpty()
                        && Math.abs(pitch - confirmPitches.get(confirmPitches.size() - 1)) > HIVE_JUMP_DEG;
                if (farFromLast && Double.isNaN(confirmOddPitch)) {
                    confirmOddPitch = pitch;          // one odd reading: set aside, wait for the next
                } else if (farFromLast) {
                    confirmJumped = true;             // two in a row away from the last good one: it is moving
                    confirmMaxPitch = Math.max(confirmMaxPitch, pitch);
                    confirmMinPitch = Math.min(confirmMinPitch, pitch);
                } else {
                    confirmOddPitch = Double.NaN;
                    confirmMinPitch = Math.min(confirmMinPitch, pitch);
                    confirmMaxPitch = Math.max(confirmMaxPitch, pitch);
                    confirmPitches.add(pitch);
                }
            }
        }
        confirmLastFrame = hive.getFramesProcessed();
        double swing = confirmHits > 0 ? confirmMaxPitch - confirmMinPitch : 0;
        double drift = confirmDrift();

        if (confirmJumped || swing > HIVE_JUMP_DEG) {                                           // tipping fast: no need to watch any longer
            finishConfirm(false, String.format("MOVING (tilt changed %.1f deg in %.1f s)", swing, t));
        } else if (t >= 0.5 && confirmFrames >= HIVE_CONFIRM_MIN_FRAMES && confirmHits == 0) {
            finishConfirm(false, String.format("not up (no tags in %d frames)", confirmFrames));
        } else if (t >= confirmWindowSec) {
            if (confirmFrames < HIVE_CONFIRM_MIN_FRAMES) {
                finishConfirm(false, String.format("unknown (only %d camera frames in %.1f s)", confirmFrames, t));
            } else if (confirmHits < HIVE_CONFIRM_MIN_SHARE * confirmFrames) {
                finishConfirm(false, String.format("not sure (tags in %d of %d frames)", confirmHits, confirmFrames));
            } else if (Math.abs(drift) > HIVE_STEADY_DEG) {
                finishConfirm(false, String.format("MOVING (tilt drifted %+.1f deg in %.1f s)", drift, t));
            } else {
                finishConfirm(true, String.format("UP and still (tags in %d of %d frames, tilt drift %+.1f deg, jitter %.1f deg)",
                        confirmHits, confirmFrames, drift, swing));
            }
        }
    }

    /** How far the tilt has moved over the look: the average of the last third of the readings minus the average of
     *  the first third. Averaging takes out the frame-to-frame jitter, so only a real, steady change is left. */
    private double confirmDrift() {
        int n = confirmPitches.size();
        if (n < 3) return 0;
        int third = Math.max(1, n / 3);
        double first = 0, last = 0;
        for (int i = 0; i < third; i++) {
            first += confirmPitches.get(i);
            last += confirmPitches.get(n - 1 - i);
        }
        return (last - first) / third;
    }

    private void finishConfirm(boolean up, String text) {
        confirmActive = false;
        confirmedUp = up;
        confirmDoubtful = !up && confirmHits > 0;
        confirmText = text;
    }

    /** Writes the result of the last FAST look to the log and keeps it on the Driver Station. */
    private void recordHiveCheck(String when) {
        String answer = confirmSide + " cell " + confirmText;
        hiveCheckResults += (hiveCheckResults.isEmpty() ? "" : "  |  ") + when + ": " + answer;
        RobotLog.dd("HiveAuto", "CHECK %s: %s", when, answer);
    }

    /** The cell the turret follows: the one on the robot's half of the field. */
    private HiveSide aimedAt() {
        boolean audience = autoAimSubsystem.getTargetCell() == AutoAimSubsystem.CellSide.AUDIENCE;
        if (alliance() == Alliance.RED) return audience ? HiveSide.RED_AUDIENCE : HiveSide.RED_SCORING;
        return audience ? HiveSide.BLUE_AUDIENCE : HiveSide.BLUE_SCORING;
    }

    /** The cell watched from the start spot. Red starts on the audience side; Blue, turned 180 deg, starts on the
     *  far side, so its near cell is the far one (as in Auto Menu). */
    private HiveSide startLookSide() {
        return alliance() == Alliance.RED ? HiveSide.RED_AUDIENCE : HiveSide.BLUE_SCORING;
    }

    /** Tells the Hive vision where the camera is aimed, then shows and logs what it reports. */
    private void updateHive() {
        double x = follower.pose().x(), y = follower.pose().y();
        boolean atSpot = Math.hypot(x - RedGardenPaths.START.x(), y - RedGardenPaths.START.y()) <= HIVE_LOOK_SPOT_RADIUS_IN
                || Math.hypot(x - RedGardenPaths.FAR.x(), y - RedGardenPaths.FAR.y()) <= HIVE_LOOK_SPOT_RADIUS_IN;
        HiveSide aimedAt = aimedAt();
        boolean looking = (atSpot || lookFromHere) && turretSubsystem.isOnTarget();
        hive.setLookingAtHive(looking, aimedAt);
        updateConfirm();

        String report = !hive.isConnected() ? "camera not configured: shoots from the corner, as Red Garden"
                : String.format("%s  up: %s  %s (%s)  ready: %s", hive.getMode(), hive.getTargetSide(), hive.getState(),
                        hive.getEvidence(), hive.isReadyToShoot() ? "YES" : "no");
        telemetry.addData("Hive", report);
        if (hive.isConnected()) telemetry.addData("Hive camera exposure", HiveVisionSubsystem.getCameraSettingText());
        if (confirmActive) telemetry.addLine("Hive: look in progress");
        if (!hiveCheckResults.isEmpty()) telemetry.addData("Hive checks", hiveCheckResults);

        // Log (tag "HiveAuto"): a line whenever the answer changes, and a line for each new camera frame, at most one
        // every 0.4 s (FAST gives many frames a second). t = seconds since INIT; "run" = after Start.
        boolean changed = !report.equals(lastHiveReport);
        boolean newFrame = hive.getFramesProcessed() != lastHiveFrames && hiveLogTimer.seconds() >= 0.4;
        if (changed || newFrame) {
            lastHiveReport = report;
            lastHiveFrames = hive.getFramesProcessed();
            hiveLogTimer.reset();
            RobotLog.dd("HiveAuto",
                    "t=%.2f %s | %s | frame %d: %s | seen %.1f s ago | pose (%.1f, %.1f) | aimed at %s, turret %s, %s",
                    hiveClock.seconds(), started ? "run" : "init", report, hive.getFramesProcessed(),
                    hive.getLastFrameText(), hive.getSecSinceSeen(), poseSource.getX(), poseSource.getY(), aimedAt,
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
        updateHive();
        super.init_loop();
        addTurretTelemetry();
        follower.update();
        // logTurretAim("init");   // Dec 11: per-loop log off for loop speed; uncomment to bring it back
    }

    @Override
    public void start() {
        started = true;
        follower.setPose(RedGardenPaths.START);
        super.start();
    }

    @Override
    public void loop() {
        updateTurret();
        updateHive();
        super.loop();
        addTurretTelemetry();
        follower.update();
        // logTurretAim("run");   // Dec 11: per-loop log off for loop speed; uncomment to bring it back
        // TeleOp picks this up at INIT: the true field pose and the alliance.
        PoseStorage.save(poseSource.getX(), poseSource.getY(), poseSource.getHeading(), alliance(),
                PoseStorage.Source.AUTONOMOUS);
    }
}
