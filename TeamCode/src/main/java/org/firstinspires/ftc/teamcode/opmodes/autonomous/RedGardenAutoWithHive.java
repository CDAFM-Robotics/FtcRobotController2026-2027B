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

// RED GARDEN WITH HIVE (Dec 6): a copy of RedGardenAutonomous as of Dec 6 (commit c2461e4) with the Hive camera added.
// "Red Garden" itself is unchanged and has no Hive code. What this one does:
//   1. first volley from the start spot, camera OFF, no Hive check;
//   2. Garden pickup; the camera comes on (FAST) when the robot reaches the pickup corner;
//   3. during the last second of the pickup it watches the Garden-side (Red Audience)
//      cell: seen up AND holding still -> shoot the Garden balls into it from the corner; anything else -> drive to
//      the far side;
//   4. then to the far Flower: after a corner volley straight there in one curve; otherwise by way of the far
//      shooting spot, shooting the Garden balls there as Red Garden does. Pick up and shoot at the Flower, park.
// Everything else is as in Red Garden; the rest of this comment is Red Garden's own.
//
// Red Garden cycle auto (Dec 1: replaces the shoot-the-preload-then-park program). Starts one tile from the Garden corner
// facing the red wall, then: drive into the wall and sweep the ball out of the corner, cross to the far side, cycle the
// far flower, cross back, cycle the near flower, park. The intake extends and runs on each leg into a flower and stops
// once the robot is back. This program does not shoot.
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

    // ---- Hive camera (Dec 6) ----
    // The turret camera reports which side of our Hive is up. Checking starts only after the first volley: the camera
    // is OFF in INIT, for the first volley (which shoots without waiting) and for the drive into the corner.
    // Decision at the pickup corner (Dec 6, 22:25): the camera is OFF through the first volley and the drive into
    // the corner. On arriving it is switched to FAST, and the Garden-side (Red Audience) cell is watched during the
    // last HIVE_CONFIRM_MS of the pickup, while the intake finishes, so the look costs no extra time. The robot shoots
    // from the corner only if that cell's tags are in nearly every frame AND their tilt angle does not drift by more
    // than HIVE_STEADY_DEG over the look (averages of the first and last third of the readings). No tags, or a tilt that is changing (the Hive is tipping), or no camera: it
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
    // A shot spins the flywheel and the transfer up together, as on the far side; the wheel starts from rest, so the
    // shot comes about 2 s after the decision.
    // After the decision the camera is OFF and the routine is Red Garden's: the far-side volley (only if the Garden
    // balls were not shot from the corner), the far Flower pickup and volley, and the park. Those volleys are not
    // checked against the Hive.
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
    private final java.util.List<Double> confirmPitches = new java.util.ArrayList<>();
    private String lastHiveReport = "";
    private int lastHiveFrames = -1;
    private boolean started = false;
    private String hiveCheckResults = "";      // the check results, shown on the Driver Station
    private final ElapsedTime hiveClock = new ElapsedTime();
    private final ElapsedTime hiveLogTimer = new ElapsedTime();

    // Deadlines. A pickup run-in that has not finished after this long (robot stuck against a ball or the Flower) is
    // dropped and the program carries on with the rest of that pickup and its return path.

    public static final long GARDEN_PICKUP_DEADLINE_MS = 3500;       // about 35 in of curve at normal speed
    public static final long FAR_FLOWER_PICKUP_DEADLINE_MS = 2000;   // 12 in
    public static final long NEAR_FLOWER_PICKUP_DEADLINE_MS = 3500;  // 43 in


    public static final long GARDEN_INTAKE_EXTENDED_MS = 500;

    public static final long FLOWER_PICKUP_BAR_DOWN_MS = 1000;
    // Shooting from the flower: how long the gate stays open while the intake keeps feeding from the flower.
    public static final long FLOWER_SHOOT_GATE_OPEN_MS = 2000;

    // Red Garden with Hive only: 2500 (Red Garden uses 1500). The intake and the transfer belt keep running this long
    // after the intake is pulled back in at the pickup corner. Dec 6, 21:58: with 1500 the second Garden ball had only
    // just entered the transfer when they stopped, and it was left behind in the volley.
    private static final long GARDEN_INTAKE_AFTER_RETRACT_MS = 2500;
    // Corner volley (Red Garden with Hive only): how long the gate stays open, so that every Garden ball goes. The
    // usual volley opens it for 1 s; on Dec 6 (21:24) that left a Garden ball in the transfer, because the balls
    // from the corner are not packed against the gate the way the four preloaded ones are. 2 s is what the shot from
    // the far Flower uses.
    // 3 s, with the intake running. History, all Dec 6: 2 s left one Pollen behind
    // (21:58, intake off); 3 s was set at 22:00; back to 2 s at 22:35 to save time for the park, with the intake now
    // running; that still left one behind (22:45), so 3 s again.
    private static final long CORNER_GATE_OPEN_MS = 3000;
    // Corner volley only: the transfer belt's feed setting. 0.65, the same as TransferSubsystem.launchFeedPower and
    // every other volley (1560 ticks/s with the gate open). It was 0.70 for one deploy on Dec 6 (22:46) and put back.
    private static final double CORNER_FEED_POWER = 0.65;
    private double normalFeedPower = TransferSubsystem.launchFeedPower;   // put back after the corner volley and at Stop
    // Corner volley only: added to the shot-map speed (ticks/s). Dec 6, 21:58: the map gave 1391 at the pickup corner
    // and the shot went too high, so 40 lower (about 1350); still too high at 22:15, so 60 lower (about 1330); 70
    // lower at 23:15, about 1320. Every other volley uses the map speed as it is (the first volley has its own).
    private static final double CORNER_SPEED_ADJUST = -70;
    // First volley, from the start spot: added to the shot-map speed (ticks/s). Dec 6: 10 lower at 22:25, 20 lower at
    // 23:10; the map gave 1316 there in the 21:58 run, so about 1296.
    private static final double FIRST_VOLLEY_SPEED_ADJUST = -20;
    private double speedAdjust = 0;
    private static final long FLOWER_INTAKE_AFTER_DRIVE_MS = 1500;

    @Override
    protected void preload() {
        normalFeedPower = TransferSubsystem.launchFeedPower;
        follower = Constants.createFollower(hardwareMap);
        follower.setPose(RedGardenPaths.START);   // re-applied in start() after the Pinpoint IMU recalibration

        intakeSubsystem = new IntakeSubsystem(hardwareMap, telemetry, "intakeMotor", "leftExtenderServo", "rightExtenderServo", "wedgeServo");
        transferSubsystem = new TransferSubsystem(hardwareMap, "transferMotor", "pollenGateServo");
        launcherSubsystem = new LauncherSubsystem(hardwareMap, telemetry, "pollenLauncherMotor");

        // Flywheel speed from the shooting table (AutoAimSubsystem's shot map) at the robot's current position, as is,
        // no boost. (Dec 5: was the launcher's fixed default, 1460.) autoAimSubsystem is created further down; the
        // lambda only reads it once the OpMode is running.
        tasks = new Tasks(follower, intakeSubsystem, transferSubsystem, launcherSubsystem, bindingManager,
                () -> autoAimSubsystem.getPollenBaseVelocity() + speedAdjust);   // speedAdjust: set for the first volley and the corner volley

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

        hive = new HiveVisionSubsystem(hardwareMap, HiveVisionSubsystem.Alliance.RED);
        hive.setMode(Mode.OFF);    // no Hive checking until the first volley is done
        registerSubsystem(hive);

        taskMaster.addTask(
            new SequentialTask(

                new InstantTask(() -> speedAdjust = FIRST_VOLLEY_SPEED_ADJUST),   // first volley: lower than the map
                tasks.autoGetLaunchAllTask(),                     // first volley: no Hive check, camera off
                new InstantTask(() -> speedAdjust = 0),
                new InstantTask(() -> hive.saveFrame("hive-start-spot")),   // picture from the start spot, to look at after the run

                // STEP A - Garden pickup, camera OFF while driving: the same steps as tasks.autoGetGardenIntakeTask(),
                // without its drive to the far side and without a flywheel pre-spin.
                new ParallelTask(
                        new FollowPathTask(follower, RedGardenPaths.gardenPickup())
                                .raceWith(new SleepTask(GARDEN_PICKUP_DEADLINE_MS)),
                        tasks.autoGetStartIntakeTask(),
                        tasks.autoGetStartIntakeTransferTask(),
                        tasks.autoGetExtendIntakeTask()),
                // At the corner: camera on (FAST, every frame). "No tags" may now count as "down".
                new InstantTask(() -> { lookFromHere = true; hive.setMode(Mode.FAST); }),
                new SleepTask(GARDEN_INTAKE_EXTENDED_MS),
                tasks.autoGetRetractIntakeTask(),
                new SleepTask(GARDEN_INTAKE_AFTER_RETRACT_MS - HIVE_CONFIRM_MS),

                // STEP B - the look: the Garden-side cell is watched during the last HIVE_CONFIRM_MS of the pickup, while
                // the intake finishes, so the decision costs no extra time. Both parts run the full time, so the intake
                // run-on is never cut short.
                new InstantTask(this::startConfirm),
                new ParallelTask(
                        new SleepTask(HIVE_CONFIRM_MS),
                        new WaitUntilTask(() -> !confirmActive)),

                // STEP C - pickup done: intake off, belt off (the balls stand still).
                tasks.autoGetStopIntakeTask(),
                tasks.autoGetStopIntakeTransferTask(),
                new InstantTask(() -> hive.saveFrame("hive-pickup-corner")),   // picture from the corner, to look at after the run
                new InstantTask(() -> recordHiveCheck("during Garden pickup")),

                // Only when that look saw the cell's tags but could not call it still ("MOVING" or "not sure"): look
                // once more now that the intake has stopped, in case the running intake shook the reading. A real
                // tip shows as moving again within a fraction of a second, so this costs little; a clear "up and
                // still" or a clear "no tags" skips it.
                new DeferredTask(() -> confirmDoubtful
                        ? new SequentialTask(
                                new InstantTask(this::startConfirm),
                                new WaitUntilTask(() -> !confirmActive),
                                new InstantTask(() -> recordHiveCheck("again, intake stopped")))
                        : new InstantTask(() -> { })),

                // STEP D - decide. Both branches end at the far flower, picking up and shooting there.
                //   Garden-side cell seen up and holding still:
                //     1. shoot the Garden balls into it from the corner (the launch task spins up the flywheel and the
                //        transfer together, waits for the wheel and the turret, then opens the gate; the gate stays
                //        open CORNER_GATE_OPEN_MS and the intake runs so every ball goes);
                //     2. the robot is empty, so it goes straight to the far flower in one curve, without stopping at
                //        the far shoot pose (Dec 6, 23:10), pre-spinning the flywheel on the way;
                //     3. far flower: the Pollen bar and the intake come on for the last straight run in, and it
                //        shoots from the flower.
                //   Anything else (no tags, tipping, no camera) - exactly what Red Garden does:
                //     1. drive to the far shoot pose, pre-spinning the flywheel on the way;
                //     2. shoot the Garden balls there;
                //     3. far flower: curve in from the shoot pose and shoot from the flower.
                // The camera stays OFF from here to the end.
                new InstantTask(() -> { lookFromHere = false; hive.setMode(Mode.OFF); }),
                new DeferredTask(() -> confirmedUp
                        ? new SequentialTask(
                                // The intake runs during this volley. In the 21:58 run the second Garden ball had only
                                // just entered the transfer (the belt moved it 81 ticks) and sat where the belt does
                                // not grip it: with the intake off, the belt ran 2.1 s at full feed speed with the
                                // gate open and that ball never came up. The intake is what moves a ball there.
                                new InstantTask(() -> {
                                    speedAdjust = CORNER_SPEED_ADJUST;                         // corner shot: lower than the map
                                    TransferSubsystem.launchFeedPower = CORNER_FEED_POWER;     // corner shot: belt setting
                                }),
                                tasks.autoGetStartIntakeTask(),
                                tasks.autoGetLaunchAllTask(CORNER_GATE_OPEN_MS),
                                tasks.autoGetStopIntakeTask(),
                                new InstantTask(() -> {
                                    speedAdjust = 0;
                                    TransferSubsystem.launchFeedPower = normalFeedPower;
                                }),
                                new ParallelTask(
                                        new FollowPathTask(follower, RedGardenPaths.wallToFarFlowerApproach()),
                                        tasks.autoGetSpinUpLauncherTask(1100)),   // pre-spin on the drive
                                tasks.autoGetFlowerIntakeAndLaunchTask(
                                        RedGardenPaths.approachToFarFlower(),
                                        FAR_FLOWER_PICKUP_DEADLINE_MS, FLOWER_SHOOT_GATE_OPEN_MS))
                        : new SequentialTask(
                                new ParallelTask(
                                        new FollowPathTask(follower, RedGardenPaths.wallToFar()),
                                        tasks.autoGetSpinUpLauncherTask(1100)),   // pre-spin on the drive, as in Red Garden
                                tasks.autoGetLaunchAllTask(),
                                // Far flower: start firing as soon as the robot is in position, intaking from the
                                // flower at the same time; the robot stays there and the bar stays down.
                                tasks.autoGetFlowerIntakeAndLaunchTask(
                                        RedGardenPaths.pickupFarFlower(),
                                        FAR_FLOWER_PICKUP_DEADLINE_MS, FLOWER_SHOOT_GATE_OPEN_MS))),

                // STEP E - the end of the Red Garden routine, the same from either branch.
                // Then stop the intake, back out of the flower and park. The intake only stops once the bar is raised
                // (IntakeSubsystem runs it for as long as the bar is down, and 0.5 s after), so the bar goes up here.
                new ParallelTask(
                        tasks.autoGetStopIntakeTask(),
                        tasks.autoGetPollenBarUpTask(),
                        new FollowPathTask(follower, RedGardenPaths.farFlowerToPark()))




                /*

                // Far flower, then the near flower, then park - each only if there is time left (see the constants).
                new DeferredTask(() -> autoTimer.seconds() < FAR_FLOWER_LATEST_START_SEC
                        ? new SequentialTask(
                                tasks.autoGetFlowerIntakeTask(RedGardenPaths.pickupFarFlower(), RedGardenPaths.farFlowerToFar(), FAR_FLOWER_PICKUP_DEADLINE_MS, FLOWER_PICKUP_BAR_DOWN_MS, FLOWER_INTAKE_AFTER_DRIVE_MS, tasks.autoGetSpinUpLauncherTask(1100)),
                                tasks.autoGetLaunchAllTask(),
                                new DeferredTask(() -> autoTimer.seconds() < NEAR_FLOWER_LATEST_START_SEC
                                        ? new SequentialTask(
                                                new FollowPathTask(follower, RedGardenPaths.farToNear()),
                                                tasks.autoGetFlowerIntakeTask(RedGardenPaths.pickupNearFlower(), RedGardenPaths.nearFlowerToNear(), NEAR_FLOWER_PICKUP_DEADLINE_MS, FLOWER_PICKUP_BAR_DOWN_MS, FLOWER_INTAKE_AFTER_DRIVE_MS, tasks.autoGetSpinUpLauncherTask(1100)),
                                                tasks.autoGetLaunchAllTask(),
                                                new FollowPathTask(follower, RedGardenPaths.nearToPark()))
                                        : new FollowPathTask(follower, RedGardenPaths.farToPark())))
                        : new FollowPathTask(follower, RedGardenPaths.farToPark()))

                 */
            )
        );
    }

    /** Starts watching the cell the turret is aimed at, for HIVE_CONFIRM_MS. With no camera it ends at once with "not up". */
    private void startConfirm() {
        confirmSide = aimedAt();
        confirmedUp = false;
        confirmDoubtful = false;
        if (!hive.isConnected()) {
            confirmActive = false;
            confirmText = "no camera";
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
    }

    /** Counts the frames of the look and ends it: as soon as the answer is clear, or after HIVE_CONFIRM_MS. */
    private void updateConfirm() {
        if (!confirmActive) return;
        double t = confirmTimer.seconds();
        if (t >= HIVE_CONFIRM_SKIP_SEC && hive.getFramesProcessed() != confirmLastFrame) {   // at most one frame a loop
            confirmFrames++;
            if (hive.getLastSeenSide() == confirmSide && !Double.isNaN(hive.getLastPitchDeg())) {
                confirmHits++;
                confirmMinPitch = Math.min(confirmMinPitch, hive.getLastPitchDeg());
                confirmMaxPitch = Math.max(confirmMaxPitch, hive.getLastPitchDeg());
                confirmPitches.add(hive.getLastPitchDeg());
            }
        }
        confirmLastFrame = hive.getFramesProcessed();
        double swing = confirmHits > 0 ? confirmMaxPitch - confirmMinPitch : 0;
        double drift = confirmDrift();

        if (swing > HIVE_JUMP_DEG) {                                           // tipping fast: no need to watch any longer
            finishConfirm(false, String.format("MOVING (tilt changed %.1f deg in %.1f s)", swing, t));
        } else if (t >= 0.5 && confirmFrames >= HIVE_CONFIRM_MIN_FRAMES && confirmHits == 0) {
            finishConfirm(false, String.format("not up (no tags in %d frames)", confirmFrames));
        } else if (t >= HIVE_CONFIRM_MS / 1000.0) {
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
        return autoAimSubsystem.getTargetCell() == AutoAimSubsystem.CellSide.AUDIENCE
                ? HiveSide.RED_AUDIENCE : HiveSide.RED_SCORING;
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

        String report = !hive.isConnected() ? "camera not configured: drives to the far side"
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
                    hive.getLastFrameText(), hive.getSecSinceSeen(), x, y, aimedAt,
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
        updateHive();
        super.init_loop();
        addTurretTelemetry();
        follower.update();
        logTurretAim("init");
    }

    /** The belt setting is shared by every program, so it is put back even when the auto is stopped mid-volley. */
    @Override
    public void stop() {
        TransferSubsystem.launchFeedPower = normalFeedPower;
        super.stop();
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
        logTurretAim("run");
        PoseStorage.saveFromAutonomous(follower.pose(), Alliance.RED);   // TeleOp picks this up at INIT
    }
}
