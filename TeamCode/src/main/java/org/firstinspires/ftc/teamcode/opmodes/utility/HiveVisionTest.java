package org.firstinspires.ftc.teamcode.opmodes.utility;

import com.bylazar.configurables.annotations.Configurable;
import com.cdarobotics.cdalib.opmodes.ModularOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.HiveTracker;
import org.firstinspires.ftc.teamcode.subsystems.HiveVisionSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.HiveVisionSubsystem.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.HiveVisionSubsystem.HiveSide;
import org.firstinspires.ftc.teamcode.subsystems.HiveVisionSubsystem.Mode;

/**
 * Camera-only test and field-measurement tool for {@link HiveVisionSubsystem}. No turret or drive: aim the camera at
 * the Hive by hand (or with Turret Calibration beforehand) and press A to tell it the camera is "on target".
 *
 * INIT:    gp1 X = Blue alliance, B = Red alliance (the Hive side is already read during INIT).
 * Always:  gp1 dpad up = FAST, dpad right = SLOW, dpad down = OFF.
 *          gp1 A = camera on target at the cell chosen with LB (audience) / RB (scoring) - toggles.
 *          gp1 Y = forget everything learned (start a new measurement).
 *          gp1 dpad left = save the camera picture to /sdcard/VisionPortal-hive-test-N.png (Dec 6), also in INIT.
 * The log (tag "HiveTest") gets a line about every 0.5 s with what the last frame showed.
 *
 * EXPOSURE SWEEP (Dec 6), after Start, robot parked and the camera on a raised cell:
 *          gp1 X (Square on a PlayStation controller) = run the sweep: automatic exposure, then each fixed exposure in SWEEP_EXPOSURES_MS at the gain set
 *                  in Panels (sweepGain, in this program). Each one is held about 1.5 s; the table shows, for each, the
 *                  share of frames that had tags and the average number of tags read (of 4). About 20 s in all.
 *          gp1 B (Circle on a PlayStation controller) = use the suggested value AND SAVE IT ON THE ROBOT
 *                  (HiveVisionSubsystem.CAMERA_FILE). Every program that uses the Hive camera reads it once in INIT
 *                  from then on, across restarts and deploys, and sends it to the camera once pictures are arriving.
 *          gp1 Share / Back = delete the saved value; the default in the code is used again.
 *          "Exposure in use" shows the value and whether it is saved on the robot or the code default.
 * Suggested value = the second-shortest exposure of those that read tags in at least 95 % of frames, at least one tag
 * on average, and no more than one tag fewer than the best one: short for little blur, one step in from the edge for
 * a brighter or dimmer room.
 *
 * Field measurements (see the plan doc):
 *  - From each spot, aimed at a cell: "Last frame" lists our tags; with that side DOWN it must say "no Hive tags".
 *  - Partial view: cover tags by hand and watch the tag count and cluster entries.
 *  - Tilt: tip the Hive and watch State go MOVING -> SETTLED; adjust settleRateDegPerSec / settleSec in Panels.
 *  - Loop time: compare OFF / SLOW / FAST.
 */
// Dec 11: moved from testing and made a @Utility program (Utility menu of the Driver Station, SDK 11.2); it is how
// the Hive camera exposure is set and saved.
@Configurable
@Utility(name = "Hive Camera Exposure", description = "Exposure sweep for the Hive camera; saves the chosen value on the robot")
public class HiveVisionTest extends ModularOpMode {

    private HiveVisionSubsystem hive;
    private boolean onTarget = false;
    private HiveTracker.Cell lookCell = null;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopMsAvg = 0;
    private int pictures = 0;
    private int loggedFrames = -1;
    private final ElapsedTime logTimer = new ElapsedTime();

    // ---- exposure sweep ----
    public static int sweepGain = HiveVisionSubsystem.DEFAULT_GAIN;   // the gain the sweep runs at and saves (Panels can change it, here only)
    private static final double[] SWEEP_EXPOSURES_MS = { 0, 1, 2, 3, 4, 6, 8, 12, 16, 24, 33 };   // 0 = automatic
    private static final double SWEEP_SETTLE_SEC = 0.5;    // after a change: frames taken with the old setting are skipped
    private static final double SWEEP_MEASURE_SEC = 1.0;
    private int sweepStep = -1;                 // -1 = not running
    private boolean sweepMeasuring = false;
    private final ElapsedTime sweepTimer = new ElapsedTime();
    private int sweepLastFrame, sweepFrames, sweepHits, sweepTags;
    private final double[] sweepHitShare = new double[SWEEP_EXPOSURES_MS.length];
    private final double[] sweepAvgTags = new double[SWEEP_EXPOSURES_MS.length];
    private final int[] sweepFrameCount = new int[SWEEP_EXPOSURES_MS.length];
    private boolean sweepDone = false;
    private boolean sweepFailed = false;
    private double suggestedMs = Double.NaN;    // NaN = no fixed exposure worked
    private String saveMessage = "";

    @Override
    protected void preload() {
        hive = new HiveVisionSubsystem(hardwareMap, Alliance.RED);
        hive.setMode(Mode.FAST);
        registerSubsystem(hive);
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) hive.setAlliance(Alliance.BLUE);
        if (gamepad1.bWasPressed()) hive.setAlliance(Alliance.RED);
        savePictureOnDpadLeft();
        controls();
        super.init_loop();
        show("INIT - X Blue / B Red");
    }

    @Override
    public void loop() {
        controls();
        super.loop();
        show("RUNNING");
    }

    private void controls() {
        if (gamepad1.dpadUpWasPressed()) hive.setMode(Mode.FAST);
        if (gamepad1.dpadRightWasPressed()) hive.setMode(Mode.SLOW);
        if (gamepad1.dpadDownWasPressed()) hive.setMode(Mode.OFF);
        if (gamepad1.leftBumperWasPressed()) lookCell = HiveTracker.Cell.AUDIENCE;
        if (gamepad1.rightBumperWasPressed()) lookCell = HiveTracker.Cell.SCORING;
        if (gamepad1.aWasPressed()) onTarget = !onTarget;
        if (gamepad1.yWasPressed()) hive.resetTracker();
        savePictureOnDpadLeft();
        updateSweep();
        hive.setLookingAtHive(onTarget && lookCell != null, lookSide());
    }

    private static String exposureName(double ms) { return ms <= 0 ? "auto" : String.format("%.0f ms", ms); }

    /** gp1 X starts the sweep, gp1 B applies (or clears) the suggested value; runs the sweep one step at a time. */
    private void updateSweep() {
        if (gamepad1.xWasPressed() && sweepStep < 0) {
            hive.setMode(Mode.FAST);
            sweepDone = false;
            sweepFailed = false;
            suggestedMs = Double.NaN;
            sweepStep = 0;
            com.qualcomm.robotcore.util.RobotLog.dd("HiveTest", "sweep started (gp1 X / Square)");
            startSweepStep();
        }
        // Circle / B: use the suggested value and SAVE it on the robot, for every program that uses the Hive camera.
        if (gamepad1.bWasPressed() && sweepStep < 0) {
            if (!sweepDone || Double.isNaN(suggestedMs)) {
                saveMessage = "nothing to save: run the sweep first (X / Square), and it must suggest a value";
            } else if (!hive.setExposure(suggestedMs, sweepGain)) {
                saveMessage = "NOT saved: the camera refused " + exposureName(suggestedMs);
            } else if (!hive.saveCamera(suggestedMs, sweepGain)) {
                saveMessage = "in use now, but NOT SAVED: could not write " + HiveVisionSubsystem.CAMERA_FILE;
            } else {
                saveMessage = "SAVED on the robot: " + hive.getCameraSettingText();
            }
            com.qualcomm.robotcore.util.RobotLog.dd("HiveTest", "exposure: %s", saveMessage);
        }
        // Share / Back: delete the saved value; the code default is in use again.
        if (gamepad1.backWasPressed() && sweepStep < 0) {
            hive.deleteSavedCamera();
            hive.setExposure(hive.getExposureMs(), hive.getGain());
            saveMessage = "saved value deleted; in use: " + hive.getCameraSettingText();
            com.qualcomm.robotcore.util.RobotLog.dd("HiveTest", "exposure: %s", saveMessage);
        }
        if (sweepStep < 0) return;

        if (!sweepMeasuring) {
            if (sweepTimer.seconds() >= SWEEP_SETTLE_SEC) {
                sweepMeasuring = true;
                sweepTimer.reset();
                sweepLastFrame = hive.getFramesProcessed();
                sweepFrames = sweepHits = sweepTags = 0;
            }
            return;
        }
        if (hive.getFramesProcessed() != sweepLastFrame) {   // at most one new frame per loop
            sweepLastFrame = hive.getFramesProcessed();
            int tags = hive.getLastTagCount();
            sweepFrames++;
            sweepTags += tags;
            if (tags > 0) sweepHits++;
        }
        if (sweepTimer.seconds() < SWEEP_MEASURE_SEC) return;

        sweepFrameCount[sweepStep] = sweepFrames;
        sweepHitShare[sweepStep] = sweepFrames > 0 ? (double) sweepHits / sweepFrames : 0;
        sweepAvgTags[sweepStep] = sweepFrames > 0 ? (double) sweepTags / sweepFrames : 0;
        com.qualcomm.robotcore.util.RobotLog.dd("HiveTest", "sweep %s gain %d: %d frames, %.0f %% with tags, %.1f tags on average",
                exposureName(SWEEP_EXPOSURES_MS[sweepStep]), sweepGain, sweepFrames,
                100 * sweepHitShare[sweepStep], sweepAvgTags[sweepStep]);
        sweepStep++;
        if (sweepStep < SWEEP_EXPOSURES_MS.length) {
            startSweepStep();
        } else {
            finishSweep();
        }
    }

    private void startSweepStep() {
        // A setting the camera refuses is skipped (its row stays at 0 frames); the sweep only stops when the camera
        // refuses every one of them.
        while (sweepStep < SWEEP_EXPOSURES_MS.length
                && !hive.setExposure(SWEEP_EXPOSURES_MS[sweepStep], sweepGain)) {
            com.qualcomm.robotcore.util.RobotLog.dd("HiveTest", "sweep: the camera refused %s", exposureName(SWEEP_EXPOSURES_MS[sweepStep]));
            sweepFrameCount[sweepStep] = 0;
            sweepHitShare[sweepStep] = 0;
            sweepAvgTags[sweepStep] = 0;
            sweepStep++;
        }
        if (sweepStep >= SWEEP_EXPOSURES_MS.length) {
            int measured = 0;
            for (int n : sweepFrameCount) measured += n;
            if (measured == 0) {
                sweepFailed = true;    // no camera, not streaming, or no exposure control at all
                sweepStep = -1;
                com.qualcomm.robotcore.util.RobotLog.dd("HiveTest", "sweep not possible: the camera refused every exposure setting");
            } else {
                finishSweep();
            }
            return;
        }
        sweepMeasuring = false;
        sweepTimer.reset();
    }

    /** Works out the suggested exposure and puts the camera back to what it was using before the sweep. */
    private void finishSweep() {
        sweepStep = -1;
        sweepDone = true;
        double best = 0;
        for (int i = 1; i < SWEEP_EXPOSURES_MS.length; i++) best = Math.max(best, sweepAvgTags[i]);
        java.util.List<Double> working = new java.util.ArrayList<>();
        for (int i = 1; i < SWEEP_EXPOSURES_MS.length; i++) {   // index 0 is automatic exposure
            // Within one tag of the best: the side only needs one tag, and a tag that is read now and then at one
            // exposure (2.8 against 2.0, Dec 6 21:11) must not make that exposure the only one that counts.
            if (sweepFrameCount[i] > 0 && sweepHitShare[i] >= 0.95 && sweepAvgTags[i] >= 1.0 && sweepAvgTags[i] >= best - 1.0) {
                working.add(SWEEP_EXPOSURES_MS[i]);
            }
        }
        suggestedMs = working.isEmpty() ? Double.NaN : working.get(Math.min(1, working.size() - 1));
        hive.setExposure(hive.getExposureMs(), hive.getGain());
        com.qualcomm.robotcore.util.RobotLog.dd("HiveTest", "sweep done: suggested %s",
                Double.isNaN(suggestedMs) ? "none (no fixed exposure read tags in 95 % of frames)" : exposureName(suggestedMs));
    }

    private void showSweep() {
        telemetry.addData("Exposure in use", hive.getCameraSettingText());
        if (!saveMessage.isEmpty()) telemetry.addLine(saveMessage);
        if (sweepFailed) telemetry.addLine("SWEEP NOT POSSIBLE: camera not streaming, or it has no exposure control");
        if (sweepStep >= 0) {
            telemetry.addData("SWEEP RUNNING", "%s  (%d of %d) - keep the robot and the Hive still",
                    exposureName(SWEEP_EXPOSURES_MS[sweepStep]), sweepStep + 1, SWEEP_EXPOSURES_MS.length);
        }
        if (sweepDone || sweepStep > 0) {
            int shown = sweepDone ? SWEEP_EXPOSURES_MS.length : sweepStep;
            telemetry.addLine("exposure : frames with tags : tags read (of 4)   at gain " + sweepGain);
            for (int i = 0; i < shown; i++) {
                telemetry.addLine(String.format("%7s : %3.0f %% of %2d : %.1f%s", exposureName(SWEEP_EXPOSURES_MS[i]),
                        100 * sweepHitShare[i], sweepFrameCount[i], sweepAvgTags[i],
                        sweepDone && SWEEP_EXPOSURES_MS[i] == suggestedMs ? "   <- suggested" : ""));
            }
        }
        if (sweepDone) {
            telemetry.addLine(Double.isNaN(suggestedMs)
                    ? "No fixed exposure read tags in 95 % of frames: stay on automatic, or change the gain and sweep again"
                    : "Suggested: " + exposureName(suggestedMs) + "  (B / Circle = use it and save it on the robot)");
        }
    }

    private void savePictureOnDpadLeft() {
        if (gamepad1.dpadLeftWasPressed()) {
            pictures++;
            hive.saveFrame("hive-test-" + pictures);
            com.qualcomm.robotcore.util.RobotLog.dd("HiveTest", "picture %d saved; last frame: %s", pictures, hive.getLastFrameText());
        }
    }

    private HiveSide lookSide() {
        if (lookCell == null) return null;
        boolean red = hive.getAlliance() == Alliance.RED;
        if (lookCell == HiveTracker.Cell.AUDIENCE) return red ? HiveSide.RED_AUDIENCE : HiveSide.BLUE_AUDIENCE;
        return red ? HiveSide.RED_SCORING : HiveSide.BLUE_SCORING;
    }

    private void show(String phase) {
        double ms = loopTimer.milliseconds();
        loopTimer.reset();
        loopMsAvg = loopMsAvg == 0 ? ms : loopMsAvg * 0.95 + ms * 0.05;
        telemetry.addData(phase, "alliance %s", hive.getAlliance());
        telemetry.addData("Loop", "%.1f ms (avg %.1f)", ms, loopMsAvg);
        telemetry.addData("Camera on target (A)", "%s   cell (LB/RB): %s", onTarget ? "YES" : "no", lookCell);
        hive.addTelemetry(telemetry, true);
        telemetry.addData("Last frame", hive.getLastFrameText());
        telemetry.addData("Pictures saved (dpad left)", pictures);
        showSweep();
        telemetry.addLine("dpad up FAST | right SLOW | down OFF | left save picture | Y reset | X/Square exposure sweep | B/Circle save suggested | Share delete saved");
        if (hive.getFramesProcessed() != loggedFrames && logTimer.seconds() >= 0.5) {
            loggedFrames = hive.getFramesProcessed();
            logTimer.reset();
            com.qualcomm.robotcore.util.RobotLog.dd("HiveTest", "%s | frame %d: %s | up: %s %s (%s)", phase, loggedFrames,
                    hive.getLastFrameText(), hive.getTargetSide(), hive.getState(), hive.getEvidence());
        }
        telemetry.update();
    }
}
