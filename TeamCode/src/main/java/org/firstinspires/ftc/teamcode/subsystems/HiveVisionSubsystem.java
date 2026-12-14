package org.firstinspires.ftc.teamcode.subsystems;

import android.graphics.Canvas;
import android.util.Size;

import com.bylazar.configurables.annotations.Configurable;
import com.cdarobotics.cdalib.subsystems.Subsystem;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import org.opencv.core.Mat;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * Bot 1.5 Hive vision: which side of OUR Hive is up, whether it has settled, and how sure we are. Camera only - no
 * ball counting (both robots on our alliance, and sometimes opponents, shoot into it).
 *
 * The webcam is on the front of the turret, tilted 45 deg up. Autonomous points the turret at where a cell would be
 * when raised and tells this subsystem with {@link #setLookingAtHive}. Only the raised cell's tags can be seen, so:
 *  - tags of a cell visible (one tag of a partly blocked cluster is enough) = that side is up;
 *  - aimed at a cell and none of its tags for absentSec = that side is down, so the other side is up.
 * The decisions themselves live in {@link HiveTracker} (plain Java, tested off the robot).
 *
 * This subsystem only reports. Autonomous owns poses, paths, the turret and the clock:
 *   getTargetSide() -> where to shoot, isReadyToShoot() -> fire, getSecUntilSettled() -> how long to wait.
 *
 * Camera modes (Autonomous sets them; see the plan doc):
 *   OFF  - volleys (flywheel recovery needs the fastest loop); AprilTag processing disabled, camera keeps streaming
 *   SLOW - driving and pickup: one processed frame every slowIntervalSec
 *   FAST - INIT, waiting for the first tip, and at the shooting spot when not settled yet
 * Switching uses setProcessorEnabled (instant). Live view and tag drawing are off to save CPU.
 *
 * Tag IDs (SDK 12.0 game database): RED SCORING 30-33, RED AUDIENCE 34-37, BLUE AUDIENCE 38-41, BLUE SCORING 42-45.
 */
@Configurable
public class HiveVisionSubsystem extends Subsystem {

    public enum Alliance { RED, BLUE }

    public enum HiveSide {
        RED_AUDIENCE, RED_SCORING, BLUE_AUDIENCE, BLUE_SCORING;
        public HiveTracker.Cell cell() {
            return (this == RED_AUDIENCE || this == BLUE_AUDIENCE) ? HiveTracker.Cell.AUDIENCE : HiveTracker.Cell.SCORING;
        }
        public Alliance alliance() { return (this == RED_AUDIENCE || this == RED_SCORING) ? Alliance.RED : Alliance.BLUE; }
    }

    public enum Mode { OFF, SLOW, FAST }

    // Camera
    public static String webcamName = "Webcam 1";
    // Dec 6: 1280 x 720 was tried for one run (16:45) and put back: tags were still not read from the Garden pickup
    // corner, so the pixel count was not what was missing there.
    public static int cameraWidth = 640, cameraHeight = 480;   // read once, when the subsystem is built
    public static double decimation = 1;                       // read once, when the subsystem is built. 1 = sees farther, slower; 3 = faster. Dec 6: 1 (was 2): tags were read in only 2 of ~480 frames from the shooting spots (50-60 in)
    // The code default is AUTOMATIC exposure (0): it adapts to a room nobody has tuned for. A fixed exposure is faster
    // and ignores bright lights in the view, but only suits the light it was tuned in, so it is not the default: it
    // is tuned per room with the exposure sweep in Hive Vision Test and saved on the robot (see CAMERA_FILE below).
    // Sweep of Dec 6, 20:50 (night, parked 68 in from the raised Red Audience cell, ceiling light in view, gain 200):
    // every fixed exposure from 2 to 33 ms read tags in 100 % of frames; 2-3 ms gave about 24 frames a second against
    // 13 at 16 ms and more. 3 ms was the code default for an hour that evening and was put back to automatic.
    public static final double DEFAULT_EXPOSURE_MS = 0;        // the code default; 0 = auto
    public static final int DEFAULT_GAIN = 200;                // used only with a manual exposure

    // One place for the camera exposure. Dec 14, after the Dec 12 competition (see applyStartExposure()):
    //   - The value is read ONCE, when a program that has the camera builds this subsystem in INIT: from CAMERA_FILE if
    //     that file exists, otherwise the code default above. It is kept in this object (exposureMs / gain below).
    //     Nothing is kept between programs, and Panels cannot change it.
    //   - It is sent to the camera once, and only after pictures have been arriving for START_EXPOSURE_AFTER_SEC.
    //   - Hive Camera Exposure (the utility) writes the file (Circle after a sweep) and deletes it (Share). The file
    //     survives restarts, deploys and power cycles, so a value tuned at a venue needs no laptop. It stays with the
    //     Control Hub, not with the robot.
    public static final String CAMERA_FILE = "/sdcard/FIRST/hive_camera.txt";
    private static final double START_EXPOSURE_AFTER_SEC = 0.5;   // pictures must have been arriving this long
    private static final double START_EXPOSURE_STEP_SEC = 0.1;    // between the three camera commands
    private static final double NO_PICTURE_SEC = 1.0;             // no new picture for this long = not delivering
    private static final double STARTING_SEC = 2.0;               // streaming this long with no picture = dead
    private static final double OPENING_SEC = 6.0;                // not streaming this long after INIT = dead (an open takes 1-2 s; the SDK gives up at 5)

    /** Reads CAMERA_FILE. @return {exposure ms, gain} and the "saved" text in when[0], or null for no usable file */
    private static double[] readSavedCamera(String[] when) {
        java.io.File f = new java.io.File(CAMERA_FILE);
        if (!f.exists()) return null;
        try (java.io.BufferedReader br = new java.io.BufferedReader(new java.io.FileReader(f))) {
            double ms = Double.NaN;
            int g = -1;
            String line;
            while ((line = br.readLine()) != null) {
                String[] kv = line.split("=", 2);
                if (kv.length != 2) continue;
                String k = kv[0].trim(), v = kv[1].trim();
                if (k.equals("exposureMs")) ms = Double.parseDouble(v);
                else if (k.equals("gain")) g = Integer.parseInt(v);
                else if (k.equals("saved")) when[0] = v;
            }
            if (Double.isNaN(ms) || ms < 0 || g < 0) return null;
            return new double[] {ms, g};
        } catch (java.io.IOException | NumberFormatException e) {
            return null;   // unreadable file: the code default
        }
    }

    /** Saves this exposure on the robot (for the utility); it is also the value this object now reports as in use.
     *  @return false if the file could not be written */
    public boolean saveCamera(double ms, int gainValue) {
        String when = new java.text.SimpleDateFormat("yyyy-MM-dd HH:mm", java.util.Locale.US).format(new java.util.Date());
        try (java.io.FileWriter fw = new java.io.FileWriter(CAMERA_FILE, false)) {
            fw.write(String.format(java.util.Locale.US, "exposureMs=%.0f%ngain=%d%nsaved=%s%n", ms, gainValue, when));
        } catch (java.io.IOException e) {
            return false;
        }
        exposureMs = ms;
        gain = gainValue;
        cameraSource = "saved on the robot " + when;
        return true;
    }

    /** Deletes the saved exposure (for the utility); the code default is the value in use again. */
    public void deleteSavedCamera() {
        new java.io.File(CAMERA_FILE).delete();
        exposureMs = DEFAULT_EXPOSURE_MS;
        gain = DEFAULT_GAIN;
        cameraSource = "code default";
    }

    /** The exposure in use and where it comes from, e.g. "3 ms, gain 200 (saved on the robot 2026-12-06 20:50)". */
    public String getCameraSettingText() {
        return (exposureMs <= 0 ? "automatic" : String.format(java.util.Locale.US, "%.0f ms, gain %d", exposureMs, gain))
                + " (" + cameraSource + ")";
    }
    public double getExposureMs() { return exposureMs; }
    public int getGain() { return gain; }

    /** Counts the pictures the camera delivers (runs on the camera's thread, whatever the AprilTag mode is). The
     *  camera state STREAMING only says the stream was asked for; this says pictures really arrive. */
    private static final class FrameCounter implements VisionProcessor {
        volatile int frames = 0;
        @Override public void init(int width, int height, CameraCalibration calibration) { }
        @Override public Object processFrame(Mat frame, long captureTimeNanos) { frames++; return null; }
        @Override public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                                          float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) { }
    }

    // Sampling
    // SLOW = one frame every this many seconds. Dec 6: loop times measured in the 21:24 Red Garden with Hive run were
    // 24 ms with the camera OFF (during a volley), 29 ms in SLOW (during the pickup drive) and 20 ms in FAST (standing
    // still), so FAST showed no loop-time cost and SLOW no saving; Red Garden with Hive now uses FAST instead of SLOW.
    public static double slowIntervalSec = 0.5;
    // Decisions (copied into HiveTracker every loop; see HiveTracker for what each does)
    public static double rateWindowSec = 0.4;
    public static double settleRateDegPerSec = 5.0;
    public static double settleSec = 0.25;
    public static double absentSec = 0.75;
    public static int absentFrames = 2;
    public static double tiltTimeSec = 3.5;
    public static double staleSec = 1.5;
    public static int confirmSamples = 2;
    // Telemetry is skipped in matches unless this is on (it costs loop time)
    public static boolean debugTelemetry = false;

    private final AprilTagProcessor aprilTag;
    private final VisionPortal portal;
    private final HiveTracker tracker = new HiveTracker();
    private final ElapsedTime clock = new ElapsedTime();
    private final ElapsedTime slowTimer = new ElapsedTime();

    private Alliance alliance;
    private Mode mode = Mode.FAST;
    private boolean looking = false;
    private HiveSide lookSide = null;
    // The exposure in use: read once when this object is built (see CAMERA_FILE above)
    private double exposureMs = DEFAULT_EXPOSURE_MS;   // 0 = auto
    private int gain = DEFAULT_GAIN;
    private String cameraSource = "code default";
    private int exposureStep = 0;                      // 0-2 = next command to send at start-up, 3 = done
    private double exposureStepT = Double.NaN;

    // Pictures really arriving (FrameCounter)
    private final FrameCounter frameCounter = new FrameCounter();
    private int cameraFramesSeen = 0;
    private double firstCameraFrameT = Double.NaN, lastCameraFrameT = Double.NaN, streamingSinceT = Double.NaN;

    // For telemetry / field measurements
    private final List<HiveTracker.Sighting> lastSightings = new ArrayList<>();
    private double lastFrameT = Double.NaN;
    private double lastLatencyMs = Double.NaN;
    private int framesProcessed = 0;
    private String lastFrameDetail = "no Hive tags";

    public HiveVisionSubsystem(HardwareMap hardwareMap, Alliance alliance) {
        this.alliance = alliance;
        WebcamName cam = hardwareMap.tryGet(WebcamName.class, webcamName);
        if (cam == null) {
            aprilTag = null;
            portal = null;
            return;
        }
        String[] when = { "" };
        double[] saved = readSavedCamera(when);   // read here, once, and only by a program that has the camera
        if (saved != null) {
            exposureMs = saved[0];
            gain = (int) saved[1];
            cameraSource = "saved on the robot" + (when[0].isEmpty() ? "" : " " + when[0]);
        }
        RobotLog.dd("HiveCamera", "exposure for this program: %s", getCameraSettingText());
        aprilTag = new AprilTagProcessor.Builder()
                .setDrawAxes(false)
                .setDrawCubeProjection(false)
                .setDrawTagOutline(false)
                .setDrawTagID(false)
                .build();
        aprilTag.setDecimation((float) decimation);
        portal = new VisionPortal.Builder()
                .setCamera(cam)
                .setCameraResolution(new Size(cameraWidth, cameraHeight))
                .enableLiveView(false)
                .addProcessor(aprilTag)
                .addProcessor(frameCounter)
                .build();
        aprilTag.getFreshDetections();   // a new processor hands out one empty result before any picture: drop it
    }

    // ---- commands from Autonomous / TeleOp ----

    /** Which alliance's Hive to watch. Clears what was learned (e.g. when the alliance is picked during INIT). */
    public void setAlliance(Alliance a) {
        if (a != alliance) {
            alliance = a;
            tracker.reset();
        }
    }

    public void setMode(Mode m) { mode = m; }

    /**
     * Tell the tracker where the camera is aimed. {@code on} = the turret is on target at that cell's raised position
     * and the robot is at a spot where that cell's tags are visible when it is up (checked on the field). Only then
     * does "no tags" count as "that side is down".
     */
    public void setLookingAtHive(boolean on, HiveSide side) {
        looking = on && side != null && side.alliance() == alliance;
        lookSide = looking ? side : null;
    }

    public void resetTracker() { tracker.reset(); }

    /**
     * Sets the camera exposure now (Dec 6, for the exposure sweep in Hive Vision Test). ms <= 0 = automatic exposure;
     * otherwise a fixed exposure of that many whole milliseconds with the given gain.
     * @return false when there is no camera, it is not streaming yet, or it does not offer these controls
     */
    public boolean setExposure(double ms, int gainValue) {
        if (!isCameraWorking() || Double.isNaN(lastCameraFrameT)) return false;   // never to a camera that sends no pictures
        try {
            ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
            if (ms <= 0) {
                if (exposure.isModeSupported(ExposureControl.Mode.AperturePriority)) exposure.setMode(ExposureControl.Mode.AperturePriority);
                else if (exposure.isModeSupported(ExposureControl.Mode.Auto)) exposure.setMode(ExposureControl.Mode.Auto);
                else return false;
            } else {
                if (exposure.getMode() != ExposureControl.Mode.Manual) exposure.setMode(ExposureControl.Mode.Manual);
                exposure.setExposure((long) ms, TimeUnit.MILLISECONDS);
                portal.getCameraControl(GainControl.class).setGain(gainValue);
            }
            exposureStep = 3;   // the start-up setting is not applied on top of this
            return true;
        } catch (RuntimeException e) {
            return false;
        }
    }

    /** The cell whose tags the last processed frame showed (the one with the most tags), or null for no tags. */
    public HiveSide getLastSeenSide() {
        HiveTracker.Sighting best = bestSighting();
        return best == null ? null : toSide(best.cell);
    }

    /** The tilt angle (deg) read from that cell's tags in the last processed frame; NaN for no tags or no pose. */
    public double getLastPitchDeg() {
        HiveTracker.Sighting best = bestSighting();
        return best == null ? Double.NaN : best.pitchDeg;
    }

    private HiveTracker.Sighting bestSighting() {
        HiveTracker.Sighting best = null;
        for (HiveTracker.Sighting sighting : lastSightings) if (best == null || sighting.tags > best.tags) best = sighting;
        return best;
    }

    /** How many of our Hive's tags the last processed frame showed (0 to 4; the most for one cell). */
    public int getLastTagCount() {
        int n = 0;
        for (HiveTracker.Sighting sighting : lastSightings) n = Math.max(n, sighting.tags);
        return n;
    }

    /** Saves the next camera picture to /sdcard/VisionPortal-<name>.png on the robot, to check afterwards what the
     *  camera could see from a spot. Does nothing without a camera. */
    public void saveFrame(String name) {
        if (isCameraWorking() && !Double.isNaN(lastCameraFrameT)) portal.saveNextFrameRaw(name);
    }

    // ---- answers ----

    /** True when the hardware configuration has the webcam (it may still be dead: see isCameraWorking()). */
    public boolean isConfigured() { return portal != null; }

    /**
     * False when there is no camera to go by: not configured, failed to open, or streaming with no pictures arriving.
     * True while it is still starting up (the first seconds of INIT) and while pictures arrive. Programs treat false exactly as "no camera".
     * Dec 12: a camera that had opened but sent no pictures was read as "no tags, so the Hive has tipped".
     */
    public boolean isCameraWorking() {
        if (portal == null) return false;
        VisionPortal.CameraState state = portal.getCameraState();
        if (state == VisionPortal.CameraState.ERROR || state == VisionPortal.CameraState.CAMERA_DEVICE_CLOSED) return false;
        double t = clock.seconds();
        if (state != VisionPortal.CameraState.STREAMING || Double.isNaN(streamingSinceT)) return t < OPENING_SEC;   // starting up
        if (Double.isNaN(lastCameraFrameT)) return t - streamingSinceT < STARTING_SEC;
        return t - lastCameraFrameT < NO_PICTURE_SEC;
    }

    /** One line for the Driver Station, to be shown in INIT by every program that uses the camera. */
    public String getCameraStatusText() {
        if (portal == null) return "not configured";
        VisionPortal.CameraState state = portal.getCameraState();
        if (state == VisionPortal.CameraState.ERROR) return "FAILED TO OPEN - POWER-CYCLE THE ROBOT before the match";
        if (!isCameraWorking()) return (state == VisionPortal.CameraState.STREAMING ? "NO PICTURES" : "NOT OPEN (" + state + ")") + " - POWER-CYCLE THE ROBOT before the match";
        if (Double.isNaN(lastCameraFrameT)) return "starting (" + state + ")";
        return "OK, " + cameraFramesSeen + " pictures";
    }
    /** Pictures the camera has delivered so far, whatever the AprilTag mode. */
    public int getCameraFrames() { return cameraFramesSeen; }

    /** The side that is up, or coming up while tilting. Null until the camera has seen or ruled out a side. */
    public HiveSide getTargetSide() { return toSide(tracker.getTarget()); }
    public HiveTracker.State getState() { return tracker.getState(); }
    public HiveTracker.Evidence getEvidence() { return tracker.getEvidence(); }
    public boolean isReadyToShoot() { return tracker.isReadyToShoot(clock.seconds()); }
    /** 0 when settled, a countdown while tilting, NaN when unknown. */
    public double getSecUntilSettled() { return tracker.getSecUntilSettled(clock.seconds()); }
    public boolean isConfident() { return tracker.isConfident(clock.seconds()); }
    public double getSecSinceSeen() { return tracker.getSecSinceSeen(clock.seconds()); }
    /** True when aimed at a cell and it has shown no tags for at least {@code sec} (and enough frames). */
    public boolean noTagsAtSpot(double sec) {
        return looking && tracker.getNoTagsFrames() >= absentFrames && tracker.getNoTagsSec(clock.seconds()) >= sec;
    }
    /** Goes up every time the side changes, so Auto can tell it flipped since it last looked. */
    public int getSideChangeCount() { return tracker.getSideChanges(); }
    public Mode getMode() { return mode; }
    /** Camera frames given to the tracker so far (goes up by one per processed frame). */
    public int getFramesProcessed() { return framesProcessed; }
    /** What the last processed frame showed: each tag or cluster as name(tags, angle), or "no Hive tags". */
    public String getLastFrameText() { return lastFrameDetail; }
    public Alliance getAlliance() { return alliance; }

    private HiveSide toSide(HiveTracker.Cell c) {
        if (c == null) return null;
        if (alliance == Alliance.RED) return c == HiveTracker.Cell.AUDIENCE ? HiveSide.RED_AUDIENCE : HiveSide.RED_SCORING;
        return c == HiveTracker.Cell.AUDIENCE ? HiveSide.BLUE_AUDIENCE : HiveSide.BLUE_SCORING;
    }

    // ---- Subsystem ----

    @Override public void init() { clock.reset(); slowTimer.reset(); }

    /** Runs during INIT too, so the start side is known before START. */
    @Override public void init_loop() { update(); }

    @Override public void start() { }

    @Override
    public void update() {
        double t = clock.seconds();
        copyTunables();
        if (portal == null) return;
        if (portal.getCameraState() != VisionPortal.CameraState.STREAMING) return;
        if (Double.isNaN(streamingSinceT)) streamingSinceT = t;
        int n = frameCounter.frames;
        if (n != cameraFramesSeen) {
            cameraFramesSeen = n;
            lastCameraFrameT = t;
            if (Double.isNaN(firstCameraFrameT)) {
                firstCameraFrameT = t;
                RobotLog.dd("HiveCamera", "first picture %.2f s after the stream started", t - streamingSinceT);
            }
        }
        applyStartExposure(t);

        boolean enabled = portal.getProcessorEnabled(aprilTag);
        switch (mode) {
            case OFF:
                if (enabled) portal.setProcessorEnabled(aprilTag, false);
                tracker.predict(t);
                return;
            case FAST:
                if (!enabled) portal.setProcessorEnabled(aprilTag, true);
                break;
            case SLOW:
                if (!enabled && slowTimer.seconds() >= slowIntervalSec) {
                    portal.setProcessorEnabled(aprilTag, true);
                    aprilTag.getFreshDetections();   // drop any result from before the pause
                }
                break;
        }

        List<AprilTagDetection> fresh = aprilTag.getFreshDetections();   // null = no new frame processed
        if (fresh == null) {
            tracker.predict(t);
            return;
        }
        framesProcessed++;
        lastFrameT = t;
        lastSightings.clear();
        StringBuilder where = new StringBuilder();
        for (AprilTagDetection d : fresh) {
            HiveTracker.Sighting s = toSighting(d);
            if (s != null) {
                lastSightings.add(s);
                // Where the tag sits in the picture (Dec 6): elevation and bearing are degrees from the centre of the
                // image (up and left are +), range is inches from the camera. An elevation near the edge of the
                // camera's view (about -20 at the bottom) means the tags are about to drop out of the picture.
                where.append(s.source).append(String.format(java.util.Locale.US, "(%d tags, pitch %.1f", s.tags, s.pitchDeg));
                if (d.ftcPose != null) where.append(String.format(java.util.Locale.US, ", elev %.1f, bearing %.1f, range %.0f in",
                        d.ftcPose.elevation, d.ftcPose.bearing, d.ftcPose.range));
                where.append(") ");
            }
            lastLatencyMs = (System.nanoTime() - d.frameAcquisitionNanoTime) / 1e6;
        }
        lastFrameDetail = where.length() > 0 ? where.toString().trim() : "no Hive tags";
        tracker.addFrame(t, lastSightings, looking, looking ? lookSide.cell() : null);

        if (mode == Mode.SLOW) {   // one frame per interval, then pause the processing again
            portal.setProcessorEnabled(aprilTag, false);
            slowTimer.reset();
        }
    }

    // Dec 14: the camera is NOT closed here. EasyOpenCV closes it by itself after every OpMode, and our own
    // portal.close() waits without limit while the camera is still opening: on Dec 12 (14:36) that was
    // "OpMode stuck in stop()" and an app restart.
    @Override
    public void stop() { }

    /** Our alliance's tag or cluster -> a sighting; anything else (other alliance, other field tags) -> null. */
    private HiveTracker.Sighting toSighting(AprilTagDetection d) {
        double pitch = d.ftcPose != null ? d.ftcPose.pitch : Double.NaN;
        if (d instanceof AprilTagSingleDetection) {
            int id = ((AprilTagSingleDetection) d).id;
            HiveTracker.Cell cell = cellOfTag(id);
            return cell == null ? null : new HiveTracker.Sighting(cell, "id" + id, 1, pitch);
        }
        if (d instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection c = (AprilTagClusterDetection) d;
            String name = c.metadata != null ? c.metadata.name : null;
            HiveTracker.Cell cell = cellOfCluster(name);
            if (cell == null) return null;
            int tags = (int) Math.round(4 * c.percentClusterFound / 100.0);   // part of a cluster still counts
            return new HiveTracker.Sighting(cell, name, Math.max(1, tags), pitch);
        }
        return null;
    }

    private HiveTracker.Cell cellOfTag(int id) {
        if (alliance == Alliance.RED) {
            if (id >= 30 && id <= 33) return HiveTracker.Cell.SCORING;
            if (id >= 34 && id <= 37) return HiveTracker.Cell.AUDIENCE;
        } else {
            if (id >= 38 && id <= 41) return HiveTracker.Cell.AUDIENCE;
            if (id >= 42 && id <= 45) return HiveTracker.Cell.SCORING;
        }
        return null;
    }

    private HiveTracker.Cell cellOfCluster(String name) {
        if (name == null) return null;
        String color = alliance == Alliance.RED ? "RED" : "BLUE";
        if (name.equals(color + " AUDIENCE")) return HiveTracker.Cell.AUDIENCE;
        if (name.equals(color + " SCORING")) return HiveTracker.Cell.SCORING;
        return null;
    }

    private void copyTunables() {
        tracker.rateWindowSec = rateWindowSec;
        tracker.settleRateDegPerSec = settleRateDegPerSec;
        tracker.settleSec = settleSec;
        tracker.absentSec = absentSec;
        tracker.absentFrames = absentFrames;
        tracker.tiltTimeSec = tiltTimeSec;
        tracker.staleSec = staleSec;
        tracker.confirmSamples = confirmSamples;
    }

    /**
     * Sends the exposure read at INIT to the camera, once. Dec 12: the three commands were sent in the first loop
     * after the stream started, about 15 ms in and before any picture; every stream started that way (6 of 6, both
     * cameras) never delivered a picture, and a stream with no pictures cannot be stopped (EasyOpenCV waits for the
     * first one), so the app was killed at every Stop and the camera then needed a power cycle. The same values sent
     * in the middle of a running stream worked. So: only once pictures have been arriving for
     * START_EXPOSURE_AFTER_SEC, one command a time, START_EXPOSURE_STEP_SEC apart. Automatic exposure sends nothing.
     */
    private void applyStartExposure(double t) {
        if (exposureStep >= 3 || exposureMs <= 0) return;
        if (Double.isNaN(firstCameraFrameT) || t - firstCameraFrameT < START_EXPOSURE_AFTER_SEC) return;
        if (t - lastCameraFrameT >= NO_PICTURE_SEC) return;                       // pictures stopped: send nothing
        if (!Double.isNaN(exposureStepT) && t - exposureStepT < START_EXPOSURE_STEP_SEC) return;
        try {
            if (exposureStep == 0) {
                ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
                if (exposure.getMode() != ExposureControl.Mode.Manual) exposure.setMode(ExposureControl.Mode.Manual);
            } else if (exposureStep == 1) {
                portal.getCameraControl(ExposureControl.class).setExposure((long) exposureMs, TimeUnit.MILLISECONDS);
            } else {
                portal.getCameraControl(GainControl.class).setGain(gain);
                RobotLog.dd("HiveCamera", "start exposure sent: %s, after %d pictures", getCameraSettingText(), cameraFramesSeen);
            }
            exposureStep++;
            exposureStepT = t;
        } catch (RuntimeException e) {
            exposureStep = 3;   // camera without these controls: keep automatic exposure
            RobotLog.dd("HiveCamera", "start exposure not sent (%s): staying on automatic", e);
        }
    }

    // ---- telemetry ----

    public void addTelemetry(Telemetry telemetry) { addTelemetry(telemetry, debugTelemetry); }

    public void addTelemetry(Telemetry telemetry, boolean show) {
        if (!show) return;
        double t = clock.seconds();
        telemetry.addLine("--- Hive vision ---");
        if (portal == null) {
            telemetry.addData("Camera", "NOT CONFIGURED (%s)", webcamName);
            return;
        }
        telemetry.addData("Camera", getCameraStatusText());
        telemetry.addData("Camera / mode", "%s / %s   fps %.0f", portal.getCameraState(), mode, portal.getFps());
        telemetry.addData("Target side", "%s  (%s, %s)", getTargetSide(), tracker.getEvidence(),
                isConfident() ? "confident" : "NOT confident");
        telemetry.addData("State", "%s%s   ready to shoot: %s", tracker.getState(),
                tracker.isTippingAway() ? " (tipping away)" : "", isReadyToShoot() ? "YES" : "no");
        telemetry.addData("Until settled", "%.1f s", getSecUntilSettled());
        telemetry.addData("Seen", "%s, %d tags, %.1f s ago, angle rate %.1f deg/s", tracker.getSeenCell(),
                tracker.getLastTags(), getSecSinceSeen(), tracker.getLastRateDegPerSec());
        telemetry.addData("Looking at", looking ? lookSide + String.format("   no tags %.1f s", tracker.getNoTagsSec(t)) : "-");
        telemetry.addData("Side changes", tracker.getSideChanges());
        StringBuilder sb = new StringBuilder();
        for (HiveTracker.Sighting s : lastSightings) {
            sb.append(s.source).append(String.format("(%d, %.1f) ", s.tags, s.pitchDeg));
        }
        telemetry.addData("Last frame", "%s   %.1f s ago, latency %.0f ms, frames %d",
                sb.length() > 0 ? sb.toString() : "no Hive tags", t - lastFrameT, lastLatencyMs, framesProcessed);
    }
}
