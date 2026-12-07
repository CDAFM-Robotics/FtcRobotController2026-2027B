package org.firstinspires.ftc.teamcode.subsystems;

import android.util.Size;

import com.bylazar.configurables.annotations.Configurable;
import com.cdarobotics.cdalib.subsystems.Subsystem;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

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
    public static double decimation = 1;                       // 1 = sees farther, slower; 3 = faster. Dec 6: 1 (was 2): tags were read in only 2 of ~480 frames from the shooting spots (50-60 in)
    // The code default is AUTOMATIC exposure (0): it adapts to a room nobody has tuned for. A fixed exposure is faster
    // and ignores bright lights in the view, but only suits the light it was tuned in, so it is not the default: it
    // is tuned per room with the exposure sweep in Hive Vision Test and saved on the robot (see CAMERA_FILE below).
    // Sweep of Dec 6, 20:50 (night, parked 68 in from the raised Red Audience cell, ceiling light in view, gain 200):
    // every fixed exposure from 2 to 33 ms read tags in 100 % of frames; 2-3 ms gave about 24 frames a second against
    // 13 at 16 ms and more. 3 ms was the code default for an hour that evening and was put back to automatic.
    public static final double DEFAULT_EXPOSURE_MS = 0;        // the code default; 0 = auto
    public static final int DEFAULT_GAIN = 200;
    public static double exposureMs = DEFAULT_EXPOSURE_MS;     // 0 = auto
    public static int gain = DEFAULT_GAIN;                     // used only with a manual exposure

    // One place for the camera exposure (Dec 6). The value in use is exposureMs / gain above. Where it comes from:
    //   1. a value saved on the robot in CAMERA_FILE, if that file exists. Hive Vision Test writes it (Circle after an
    //      exposure sweep) and can delete it (Share). It survives restarts, deploys and power cycles, so a value tuned
    //      at a venue needs no laptop.
    //   2. otherwise the code default above.
    // The file is read every time a program builds this subsystem, so with a saved file a Panels change to exposureMs
    // or gain only lasts until the next INIT.
    public static final String CAMERA_FILE = "/sdcard/FIRST/hive_camera.txt";
    private static String cameraSource = "code default";

    /** Loads the exposure saved on the robot, if any, into exposureMs / gain. Called when the subsystem is built. */
    public static void loadSavedCamera() {
        java.io.File f = new java.io.File(CAMERA_FILE);
        if (!f.exists()) {
            if (cameraSource.startsWith("saved")) {   // the file was deleted: back to the code default
                exposureMs = DEFAULT_EXPOSURE_MS;
                gain = DEFAULT_GAIN;
                cameraSource = "code default";
            }
            return;
        }
        try (java.io.BufferedReader br = new java.io.BufferedReader(new java.io.FileReader(f))) {
            double ms = Double.NaN;
            int g = -1;
            String when = "";
            String line;
            while ((line = br.readLine()) != null) {
                String[] kv = line.split("=", 2);
                if (kv.length != 2) continue;
                String k = kv[0].trim(), v = kv[1].trim();
                if (k.equals("exposureMs")) ms = Double.parseDouble(v);
                else if (k.equals("gain")) g = Integer.parseInt(v);
                else if (k.equals("saved")) when = v;
            }
            if (Double.isNaN(ms) || ms < 0 || g < 0) return;   // unreadable file: keep what is in use
            exposureMs = ms;
            gain = g;
            cameraSource = "saved on the robot" + (when.isEmpty() ? "" : " " + when);
        } catch (java.io.IOException | NumberFormatException e) {
            // unreadable file: keep what is in use
        }
    }

    /** Saves this exposure on the robot and makes it the value in use. @return false if the file could not be written */
    public static boolean saveCamera(double ms, int gainValue) {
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

    /** Deletes the saved exposure; the code default is in use again. */
    public static void deleteSavedCamera() {
        new java.io.File(CAMERA_FILE).delete();
        exposureMs = DEFAULT_EXPOSURE_MS;
        gain = DEFAULT_GAIN;
        cameraSource = "code default";
    }

    /** The exposure in use and where it comes from, e.g. "3 ms, gain 200 (saved on the robot 2026-12-06 20:50)". */
    public static String getCameraSettingText() {
        return (exposureMs <= 0 ? "automatic" : String.format(java.util.Locale.US, "%.0f ms, gain %d", exposureMs, gain))
                + " (" + cameraSource + ")";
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
    private boolean exposureApplied = false;

    // For telemetry / field measurements
    private final List<HiveTracker.Sighting> lastSightings = new ArrayList<>();
    private double lastFrameT = Double.NaN;
    private double lastLatencyMs = Double.NaN;
    private int framesProcessed = 0;
    private String lastFrameDetail = "no Hive tags";

    public HiveVisionSubsystem(HardwareMap hardwareMap, Alliance alliance) {
        this.alliance = alliance;
        loadSavedCamera();   // a value saved on the robot takes the place of the code default
        WebcamName cam = hardwareMap.tryGet(WebcamName.class, webcamName);
        if (cam == null) {
            aprilTag = null;
            portal = null;
            return;
        }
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
                .build();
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
        if (portal == null || portal.getCameraState() != VisionPortal.CameraState.STREAMING) return false;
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
            exposureApplied = true;   // the start-up setting is not applied on top of this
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
        if (portal != null && portal.getCameraState() == VisionPortal.CameraState.STREAMING) portal.saveNextFrameRaw(name);
    }

    // ---- answers ----

    public boolean isConnected() { return portal != null; }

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
        applyExposureOnce();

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

    @Override
    public void stop() {
        if (portal != null) portal.close();
    }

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
        if (aprilTag != null) aprilTag.setDecimation((float) decimation);
    }

    private void applyExposureOnce() {
        if (exposureApplied || exposureMs <= 0) return;
        try {
            ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
            if (exposure.getMode() != ExposureControl.Mode.Manual) exposure.setMode(ExposureControl.Mode.Manual);
            exposure.setExposure((long) exposureMs, TimeUnit.MILLISECONDS);
            portal.getCameraControl(GainControl.class).setGain(gain);
        } catch (RuntimeException e) {
            // Camera without these controls: keep auto exposure.
        }
        exposureApplied = true;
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
