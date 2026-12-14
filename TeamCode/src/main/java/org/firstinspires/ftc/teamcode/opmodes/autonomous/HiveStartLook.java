package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.subsystems.HiveVisionSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.HiveVisionSubsystem.HiveSide;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * The look at the Hive from the start spot, right after the first volley. Moved here on Dec 10 from
 * RedGardenAutoWithHive (beginStartLook / startLookDone / startCreep / endStartLook) so that Auto Menu can use it;
 * the rules and numbers are the same. The one change: the cell watched is the one given by {@code side} (the cell the
 * turret is aimed at), not always RED_AUDIENCE, so it also works for Blue.
 *
 * The camera watches that cell for START_LOOK_MS after the volley ends, and the answer is "tipped" as soon as:
 *   - the tilt has moved more than START_TILT_CHANGE_DEG from where it was at the start of the look, in two readings
 *     in a row (the start value is the median of the readings in the first START_BASELINE_SEC); or
 *   - the cell's tags have been out of sight for START_TAGS_LOST_SEC with the flywheel below START_LOOK_WHEEL_MAX
 *     (the camera loses the tags while the wheel is fast; after a volley it is below 900 in about 0.8 s).
 * If neither happens by the end of the look the Hive counts as not tipped. With no camera, or a camera that is not
 * delivering pictures (HiveVisionSubsystem.isCameraWorking), there is no wait and the answer is "not tipped".
 *
 * Use: begin() once, then isDone() every loop until it is true, then isTipped(). The caller switches the camera to
 * FAST before the volley and OFF afterwards.
 */
public class HiveStartLook {

    private static final long START_LOOK_MS = 3000;   // Dec 10: 3 s (was 2 s), to catch a slow tip
    private static final double START_BASELINE_SEC = 0.5;
    private static final double START_TILT_CHANGE_DEG = 3.0;
    private static final double START_TAGS_LOST_SEC = 0.6;
    private static final double START_LOOK_WHEEL_MAX = 900;

    private final HiveVisionSubsystem hive;
    private final DoubleSupplier wheelVelocity;
    private final Supplier<HiveSide> side;

    private final ElapsedTime timer = new ElapsedTime();
    private final List<double[]> readings = new ArrayList<>();   // {seconds, tilt}
    private final List<Double> baseReadings = new ArrayList<>();
    private double baseline = Double.NaN;
    private int awayCount = 0, goodFrames = 0, lastFrame = -1;
    private double lastSeenSec = 0, maxChange = 0;
    private boolean tipped = false;
    private boolean done = false;
    private String resultText = "";

    /**
     * @param wheelVelocity the flywheel's current velocity (ticks/s)
     * @param side          the cell to watch, asked when the look begins and on every frame
     */
    public HiveStartLook(HiveVisionSubsystem hive, DoubleSupplier wheelVelocity, Supplier<HiveSide> side) {
        this.hive = hive;
        this.wheelVelocity = wheelVelocity;
        this.side = side;
    }

    public void begin() {
        timer.reset();
        baseReadings.clear();
        readings.clear();
        baseline = Double.NaN;
        awayCount = 0;
        goodFrames = 0;
        lastFrame = hive.getFramesProcessed();
        lastSeenSec = 0;
        maxChange = 0;
        tipped = false;
        done = false;
        resultText = "";
    }

    /** Ask every loop after begin(): true once the look has its answer (see isTipped()). */
    public boolean isDone() {
        if (done) return true;
        if (!hive.isCameraWorking()) {   // not configured, failed to open, or no pictures arriving (Dec 12)
            end(false, "no camera (" + hive.getCameraStatusText() + "): taken as not tipped");
            return true;
        }
        double t = timer.seconds();
        boolean wheelSlow = wheelVelocity.getAsDouble() < START_LOOK_WHEEL_MAX;
        if (!wheelSlow) lastSeenSec = t;   // while the wheel is fast, missing tags mean nothing
        if (hive.getFramesProcessed() != lastFrame) {   // at most one camera frame a loop
            lastFrame = hive.getFramesProcessed();
            double pitch = hive.getLastPitchDeg();
            if (hive.getLastSeenSide() == side.get() && !Double.isNaN(pitch)) {
                goodFrames++;
                lastSeenSec = t;
                readings.add(new double[] {t, pitch});
                if (Double.isNaN(baseline)) {
                    baseReadings.add(pitch);
                    if (t >= START_BASELINE_SEC && baseReadings.size() >= 3) {
                        List<Double> sorted = new ArrayList<>(baseReadings);
                        Collections.sort(sorted);
                        baseline = sorted.get(sorted.size() / 2);
                    }
                } else {
                    double change = Math.abs(pitch - baseline);
                    maxChange = Math.max(maxChange, change);
                    awayCount = change > START_TILT_CHANGE_DEG ? awayCount + 1 : 0;
                }
                RobotLog.dd("HiveAuto", "start look t=%.2f tilt %.1f (%d tags) start value %.1f wheel %.0f",
                        t, pitch, hive.getLastTagCount(), baseline, wheelVelocity.getAsDouble());
            }
        }
        if (awayCount >= 2) {
            end(true, String.format("TIPPING after %.1f s (tilt %.1f deg from its start value %.1f)", t, maxChange, baseline));
            return true;
        }
        double creep = creep(t);   // logged only: as a tip test it was wrong (Dec 9, 23:55)
        if (wheelSlow && t - lastSeenSec >= START_TAGS_LOST_SEC) {
            end(true, String.format("TIPPED after %.1f s (no tags for %.1f s, %d readings before)", t, t - lastSeenSec, goodFrames));
            return true;
        }
        if (t * 1000 >= START_LOOK_MS) {
            end(false, String.format("not tipped (%d readings in %.1f s, tilt moved at most %.1f deg, creep %+.1f deg)",
                    goodFrames, t, maxChange, creep));
            return true;
        }
        return false;
    }

    /** The answer, valid once isDone() is true. */
    public boolean isTipped() { return tipped; }

    /** One line saying what the look found; empty until it is done. */
    public String getResultText() { return resultText; }

    /** Average tilt of the last START_BASELINE_SEC minus the average of the first START_BASELINE_SEC of the look; 0
     *  until the two stretches no longer overlap and each has at least 3 readings. */
    private double creep(double now) {
        if (now < 2 * START_BASELINE_SEC) return 0;
        double first = 0, last = 0;
        int nFirst = 0, nLast = 0;
        for (double[] r : readings) {
            if (r[0] <= START_BASELINE_SEC) { first += r[1]; nFirst++; }
            if (r[0] > now - START_BASELINE_SEC) { last += r[1]; nLast++; }
        }
        return nFirst >= 3 && nLast >= 3 ? last / nLast - first / nFirst : 0;
    }

    private void end(boolean isTipped, String text) {
        tipped = isTipped;
        done = true;
        resultText = "start spot (" + side.get() + "): " + text;
        RobotLog.dd("HiveAuto", "CHECK %s -> %s", resultText, isTipped ? "red wall flower" : "Garden corner");
    }
}
