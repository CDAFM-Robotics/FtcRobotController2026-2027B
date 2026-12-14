package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.subsystems.HiveVisionSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.HiveVisionSubsystem.HiveSide;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

/**
 * A one-second look that answers "is the cell the turret is aimed at UP and holding still, so that we may shoot into
 * it?". Dec 10, for Garden Side Only's last volley and for the Flower routine's wait for a tip. It is the corner look of RedGardenAutoWithHive (startConfirm /
 * updateConfirm / confirmDrift, written Dec 6-9 and no longer used there), with the same rules and numbers.
 *
 * The answer is "up" only when the cell's tags are in at least 80 % of the frames AND their tilt does not drift by
 * more than HIVE_STEADY_DEG over the look. No tags, too few frames, or a tilt that is changing (the Hive is tipping):
 * not up. With no camera there is no look and the answer is "up", so a robot without a camera still shoots.
 *
 * The camera cannot read the tags while the flywheel spins (Dec 9, 20:41): look with the wheel at rest, the turret
 * on target and the camera already in FAST.
 *
 * Use: begin() once, then isDone() every loop until it is true, then isUp(). begin() again starts a new look.
 */
public class HiveUpLook {

    private static final double LOOK_SEC = 1.0;
    /** The first part of the look is not counted: a frame taken before it started may still be on its way. */
    private static final double SKIP_SEC = 0.2;
    /** Holding still = the average tilt of the last third of the readings is within this of the first third's (deg). */
    private static final double HIVE_STEADY_DEG = 1.0;
    /** Readings this far apart (deg) end the look at once as "moving". */
    private static final double HIVE_JUMP_DEG = 3.0;
    /** Fewest counted frames for an answer, and the share of them that must show the cell's tags. */
    private static final int MIN_FRAMES = 5;
    private static final double MIN_SHARE = 0.8;

    private final HiveVisionSubsystem hive;
    private final Supplier<HiveSide> aimedAt;
    private final String label;

    private final ElapsedTime timer = new ElapsedTime();
    private final List<Double> pitches = new ArrayList<>();
    private HiveSide side;
    private int lastFrame, frames, hits;
    private double minPitch, maxPitch;
    // One reading more than HIVE_JUMP_DEG from the one before is set aside (Dec 9: a single frame read -45.5 deg
    // between readings of 22-23). Only when the next one is also away from the last good one is it "moving".
    private double oddPitch = Double.NaN;
    private boolean jumped;
    private boolean done = false, up = false;
    private String resultText = "";

    /**
     * @param aimedAt the cell the turret is aimed at, asked once when the look begins
     * @param label   what the look is for, to start its result line with (e.g. "last volley")
     */
    public HiveUpLook(HiveVisionSubsystem hive, Supplier<HiveSide> aimedAt, String label) {
        this.hive = hive;
        this.aimedAt = aimedAt;
        this.label = label;
    }

    public void begin() {
        side = aimedAt.get();
        timer.reset();
        lastFrame = hive.getFramesProcessed();
        frames = 0;
        hits = 0;
        minPitch = Double.POSITIVE_INFINITY;
        maxPitch = Double.NEGATIVE_INFINITY;
        pitches.clear();
        oddPitch = Double.NaN;
        jumped = false;
        done = false;
        up = false;
        resultText = "";
    }

    /** Ask every loop after begin(): true once the look has its answer (see isUp()). */
    public boolean isDone() {
        if (done) return true;
        if (!hive.isCameraWorking()) return end(true, "no camera (" + hive.getCameraStatusText() + "): taken as up");

        double t = timer.seconds();
        if (t >= SKIP_SEC && hive.getFramesProcessed() != lastFrame) {   // at most one camera frame a loop
            frames++;
            double pitch = hive.getLastPitchDeg();
            if (hive.getLastSeenSide() == side && !Double.isNaN(pitch)) {
                hits++;
                boolean farFromLast = !pitches.isEmpty() && Math.abs(pitch - pitches.get(pitches.size() - 1)) > HIVE_JUMP_DEG;
                if (farFromLast && Double.isNaN(oddPitch)) {
                    oddPitch = pitch;             // one odd reading: set aside, wait for the next
                } else if (farFromLast) {
                    jumped = true;                // two in a row away from the last good one: it is moving
                    maxPitch = Math.max(maxPitch, pitch);
                    minPitch = Math.min(minPitch, pitch);
                } else {
                    oddPitch = Double.NaN;
                    minPitch = Math.min(minPitch, pitch);
                    maxPitch = Math.max(maxPitch, pitch);
                    pitches.add(pitch);
                }
                RobotLog.dd("HiveAuto", "up look t=%.2f tilt %.1f (%d tags)", t, pitch, hive.getLastTagCount());
            }
        }
        lastFrame = hive.getFramesProcessed();
        double swing = hits > 0 && maxPitch >= minPitch ? maxPitch - minPitch : 0;
        double drift = drift();

        if (jumped || swing > HIVE_JUMP_DEG) {   // tipping fast: no need to watch any longer
            return end(false, String.format("MOVING (tilt changed %.1f deg in %.1f s)", swing, t));
        }
        if (t >= 0.5 && frames >= MIN_FRAMES && hits == 0) {
            return end(false, String.format("not up (no tags in %d frames)", frames));
        }
        if (t < LOOK_SEC) return false;
        if (frames < MIN_FRAMES) return end(false, String.format("unknown (only %d camera frames in %.1f s)", frames, t));
        if (hits < MIN_SHARE * frames) return end(false, String.format("not sure (tags in %d of %d frames)", hits, frames));
        if (Math.abs(drift) > HIVE_STEADY_DEG) return end(false, String.format("MOVING (tilt drifted %+.1f deg in %.1f s)", drift, t));
        return end(true, String.format("UP and still (tags in %d of %d frames, tilt drift %+.1f deg, jitter %.1f deg)",
                hits, frames, drift, swing));
    }

    /** The answer, valid once isDone() is true: true = shoot. */
    public boolean isUp() { return up; }

    /** One line saying what the look found; empty until it is done. */
    public String getResultText() { return resultText; }

    /** Average of the last third of the readings minus the average of the first third: takes out the frame-to-frame
     *  jitter, so only a real, steady change is left. */
    private double drift() {
        int n = pitches.size();
        if (n < 3) return 0;
        int third = Math.max(1, n / 3);
        double first = 0, last = 0;
        for (int i = 0; i < third; i++) {
            first += pitches.get(i);
            last += pitches.get(n - 1 - i);
        }
        return (last - first) / third;
    }

    private boolean end(boolean isUp, String text) {
        up = isUp;
        done = true;
        resultText = label + " (" + side + "): " + text;
        RobotLog.dd("HiveAuto", "CHECK %s", resultText);
        return true;
    }
}
