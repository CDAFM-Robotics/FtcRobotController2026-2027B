package org.firstinspires.ftc.teamcode.subsystems;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.Iterator;
import java.util.List;
import java.util.Map;

/**
 * Decides which cell of our Hive is up, and whether it has settled, from what the camera sees. Pure logic with no FTC
 * classes, so it can be tested off the robot; {@link HiveVisionSubsystem} feeds it camera frames. Times are seconds.
 *
 * Camera only - no ball counting (our partner and opponents can shoot into our Hive too).
 *
 * Evidence, strongest first:
 *  1. SEEN: a cell's tags are visible. Only the RAISED cell's tags can be seen, so a visible cell is the up side.
 *     One tag is enough (part of a cluster is often blocked). Its angle tells moving from settled.
 *  2. ABSENT_AT_LOOK_POSE: the camera is aimed at a cell (turret on target, robot at a checked spot) and sees none of
 *     its tags for absentSec over at least absentFrames frames: that cell is down, so the other one is up. A blocked
 *     view also shows no tags, which is why one empty frame is not enough.
 *  3. TIP_STARTED: the up cell was settled and started moving: it is going down, so the other cell is coming up.
 *  4. TIMING: the tags were lost mid-tilt; after tiltTimeSec the tilt is assumed finished (not confident).
 *
 * Moving vs settled uses only how fast the angle CHANGES (per tag or cluster, over at least rateWindowSec), never the
 * angle itself, so it does not depend on the camera's 45 deg tilt or where the robot views from.
 */
public class HiveTracker {

    public enum Cell {
        AUDIENCE, SCORING;
        public Cell other() { return this == AUDIENCE ? SCORING : AUDIENCE; }
    }

    /** SETTLED = seen and not moving for settleSec. MOVING = tilting. UNKNOWN = not enough recent information. */
    public enum State { UNKNOWN, MOVING, SETTLED }

    public enum Evidence { NONE, SEEN, ABSENT_AT_LOOK_POSE, TIP_STARTED, TIMING }

    /** One tag or one (possibly partial) cluster of our Hive seen in a frame. */
    public static class Sighting {
        public final Cell cell;
        public final String source;   // e.g. "id34" or "RED AUDIENCE": angle changes are compared per source
        public final int tags;        // tags this sighting stands for (1 for a single tag)
        public final double pitchDeg; // NaN when the pose is unknown

        public Sighting(Cell cell, String source, int tags, double pitchDeg) {
            this.cell = cell;
            this.source = source;
            this.tags = Math.max(1, tags);
            this.pitchDeg = pitchDeg;
        }
    }

    // Tunables (HiveVisionSubsystem copies its Panels values in every loop).
    public double rateWindowSec = 0.4;        // angle change measured over at least this long
    public double settleRateDegPerSec = 5.0;  // slower than this = not moving (2 deg per 0.4 s)
    public double settleSec = 0.25;           // still this long = SETTLED
    public double maxPairGapSec = 1.0;        // samples further apart than this are not compared
    public int confirmSamples = 2;            // frames in a row needed to change the side
    public double absentSec = 0.75;           // no tags this long while aimed at a cell = that cell is down
    public int absentFrames = 2;              // ... and over at least this many processed frames
    public double tiltTimeSec = 3.5;          // one full tilt
    public double staleSec = 1.5;             // evidence older than this is not confident

    private Cell target = null;
    private State state = State.UNKNOWN;
    private Evidence evidence = Evidence.NONE;
    private double evidenceT = Double.NaN;
    private int sideChanges = 0;

    private Cell pendingCell = null;
    private int pendingCount = 0;

    private Cell seenCell = null;
    private double lastSeenT = Double.NaN;
    private int lastTags = 0;
    private double lastRate = Double.NaN;
    private double stillSince = Double.NaN;
    private double moveStartT = Double.NaN;
    private boolean tippingAway = false;

    private Cell absentCell = null;
    private double absentSince = Double.NaN;
    private int absentCount = 0;

    private final Map<String, ArrayDeque<double[]>> history = new HashMap<>();   // source -> {t, pitch}

    public void reset() {
        target = null; state = State.UNKNOWN; evidence = Evidence.NONE; evidenceT = Double.NaN; sideChanges = 0;
        pendingCell = null; pendingCount = 0;
        seenCell = null; lastSeenT = Double.NaN; lastTags = 0; lastRate = Double.NaN;
        stillSince = Double.NaN; moveStartT = Double.NaN; tippingAway = false;
        absentCell = null; absentSince = Double.NaN; absentCount = 0;
        history.clear();
    }

    /**
     * One processed camera frame (an empty list = a frame with none of our tags).
     * @param looking  the camera is aimed at {@code lookCell} (turret on target, robot at a checked spot)
     * @param lookCell the cell the camera is aimed at, or null
     */
    public void addFrame(double t, List<Sighting> sightings, boolean looking, Cell lookCell) {
        int audience = 0, scoring = 0;
        for (Sighting s : sightings) {
            if (s.cell == Cell.AUDIENCE) audience += s.tags; else scoring += s.tags;
        }
        Cell visible = null;
        if (audience > 0 && scoring > 0) {
            visible = audience > scoring ? Cell.AUDIENCE : scoring > audience ? Cell.SCORING
                    : (target != null ? target : Cell.AUDIENCE);
        } else if (audience > 0) {
            visible = Cell.AUDIENCE;
        } else if (scoring > 0) {
            visible = Cell.SCORING;
        }

        double[] rate = rateOf(t, sightings, visible);   // {rate, pair start} or null
        if (visible != null) {
            seen(t, visible, visible == Cell.AUDIENCE ? audience : scoring, rate);
        }

        if (looking && lookCell != null && visible == null) {
            if (absentCell != lookCell || Double.isNaN(absentSince)) {
                absentCell = lookCell;
                absentSince = t;
                absentCount = 1;
            } else {
                absentCount++;
            }
            if (absentCount >= absentFrames && t - absentSince >= absentSec) {
                setTarget(lookCell.other());
                tippingAway = false;
                if (state == State.SETTLED) state = State.UNKNOWN;   // known up side, not seen settled from here
                setEvidence(Evidence.ABSENT_AT_LOOK_POSE, t);
            }
        } else {
            absentSince = Double.NaN;
            absentCount = 0;
        }
        predict(t);
    }

    /** Call every loop, also when no frame arrived, so timing-based answers stay current. */
    public void predict(double t) {
        boolean stale = Double.isNaN(lastSeenT) || t - lastSeenT > staleSec;
        if (stale && !Double.isNaN(moveStartT) && t >= moveStartT + tiltTimeSec && state == State.MOVING) {
            // Lost the tags mid-tilt and the tilt time has passed: assume it finished (not seen, so not "ready").
            if (evidence == Evidence.SEEN || evidence == Evidence.TIP_STARTED) {
                evidence = Evidence.TIMING;   // keep evidenceT: the prediction is as old as its last sighting
            }
            state = State.UNKNOWN;
            tippingAway = false;
        }
    }

    private void seen(double t, Cell c, int tags, double[] rate) {
        lastSeenT = t;
        seenCell = c;
        lastTags = tags;
        lastRate = rate == null ? Double.NaN : rate[0];
        boolean moving = rate != null && rate[0] > settleRateDegPerSec;
        boolean still = rate != null && !moving;

        if (tippingAway) {
            if (c != target) {
                // Still seeing the cell that started going down. If it holds still again, it never tipped.
                if (still) {
                    if (Double.isNaN(stillSince)) stillSince = rate[1];
                    if (t - stillSince >= settleSec) {
                        tippingAway = false;
                        setTarget(c);
                        state = State.SETTLED;
                        moveStartT = Double.NaN;
                        setEvidence(Evidence.SEEN, t);
                    }
                } else {
                    stillSince = Double.NaN;
                }
                return;
            }
            tippingAway = false;   // the cell we expected to come up is visible
        }

        if (c != target) {
            if (c == pendingCell) pendingCount++; else { pendingCell = c; pendingCount = 1; }
            if (target != null && pendingCount < confirmSamples) return;   // wait for agreement
            setTarget(c);
            state = State.UNKNOWN;
            stillSince = Double.NaN;
        } else {
            pendingCell = null;
            pendingCount = 0;
        }

        setEvidence(Evidence.SEEN, t);
        if (moving) {
            stillSince = Double.NaN;
            if (state == State.SETTLED) {
                // The up cell was settled and is moving now: it is going down, the other cell is coming up.
                tippingAway = true;
                moveStartT = t;
                state = State.MOVING;
                setTarget(c.other());
                setEvidence(Evidence.TIP_STARTED, t);
                return;
            }
            state = State.MOVING;
            if (Double.isNaN(moveStartT)) moveStartT = t;
        } else if (still) {
            if (Double.isNaN(stillSince)) stillSince = rate[1];
            if (t - stillSince >= settleSec) {
                state = State.SETTLED;
                moveStartT = Double.NaN;
            }
        }
    }

    /** Median angle rate of the visible cell's sources against their samples at least rateWindowSec old. */
    private double[] rateOf(double t, List<Sighting> sightings, Cell visible) {
        List<Double> rates = new ArrayList<>();
        double pairStart = Double.NaN;
        for (Sighting s : sightings) {
            if (Double.isNaN(s.pitchDeg)) continue;
            ArrayDeque<double[]> h = history.get(s.source);
            if (h == null) { h = new ArrayDeque<>(); history.put(s.source, h); }
            if (s.cell == visible) {
                double[] ref = null;
                for (double[] p : h) {   // oldest first: keep the newest sample that is old enough
                    double age = t - p[0];
                    if (age >= rateWindowSec && age <= maxPairGapSec) ref = p;
                }
                if (ref != null) {
                    rates.add(Math.abs(s.pitchDeg - ref[1]) / (t - ref[0]));
                    pairStart = Double.isNaN(pairStart) ? ref[0] : Math.min(pairStart, ref[0]);
                }
            }
            h.addLast(new double[]{t, s.pitchDeg});
        }
        for (Iterator<Map.Entry<String, ArrayDeque<double[]>>> it = history.entrySet().iterator(); it.hasNext(); ) {
            ArrayDeque<double[]> h = it.next().getValue();
            while (!h.isEmpty() && t - h.peekFirst()[0] > maxPairGapSec) h.removeFirst();
            if (h.isEmpty()) it.remove();
        }
        if (rates.isEmpty()) return null;
        Collections.sort(rates);
        int n = rates.size();
        double median = n % 2 == 1 ? rates.get(n / 2) : (rates.get(n / 2 - 1) + rates.get(n / 2)) / 2;
        return new double[]{median, pairStart};
    }

    private void setTarget(Cell c) {
        if (c != target) {
            target = c;
            sideChanges++;
        }
        pendingCell = null;
        pendingCount = 0;
    }

    private void setEvidence(Evidence e, double t) {
        evidence = e;
        evidenceT = t;
    }

    // ---- answers ----

    /** The cell that is up, or coming up while tilting. Null until there is any evidence. */
    public Cell getTarget() { return target; }
    public State getState() { return state; }
    public Evidence getEvidence() { return evidence; }
    public int getSideChanges() { return sideChanges; }
    public boolean isTippingAway() { return tippingAway; }
    public Cell getSeenCell() { return seenCell; }
    public int getLastTags() { return lastTags; }
    public double getLastRateDegPerSec() { return lastRate; }

    /** Settled, seen recently, and the seen cell is the target. */
    public boolean isReadyToShoot(double t) {
        return state == State.SETTLED && seenCell == target && target != null
                && !Double.isNaN(lastSeenT) && t - lastSeenT <= staleSec;
    }

    /** 0 when settled, a countdown while tilting, NaN when unknown. */
    public double getSecUntilSettled(double t) {
        if (state == State.SETTLED) return 0;
        if (!Double.isNaN(moveStartT)) return Math.max(0, moveStartT + tiltTimeSec - t);
        return Double.NaN;
    }

    public boolean isConfident(double t) {
        boolean strong = evidence == Evidence.SEEN || evidence == Evidence.ABSENT_AT_LOOK_POSE
                || evidence == Evidence.TIP_STARTED;
        return strong && !Double.isNaN(evidenceT) && t - evidenceT <= staleSec;
    }

    public double getSecSinceSeen(double t) { return Double.isNaN(lastSeenT) ? Double.POSITIVE_INFINITY : t - lastSeenT; }

    /** How long the aimed-at cell has shown no tags (0 when it shows tags or the camera is not aimed). */
    public double getNoTagsSec(double t) { return Double.isNaN(absentSince) ? 0 : t - absentSince; }
    public int getNoTagsFrames() { return absentCount; }
}
