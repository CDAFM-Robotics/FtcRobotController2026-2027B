package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.cdarobotics.cdalib.subsystems.Subsystem;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.PoseStorage.Alliance;
import org.firstinspires.ftc.teamcode.util.ShotVelocityMap;

/**
 * Picks our alliance's up-facing HIVE CELL and sets launcher velocity from the distance to it. The bot 1.0 aim (robot
 * turns itself to face the CELL while gp2 X is held) was removed Nov 21 2026; bot 1.5 aims with a turret instead.
 *
 * Field (Pedro inches; Red wall x = 0, audience wall y = 0). From the BIOBUZZ manual (Section 9, TU06): the HIVE
 * Structure is at the field center, the red and blue HIVES are 25.5 in apart center to center (red toward the red
 * wall), and the up CELL's opening faces outward (toward the audience wall or the far wall), centered ~59.6 in above
 * the tiles. The opening's x/y below are worked out from the manual's figures (~+/-2 in).
 *
 * We always target the CELL on the robot's half of the field (audience or far side, from the pose); nothing reads the
 * camera and no button selects it.
 *
 * Robot (bot 1.5, Pollen only): the Pollen launcher rides a turret. getTurretTargetDeg() is the turret angle that points
 * Pollen at the CELL from the launcher center (launcherOffsetX / launcherOffsetY from the robot center), in the
 * TurretSubsystem convention: 0 = mechanical zero (shot direction there = turretZeroDirectionDeg), + = counterclockwise. Set the launcher offsets
 * from the bot 1.5 CAD. The shot is assumed to leave along a line through that point.
 *
 * Velocity: the base target comes from a table of (distance from the turret pivot to the CELL ->
 * ticks/s), linear between points and flat past the ends (measured Nov 18). Without a known pose the base velocity
 * is NaN and LauncherSubsystem falls back to its fixed default.
 */
@Configurable
public class AutoAimSubsystem extends Subsystem {

    // CELL opening centers (x of each HIVE, y of each CELL side)
    // From the manual's figures (field centre 70.75 -/+ 12.75). The same x serves both CELLS of a HIVE.
    // Dec 5: 56.5 / 85.0 (and 56.0 / 85.5) were tried while shooting at the Red Garden CELL and put back the same day.
    public static double redHiveX = 58.0;
    public static double blueHiveX = 83.5;
    // Dec 6: back to the manual's figures (9-8, 9-10). The opening is the outer end face of the raised CELL, tipped
    // 30 deg; its middle is 15.75 in from the field centre (70.75). Dec 1 to Dec 6 these were 53.42 / 88.08, from a
    // field measurement of the audience CELL (45.67 + 7.75) and its mirror.
    public static double audienceCellY = 55.0;
    public static double farCellY = 86.5;

    // Launcher center offset from the robot center, in INCHES, in the ROBOT frame:
    //   +launcherOffsetX = toward the robot's FRONT (the direction it faces),
    //   +launcherOffsetY = toward the robot's LEFT.
    // The shot is assumed to leave along a line through this point. Set these from the bot 1.5 CAD.
    public static final double launcherOffsetX = -4.169;   // 105.9 mm behind robot center
    public static final double launcherOffsetY =  3.091;   // 78.5 mm left of robot center

    // Direction the SHOT leaves at turret 0 (mechanical zero, cord untwisted), in degrees counterclockwise from the
    // robot's front: 0 = front, -90 = right side, 90 = left side, 180 = rear. Nov 27: -90 aimed 90 deg left. 180 was
    // tried after a "180 deg off" report, but that run had started in the wrong half-turn (see
    // ThroughBoreTurretAngleSource's saved home), so it is back to 0. This only describes the launcher; it never
    // moves the travel limits, which stay centred on mechanical zero to protect the cord.
    public static double turretZeroDirectionDeg = 0;

    // No-aim zone: the centre two rows of tiles (3rd and 4th from the audience wall). From there a shot cannot reach
    // either CELL, because both openings face away from the robot. Field is 141.5 in = 6 tiles of 23.58 in, so the
    // two centre rows run from y = 47.17 to y = 94.33, at any x. Judged by the robot's centre.
    public static double noAimZoneMinY = 47.17;
    public static double noAimZoneMaxY = 94.33;

    // 2D shot map: flywheel velocity by where the launcher is relative to the CELL. Each row is one measured shot:
    //   { dx, dy, velocity }
    //   dx (in) = how far the launcher is from the CELL toward OUR alliance wall (negative = toward the field centre),
    //   dy (in) = how far the launcher is straight out in front of the CELL opening,
    //   velocity = flywheel target in ticks/s that scored from there.
    // Defined that way the same rows serve both alliances and both CELLS (see getShotDx / getShotDy).
    // Rows come from the "Shooter Velocity Tuner" OpMode, which appends them to /sdcard/FIRST/shot_map.csv.
    // Measured Dec 9 2026 with the Shooter Velocity Tuner on bot 1.5 at the Red audience CELL, after the new hood was
    // taken off and the old hood put back: two rows from the night (01:03, 01:38) and eight from the morning
    // (11:36-12:34), from /sdcard/FIRST/shot_map.csv (copy: doc/shot-map/shot_map_2026-12-09.csv). Belt 0.65, battery
    // 11.7-13.2 V. Not used: the 1210 saved at the straight-on far spot at 11:49, which was the Dec 7 map value
    // saved unchanged; the 1340 saved there at 11:53 is the tuned one.
    // All earlier tuning is commented out below because the hood changed. Tables before Dec 7: see git history.
    public static final double[][] SHOT_MAP_POINTS = {
            // dx,     dy,    velocity     distance (in), field x, y
            { 43.26, 37.76, 1350 },   // 57.4  10.6, 14.2  alliance-wall side, far (Dec 9, 01:03)
            { 32.96, 34.37, 1320 },   // 47.6  20.8, 23.6  alliance-wall side (Dec 9, 01:38)
            { 26.50, 50.61, 1360 },   // 57.1  34.7,  8.5  Red Garden start spot
            { 26.33, 42.89, 1330 },   // 50.3  34.8, 16.2  alliance-wall side
            { 21.78, 35.99, 1310 },   // 42.1  39.7, 22.9  alliance-wall side, close (turret not settled when saved)
            {  3.03, 52.88, 1340 },   // 53.0  58.5,  6.0  straight on, far (turret not settled when saved)
            { -3.20, 37.39, 1290 },   // 37.5  57.2, 20.9  straight on, close
            {-29.80, 45.16, 1350 },   // 54.1  83.6, 12.9  field-centre side, far
            {-26.63, 35.99, 1320 },   // 44.8  80.7, 22.4  field-centre side
            {-16.64, 30.79, 1270 },   // 35.0  70.9, 27.9  field-centre side, close
            // Dec 7 2026 table (00:01-01:22, one ball at a time, belt 0.65), commented out Dec 9: hood changed since.
            // { 39.02, 43.96, 1290 },   // 58.8  14.7, 14.0  alliance-wall side, far (near the Garden pickup corner)
            // { 28.69, 37.00, 1260 },   // 46.8  24.9, 20.7  alliance-wall side
            // { 21.40, 31.95, 1180 },   // 38.5  32.3, 26.0  alliance-wall side, close
            // {  3.44, 52.97, 1210 },   // 53.1  51.1,  5.9  straight on, far
            // {  0.78, 42.34, 1210 },   // 42.3  54.0, 16.8  straight on
            // { -1.37, 35.29, 1180 },   // 35.3  56.5, 24.0  straight on, close
            // {-29.45, 47.52, 1260 },   // 55.9  83.6, 11.0  field-centre side, far
            // {-22.16, 38.68, 1240 },   // 44.6  77.2, 20.6  field-centre side (turret not settled when saved)
            // {-19.33, 33.32, 1180 },   // 38.5  74.7, 26.1  field-centre side, close
            // { 26.29, 50.39, 1260 },   // 56.8  35.0,  8.6  Red Garden start spot
    };
    private static final ShotVelocityMap shotMap = new ShotVelocityMap(SHOT_MAP_POINTS);
    // Every shot-map speed is multiplied by this. 1.0 = the map as measured (the Dec 9 rows above). Change it
    // in Panels.
    public static double shotMapScale = 1.0;
    // Global adjustment in ticks/s, added to every shot-map speed after the scale: speed = map * shotMapScale +
    // shotMapOffset. Use it to move the whole table up or down by a set amount. 0 = the map as measured (the Dec 9
    // rows above). Change it in Panels.
    public static double shotMapOffset = 0;

    // Fallback while SHOT_MAP_POINTS is empty:
    // Distance (in) -> velocity (ticks/s) table, 5 points, flat past the ends. Edit live in Panels.
    // TODO: NOT tuned for bot 1.5 yet. These numbers were measured Nov 18 2026 on bot 1.0 (Red audience CELL; same
    // speed straight or angled). Re-measure on bot 1.5 and replace them.
    public static double dist1 = 33, dist2 = 44, dist3 = 50, dist4 = 55, dist5 = 60;
    public static double pollenVel1 = 1300, pollenVel2 = 1320, pollenVel3 = 1340, pollenVel4 = 1380, pollenVel5 = 1440;

    // ---- Shoot while moving (added Dec 10 2026) ----
    // A ball fired from a moving robot keeps the robot's velocity, so aiming straight at the CELL misses by
    // (robot speed x flight time): about 23 in for a robot crossing at 40 in/s from 50 in away. With this on, the aim
    // and the flywheel speed are worked out for a VIRTUAL launcher position: where the launcher is, moved on by its
    // velocity times the flight time. Aiming from there at the CELL points the turret back against the motion by
    // just the amount the ball will drift, and the shot map is read at that position, so driving toward the CELL
    // gets the speed of a closer shot. Which CELL is targeted and the no-aim zone still go by the real position.
    //
    // There are exactly two controls:
    //  1. SHOOT_WHILE_MOVING below: set here in the source and compiled in (final, so it is not in Panels). false =
    //     the feature does not exist: the aim is exactly what it was before Dec 10, whatever an OpMode calls.
    //  2. setMovingCompensationEnabled(boolean): called by an OpMode, at any time, to turn the compensation off and
    //     on again while it runs. Every OpMode starts with it on.
    // Dec 10: true for the first field test of the feature. NOT yet tested with balls.
    public static final boolean SHOOT_WHILE_MOVING = true;
    // Horizontal speed of the ball in flight, inches per second; flight time = distance / this. 87 comes from the
    // Dec 5 trajectory model (launch 0.40 m up at 65 deg, into the opening about 1.5 m up, on the way down), which
    // gives 2.19-2.26 m/s over 35-57 in. NOT measured. Tune it with live shots: balls landing behind the direction
    // of travel means the lead is too small, so lower this.
    public static double ballSpeedInPerSec = 87;
    // Extra time, on top of the flight, between working out the aim and the ball leaving (the turret answers about
    // 0.1 s late; the ball also takes time through the shooter). 0 until measured.
    public static double releaseLatencySec = 0.0;
    // Slower than BOTH of these, the robot counts as standing still and nothing is compensated, so sensor noise on
    // a parked robot cannot move the aim.
    public static double movingMinSpeedInPerSec = 3;
    public static double movingMinTurnDegPerSec = 10;
    public static double movingVelocityFilter = 0.5;   // smoothing of the measured velocity: 0 = none, toward 1 = heavier
    public static double movingMaxLeadIn = 30;         // the virtual launcher is never moved farther than this

    private boolean movingCompensationEnabled = true;  // the OpMode's own switch; see setMovingCompensationEnabled
    private double filteredVx = 0, filteredVy = 0, filteredOmega = 0;
    private boolean velocityFilterStarted = false;
    private double leadX = 0, leadY = 0, leadHeading = 0;   // this loop's shift of the launcher (in) and of the heading (rad)
    private long leadNs = 0;                                 // when they were worked out; 0 = never
    private final StringBuilder leadLog = new StringBuilder(120);
    public static boolean logLead = false;   // one ShotLead line per loop. Dec 11: log off for loop speed; put back to bring the log back (set true)

    /**
     * The OpMode's switch for shoot-while-moving: false turns the compensation off until it is set true again, and
     * can be called at any time while the OpMode runs. It only matters when the feature is compiled in
     * ({@link #SHOOT_WHILE_MOVING} = true); otherwise there is never any compensation. Starts true.
     */
    public void setMovingCompensationEnabled(boolean enabled) {
        movingCompensationEnabled = enabled;
        if (!enabled) { leadX = 0; leadY = 0; leadHeading = 0; }
    }

    public boolean isMovingCompensationEnabled() { return movingCompensationEnabled; }

    /** Both switches on, the pose known and the robot moving fast enough that the aim is being shifted right now. */
    public boolean isMovingCompensationActive() {
        if (!SHOOT_WHILE_MOVING || !movingCompensationEnabled || !isAvailable()) return false;
        refreshLead();
        return leadX != 0 || leadY != 0 || leadHeading != 0;
    }

    /** How far the virtual launcher is from the real one (in); 0 when not compensating. */
    public double getMovingLeadIn() { refreshLead(); return Math.hypot(leadX, leadY); }

    /** Works out this loop's lead from the pose source's velocity. Called from update(). */
    private void computeLead(boolean filter) {
        leadNs = System.nanoTime();
        leadX = 0; leadY = 0; leadHeading = 0;
        if (!SHOOT_WHILE_MOVING || !movingCompensationEnabled || !isAvailable()) { velocityFilterStarted = false; return; }

        double vx = pose.getVelocityX(), vy = pose.getVelocityY(), omega = pose.getHeadingVelocity();
        if (Double.isNaN(vx) || Double.isNaN(vy) || Double.isNaN(omega)) return;
        if (filter) {
            double a = velocityFilterStarted ? Math.max(0, Math.min(0.95, movingVelocityFilter)) : 0;
            filteredVx = a * filteredVx + (1 - a) * vx;
            filteredVy = a * filteredVy + (1 - a) * vy;
            filteredOmega = a * filteredOmega + (1 - a) * omega;
            velocityFilterStarted = true;
            vx = filteredVx; vy = filteredVy; omega = filteredOmega;
        }
        if (Math.hypot(vx, vy) < movingMinSpeedInPerSec && Math.abs(Math.toDegrees(omega)) < movingMinTurnDegPerSec) return;

        // The launcher sits off the robot's centre, so turning moves it too: v = v_robot + omega x r.
        double rx = pivotX() - pose.getX(), ry = pivotY() - pose.getY();
        double vlx = vx - omega * ry, vly = vy + omega * rx;

        double ballSpeed = Math.max(20, ballSpeedInPerSec);
        double px = pivotX(), py = pivotY(), lx = 0, ly = 0;
        for (int pass = 0; pass < 2; pass++) {   // the flight time depends on the distance from the shifted position
            double t = Math.hypot(getTargetX() - (px + lx), getTargetY() - (py + ly)) / ballSpeed + releaseLatencySec;
            lx = vlx * t;
            ly = vly * t;
            double len = Math.hypot(lx, ly);
            if (len > movingMaxLeadIn && len > 0) { lx *= movingMaxLeadIn / len; ly *= movingMaxLeadIn / len; }
        }
        leadX = lx;
        leadY = ly;
        leadHeading = omega * releaseLatencySec;

        if (logLead) {
            leadLog.setLength(0);
            leadLog.append("t_ms=").append(leadNs / 1_000_000L)
                   .append(" vx=").append(Math.round(vx * 10) / 10.0).append(" vy=").append(Math.round(vy * 10) / 10.0)
                   .append(" omega_deg=").append(Math.round(Math.toDegrees(omega) * 10) / 10.0)
                   .append(" lead_x=").append(Math.round(lx * 10) / 10.0).append(" lead_y=").append(Math.round(ly * 10) / 10.0)
                   .append(" aim_shift_deg=").append(Math.round(getMovingAimShiftDeg() * 10) / 10.0);
            android.util.Log.d("ShotLead", leadLog.toString());
        }
    }

    /** Uses update()'s lead; if update() is not being called (or not yet), works one out from the raw velocity. */
    private void refreshLead() {
        if (leadNs == 0 || System.nanoTime() - leadNs > 200_000_000L) computeLead(false);
    }

    /** How many degrees the compensation is turning the aim (+ = counterclockwise); 0 when not compensating. */
    public double getMovingAimShiftDeg() {
        if (leadX == 0 && leadY == 0 && leadHeading == 0) return 0;
        double direct = Math.atan2(getTargetY() - pivotY(), getTargetX() - pivotX());
        double shifted = Math.atan2(getTargetY() - (pivotY() + leadY), getTargetX() - (pivotX() + leadX)) - leadHeading;
        double d = Math.toDegrees(shifted - direct) % 360.0;
        if (d > 180) d -= 360;
        if (d <= -180) d += 360;
        return d;
    }

    /** Launcher x to aim and pick the speed from: the real one, moved on by the lead while shooting on the move. */
    private double aimPivotX() { refreshLead(); return pivotX() + leadX; }
    private double aimPivotY() { refreshLead(); return pivotY() + leadY; }

    public enum CellSide { AUDIENCE, FAR }

    private final PoseSource pose;

    /**
     * @param pose field pose + alliance source: {@link LocalizerSubsystem} in TeleOp, {@link FollowerPoseSource} (the
     *             Pedro Follower) in autonomous.
     */
    public AutoAimSubsystem(PoseSource pose) {
        this.pose = pose;
    }

    /**
     * The CELL we aim at: whichever of our two is on the robot's half of the field. The two CELLS sit at audienceCellY
     * and farCellY, so the boundary is halfway between them - a robot nearer the audience wall targets the audience
     * CELL, otherwise the far CELL. Picked from the pose every loop; no driver input selects it.
     */
    public CellSide getTargetCell() {
        return pose.getY() < (audienceCellY + farCellY) / 2 ? CellSide.AUDIENCE : CellSide.FAR;
    }

    public boolean isAvailable() { return pose.isPoseKnown(); }

    /** Pose known and the robot's centre is in the centre two tile rows, where neither CELL can be reached. */
    public boolean isInNoAimZone() {
        return isAvailable() && pose.getY() > noAimZoneMinY && pose.getY() < noAimZoneMaxY;
    }

    public double getTargetX() { return pose.getAlliance() == Alliance.BLUE ? blueHiveX : redHiveX; }
    public double getTargetY() { return getTargetCell() == CellSide.AUDIENCE ? audienceCellY : farCellY; }

    /** Launcher center x on the field (in): the robot-frame offset rotated by heading onto the pose. */
    private double pivotX() {
        double h = pose.getHeading();
        return pose.getX() + launcherOffsetX * Math.cos(h) - launcherOffsetY * Math.sin(h);
    }

    /** Launcher center y on the field (in). */
    private double pivotY() {
        double h = pose.getHeading();
        return pose.getY() + launcherOffsetX * Math.sin(h) + launcherOffsetY * Math.cos(h);
    }

    /** Distance (in) from the turret pivot to the CELL, at the robot's current pose. */
    public double getPollenDistance() {
        return Math.hypot(getTargetX() - aimPivotX(), getTargetY() - aimPivotY());
    }

    /**
     * Turret angle (deg, -180..180) that points Pollen at the CELL; NaN when the pose is not known. The turret's 0
     * direction on the field is heading + turretZeroDirectionDeg, so turret = bearing - heading - turretZeroDirectionDeg.
     * Pass it to TurretSubsystem.setAimDeg, which picks the equivalent angle (+/- 360) inside the turret's travel.
     */
    public double getTurretTargetDeg() {
        if (!isAvailable()) return Double.NaN;
        double bearing = Math.atan2(getTargetY() - aimPivotY(), getTargetX() - aimPivotX());
        double deg = Math.toDegrees(bearing - pose.getHeading() - leadHeading) - turretZeroDirectionDeg;
        deg %= 360.0;
        if (deg > 180) deg -= 360;
        if (deg <= -180) deg += 360;
        return deg;
    }

    /** True when some equivalent of the aim angle (+/- k*360) is inside the turret's travel. Always, with >= 360 travel. */
    public boolean isTurretTargetInRange() {
        double t = getTurretTargetDeg();
        if (Double.isNaN(t)) return false;
        for (int k = -3; k <= 3; k++) {
            double c = t + 360.0 * k;
            if (c >= TurretSubsystem.minAngleDeg && c <= TurretSubsystem.maxAngleDeg) return true;
        }
        return false;
    }

    /**
     * Launcher position relative to the CELL, toward our own alliance wall (in). Red's wall is x = 0, so for Red this
     * is targetX - launcherX; Blue is the mirror image. NaN when the pose is not known.
     */
    public double getShotDx() {
        if (!isAvailable()) return Double.NaN;
        double d = aimPivotX() - getTargetX();
        return pose.getAlliance() == Alliance.BLUE ? d : -d;
    }

    /**
     * Launcher position relative to the CELL, straight out of its opening (in). The audience CELL opens toward the
     * audience wall (y = 0) and the far CELL toward the far wall. NaN when the pose is not known.
     */
    public double getShotDy() {
        if (!isAvailable()) return Double.NaN;
        double d = aimPivotY() - getTargetY();
        return getTargetCell() == CellSide.AUDIENCE ? -d : d;
    }

    /** True when the 2D shot map has entries and is what sets the velocity. */
    public boolean isUsingShotMap() { return !shotMap.isEmpty(); }

    /** Inches from the current position to the nearest shot-map entry; NaN when the map is empty or the pose unknown. */
    public double getShotMapNearestIn() {
        return isAvailable() ? shotMap.distanceToNearest(getShotDx(), getShotDy()) : Double.NaN;
    }

    /**
     * Base Pollen velocity: from the 2D shot map when it has entries, otherwise from the old distance table. NaN when
     * the pose is not known (the launcher then uses its default).
     */
    public double getPollenBaseVelocity() {
        if (!isAvailable()) return Double.NaN;
        if (!shotMap.isEmpty()) return shotMapScale * shotMap.velocityAt(getShotDx(), getShotDy()) + shotMapOffset;
        return interpolate(getPollenDistance(), pollenVel1, pollenVel2, pollenVel3, pollenVel4, pollenVel5);
    }

    private static double interpolate(double d, double v1, double v2, double v3, double v4, double v5) {
        double[] ds = {dist1, dist2, dist3, dist4, dist5};
        double[] vs = {v1, v2, v3, v4, v5};
        if (d <= ds[0]) return vs[0];
        for (int i = 1; i < ds.length; i++) {
            if (d <= ds[i]) {
                double span = ds[i] - ds[i - 1];
                double t = span > 0 ? (d - ds[i - 1]) / span : 1;
                return vs[i - 1] + t * (vs[i] - vs[i - 1]);
            }
        }
        return vs[vs.length - 1];
    }

    @Override
    public void init() { }

    @Override
    public void init_loop() { }

    @Override
    public void start() { }

    @Override
    public void update() {
        // The getters compute from the current pose; the only per-loop work is the shoot-while-moving lead, which
        // is compiled out when SHOOT_WHILE_MOVING is false.
        if (SHOOT_WHILE_MOVING) computeLead(true);
        else { leadX = 0; leadY = 0; leadHeading = 0; leadNs = 0; velocityFilterStarted = false; }
    }

    private String cellName() {
        return (pose.getAlliance() == Alliance.BLUE ? "BLUE " : "RED ") + getTargetCell() + " CELL";
    }

    /** Target and distance-based speed lines for the Driver Station. */
    public void addTelemetry(Telemetry telemetry) {
        if (!isAvailable()) {
            telemetry.addLine("TARGET: unavailable (alliance / pose not set) - fixed launcher speeds");
            return;
        }
        telemetry.addLine("TARGET: " + cellName() + "  (auto: the CELL on your half of the field)");
        if (isInNoAimZone()) telemetry.addLine("NO-AIM ZONE (centre two tile rows): the CELLS cannot be reached from here");
        telemetry.addData("Pollen dist / base vel", "%.1f in / %.0f", getPollenDistance(), getPollenBaseVelocity());
        telemetry.addData("Shot dx / dy", "%.1f / %.1f in  (%s)", getShotDx(), getShotDy(),
                isUsingShotMap() ? String.format("2D map, nearest entry %.0f in away", getShotMapNearestIn()) : "2D map empty: distance table");
        if (SHOOT_WHILE_MOVING) {
            if (!movingCompensationEnabled) telemetry.addLine("Shoot while moving: switched off by the OpMode");
            else telemetry.addData("Shoot while moving", "lead %.1f in, aim %+.1f deg%s", getMovingLeadIn(), getMovingAimShiftDeg(),
                    isMovingCompensationActive() ? "" : "  (standing still)");
        }
        telemetry.addData("Turret aim", "%.1f deg%s", getTurretTargetDeg(),
                isTurretTargetInRange() ? "" : "  OUT OF TURRET RANGE - turn the robot");
    }

    @Override
    public void stop() { }
}
