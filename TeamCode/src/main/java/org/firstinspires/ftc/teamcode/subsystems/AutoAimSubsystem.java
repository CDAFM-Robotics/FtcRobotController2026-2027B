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
    // Measured Dec 1 2026 (about 18:00-18:15) on bot 1.5 at the Red audience CELL: one ball at a time, belt 0.7,
    // flywheel gains of 2adac12. Rows 19-24 of that day's shot_map.csv, all tuned the same way: the ball drops in
    // after the top of its arc (halfway between the lowest speed that drops in and the speed where it first touches
    // the top wall of the CELL).
    // Not used, because they were tuned to "any shot that scores" (some hit the top wall on the way up) or on
    // another battery, and read 20-80 ticks/s higher than the rows above taken at the same places:
    //   Nov 29 (old Pinpoint offsets): rows 2-6 of the file.
    //   Dec 1, battery later swapped out: { 38.03, 47.55, 1360 }, { 41.09, 30.38, 1350 }, { 31.03, 30.34, 1300 },
    //     { 20.95, 30.37, 1310 }
    //   Dec 1, 17:15-17:36: { 29.20, 36.94, 1260 }, { 17.88, 30.11, 1250 }, { 7.22, 50.07, 1280 },
    //     { 6.53, 41.77, 1270 }, { 6.04, 34.92, 1260 }, { -22.87, 52.69, 1320 }, { -16.64, 39.94, 1240 },
    //     { -13.20, 32.66, 1280 }
    // RETUNED Dec 7 2026 (00:01-01:22) with the Shooter Velocity Tuner on bot 1.5 at the Red audience CELL: the rows
    // of that night's /sdcard/FIRST/shot_map.csv (copy: doc/shot-map/shot_map_2026-12-07.csv), as saved.
    // Conditions: one ball at a time, belt 0.65 (the feed the autos and Competition TeleOp shoot with), the two brass
    // weights on the flywheel, CELL y at 55.0 / 86.5, battery 12.3-12.8 V.
    // These rows read 55 to 116 ticks/s lower than the table they replace gave at the same places (after its 1.09
    // scale and -40 offset), about 90 on average.
    // The table they replace (Dec 1 rows, belt 0.7, no brass weights, CELL y 53.42):
    //   { 51.14, 48.10, 1440 }, { 30.71, 35.90, 1260 }, { 10.25, 51.05, 1260 }, { 9.55, 35.43, 1220 },
    //   { -20.37, 51.06, 1320 }, { -12.91, 33.68, 1200 }
    // and two rows set by hand on Dec 6 for auto spots, not measured, which are not carried over:
    //   { 13.09, 33.25, 1210 }  the Red Garden auto's far flower shot spot (gave 1279 after scale and offset)
    //   { 2.13, 40.25, 1193 }   the Red Flower auto's start spot (gave 1260 after scale and offset)
    public static final double[][] SHOT_MAP_POINTS = {
            // dx,     dy,    velocity     distance (in), field x, y
            { 39.02, 43.96, 1290 },   // 58.8  14.7, 14.0  alliance-wall side, far (near the Garden pickup corner)
            { 28.69, 37.00, 1260 },   // 46.8  24.9, 20.7  alliance-wall side
            { 21.40, 31.95, 1180 },   // 38.5  32.3, 26.0  alliance-wall side, close
            {  3.44, 52.97, 1210 },   // 53.1  51.1,  5.9  straight on, far
            {  0.78, 42.34, 1210 },   // 42.3  54.0, 16.8  straight on
            { -1.37, 35.29, 1180 },   // 35.3  56.5, 24.0  straight on, close
            {-29.45, 47.52, 1260 },   // 55.9  83.6, 11.0  field-centre side, far
            {-22.16, 38.68, 1240 },   // 44.6  77.2, 20.6  field-centre side (turret not settled when saved)
            {-19.33, 33.32, 1180 },   // 38.5  74.7, 26.1  field-centre side, close
            // Added at 01:21 the same night: the Red Garden auto's start spot (robot 35.0, 8.6 facing 87). It was saved
            // twice, 0.01 in apart, both 1260; one row is enough. Without it the table gave about 1246 there, from
            // points 14 in and more away.
            { 26.29, 50.39, 1260 },   // 56.8  35.0,  8.6  Red Garden start spot
    };
    private static final ShotVelocityMap shotMap = new ShotVelocityMap(SHOT_MAP_POINTS);
    // Every shot-map speed is multiplied by this. 1.0 = the map as measured (Dec 7, with the retuned rows above). It
    // was 1.09 from Dec 5 to Dec 7, on the Dec 1 rows. Change it in Panels.
    public static double shotMapScale = 1.0;
    // Global adjustment in ticks/s, added to every shot-map speed after the scale: speed = map * shotMapScale +
    // shotMapOffset. Use it to move the whole table up or down by a set amount. 0 = the map as measured (Dec 7); it
    // was -40 from Dec 5 to Dec 7, on the Dec 1 rows. The rows were tuned one ball at a time: if a full volley falls
    // short, this is the number to raise. Change it in Panels.
    public static double shotMapOffset = 0;

    // Fallback while SHOT_MAP_POINTS is empty:
    // Distance (in) -> velocity (ticks/s) table, 5 points, flat past the ends. Edit live in Panels.
    // TODO: NOT tuned for bot 1.5 yet. These numbers were measured Nov 18 2026 on bot 1.0 (Red audience CELL; same
    // speed straight or angled). Re-measure on bot 1.5 and replace them.
    public static double dist1 = 33, dist2 = 44, dist3 = 50, dist4 = 55, dist5 = 60;
    public static double pollenVel1 = 1300, pollenVel2 = 1320, pollenVel3 = 1340, pollenVel4 = 1380, pollenVel5 = 1440;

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
        return Math.hypot(getTargetX() - pivotX(), getTargetY() - pivotY());
    }

    /**
     * Turret angle (deg, -180..180) that points Pollen at the CELL; NaN when the pose is not known. The turret's 0
     * direction on the field is heading + turretZeroDirectionDeg, so turret = bearing - heading - turretZeroDirectionDeg.
     * Pass it to TurretSubsystem.setAimDeg, which picks the equivalent angle (+/- 360) inside the turret's travel.
     */
    public double getTurretTargetDeg() {
        if (!isAvailable()) return Double.NaN;
        double bearing = Math.atan2(getTargetY() - pivotY(), getTargetX() - pivotX());
        double deg = Math.toDegrees(bearing - pose.getHeading()) - turretZeroDirectionDeg;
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
        double d = pivotX() - getTargetX();
        return pose.getAlliance() == Alliance.BLUE ? d : -d;
    }

    /**
     * Launcher position relative to the CELL, straight out of its opening (in). The audience CELL opens toward the
     * audience wall (y = 0) and the far CELL toward the far wall. NaN when the pose is not known.
     */
    public double getShotDy() {
        if (!isAvailable()) return Double.NaN;
        double d = pivotY() - getTargetY();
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
    public void update() { }   // nothing to do each loop: the getters compute from the current pose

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
        telemetry.addData("Turret aim", "%.1f deg%s", getTurretTargetDeg(),
                isTurretTargetInRange() ? "" : "  OUT OF TURRET RANGE - turn the robot");
    }

    @Override
    public void stop() { }
}
