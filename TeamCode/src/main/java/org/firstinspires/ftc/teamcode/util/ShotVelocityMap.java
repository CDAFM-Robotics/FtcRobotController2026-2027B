package org.firstinspires.ftc.teamcode.util;

/**
 * 2D interpolation table for the flywheel velocity: each entry is a measured shot, given as the launcher's position
 * relative to the goal (dx, dy, in inches) and the velocity (ticks/s) that scored from there. {@link #velocityAt}
 * returns the velocity for any position by blending the entries.
 *
 * Blending is inverse-distance weighting: every entry counts, with weight 1 / distance^POWER, so the result
 *  - equals an entry exactly when the robot stands on it,
 *  - moves smoothly between entries wherever they are (they do not have to sit on a grid), and
 *  - outside the measured area drifts toward the nearest entries instead of extrapolating a slope off the end.
 * Only the NEIGHBOURS nearest entries are used, so one far-away shot does not drag down a well-measured corner.
 *
 * The table does not know about field coordinates: the caller chooses what dx and dy mean and must use the same
 * meaning when recording and when looking up. AutoAimSubsystem uses dx = toward our own alliance wall and
 * dy = straight out of the CELL opening, measured from the opening to the launcher, which makes one table serve
 * all four CELLS.
 */
public class ShotVelocityMap {

    /** Weight falls off as 1 / distance^POWER. 2 is the usual choice; higher keeps each entry's own value further out. */
    public static double POWER = 2.0;
    /** How many of the nearest entries take part in a lookup. */
    public static int NEIGHBOURS = 4;

    private final double[][] points;   // each row: dx, dy, velocity

    /** @param points rows of {dx, dy, velocity}; may be empty. */
    public ShotVelocityMap(double[][] points) {
        this.points = points == null ? new double[0][] : points;
    }

    public int size() { return points.length; }

    public boolean isEmpty() { return points.length == 0; }

    /** Velocity (ticks/s) for a launcher at (dx, dy) from the goal; NaN when the table is empty. */
    public double velocityAt(double dx, double dy) {
        int n = points.length;
        if (n == 0) return Double.NaN;

        // Pick the NEIGHBOURS nearest entries (n is small, so a simple selection is fine).
        int k = Math.max(1, Math.min(NEIGHBOURS, n));
        int[] idx = new int[k];
        double[] d2 = new double[k];
        int used = 0;
        for (int i = 0; i < n; i++) {
            double ex = points[i][0] - dx, ey = points[i][1] - dy;
            double dist2 = ex * ex + ey * ey;
            if (dist2 < 1e-6) return points[i][2];   // standing on an entry
            if (used < k) {
                idx[used] = i; d2[used] = dist2; used++;
            } else {
                int worst = 0;
                for (int j = 1; j < k; j++) if (d2[j] > d2[worst]) worst = j;
                if (dist2 < d2[worst]) { idx[worst] = i; d2[worst] = dist2; }
            }
        }

        double weightSum = 0, sum = 0;
        for (int j = 0; j < used; j++) {
            double w = 1.0 / Math.pow(d2[j], POWER / 2.0);   // d2 is distance squared
            weightSum += w;
            sum += w * points[idx[j]][2];
        }
        return sum / weightSum;
    }

    /** Distance (in) from (dx, dy) to the nearest entry; NaN when empty. Large = the lookup is a guess. */
    public double distanceToNearest(double dx, double dy) {
        double best = Double.NaN;
        for (double[] p : points) {
            double d = Math.hypot(p[0] - dx, p[1] - dy);
            if (Double.isNaN(best) || d < best) best = d;
        }
        return best;
    }
}
