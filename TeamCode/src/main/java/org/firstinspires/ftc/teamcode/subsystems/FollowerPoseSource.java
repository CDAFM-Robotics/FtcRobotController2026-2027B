package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.util.PoseStorage.Alliance;

import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * {@link PoseSource} backed by the Pedro {@link Follower}, for autonomous. The follower already localizes off the
 * Pinpoint, so auto-aim can read its pose instead of opening a second reader on the same chip. The pose is always
 * considered known once the OpMode has seeded the start pose.
 *
 * Two ways to build it:
 *  - with a fixed alliance (the single-routine programs): the follower's pose is the field pose;
 *  - with an alliance supplier and a "rotated" flag (Auto Menu, Dec 10): while the flag is true the follower is
 *    driving the Red paths in a frame turned 180 deg about the field centre (that is how Blue runs them), and this
 *    reports the true field pose: x -> 141.5 - x, y -> 141.5 - y, heading + 180, linear velocities negated.
 */
public class FollowerPoseSource implements PoseSource {

    /** Field size (in): the centre is (70.75, 70.75). */
    public static final double FIELD_SIZE_IN = 141.5;

    private final Follower follower;
    private final Supplier<Alliance> alliance;
    private final BooleanSupplier rotated180;

    public FollowerPoseSource(Follower follower, Alliance alliance) {
        this(follower, () -> alliance, () -> false);
    }

    /** @param rotated180 true while the follower's frame is the field turned 180 deg about its centre */
    public FollowerPoseSource(Follower follower, Supplier<Alliance> alliance, BooleanSupplier rotated180) {
        this.follower = follower;
        this.alliance = alliance;
        this.rotated180 = rotated180;
    }

    private boolean rotated() { return rotated180.getAsBoolean(); }

    @Override
    public double getX() { return rotated() ? FIELD_SIZE_IN - follower.pose().x() : follower.pose().x(); }

    @Override
    public double getY() { return rotated() ? FIELD_SIZE_IN - follower.pose().y() : follower.pose().y(); }

    @Override
    public double getHeading() {
        double h = follower.pose().heading();
        return rotated() ? Math.atan2(-Math.sin(h), -Math.cos(h)) : h;   // + 180 deg, kept within -pi..pi
    }

    // The Follower's own velocity estimate (Pedro 3: field inches per second and radians per second).
    @Override
    public double getVelocityX() {
        double v = follower.velocity() == null ? 0 : follower.velocity().vx;
        return rotated() ? -v : v;
    }

    @Override
    public double getVelocityY() {
        double v = follower.velocity() == null ? 0 : follower.velocity().vy;
        return rotated() ? -v : v;
    }

    @Override
    public double getHeadingVelocity() { return follower.velocity() == null ? 0 : follower.velocity().omega; }

    @Override
    public Alliance getAlliance() { return alliance.get(); }

    @Override
    public boolean isPoseKnown() { return alliance.get() != null && follower.pose() != null; }
}
