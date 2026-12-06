package org.firstinspires.ftc.teamcode.pedropathing;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

public class Paths {

    private static final PoseFactory redPoseFactory = PoseFactory.degrees();

    // Nov 16: measured Red Garden start spot (was 56, 8, 90). Heading 150.98 = 180 - 29.02 from the start geometry.
    public static final Pose POSE_START_RED_GARDEN = redPoseFactory.of(32.07, 12.37, 150.98);
    public static final Pose POSE_SHOOT_RED_GARDEN = redPoseFactory.of(32.07, 12.37, 150.98);   // Nov 16: shoot from the start spot (was 56, 12, 90)
    // Backed off the Garden corner so the fully-extended intake (~5 in) clears the walls: faces -90 (toward the audience
    // wall y = 0), so y 15 leaves the intake tip ~1 in off that wall, and x 12 keeps the robot's left side off the red wall.
    public static final Pose POSE_PICKUP_RED_GARDEN = redPoseFactory.of(12, 15, -90);   // was 9, 9
    public static final Pose POSE_PICKUP_RED_GARDEN_FLOWER = redPoseFactory.of(9, 40, 90);
    public static final Pose POSE_PARK_RED_GARDEN = redPoseFactory.of(12, 89, 90);   // finish moved 4 in -y (was 12, 88)

    // Red Flower start/shoot: front-left robot corner (18x18) on the midpoint of the 2nd-tile-from-red-wall's far-wall
    // edge (35.375, 141.5), rotated so the Pollen launcher (6.148 in behind center, fires right) points at the far CELL
    // (58, 86.5). Solving 22.625*cos h - 55*sin h = -15.148 gives h = 37.11 deg, center (33.63, 128.89). Shoot = start spot.
    public static final Pose POSE_START_RED_FLOWER = redPoseFactory.of(33.63, 128.89, 37.11);
    public static final Pose POSE_SHOOT_RED_FLOWER = redPoseFactory.of(33.63, 128.89, 37.11);
    public static final Pose POSE_PICKUP_RED_FLOWER = redPoseFactory.of(38, 132.5, 0);
    public static final Pose POSE_PARK_RED_FLOWER = redPoseFactory.of(14, 117.7512, 11.9656);   // moved +4 x, -2 y (was 10, 119.7512)
    
    private static final PoseFactory bluePoseFactory = PoseFactory.degrees().mirrorX(70.75);

    public static final Pose POSE_START_BLUE_GARDEN = bluePoseFactory.of(56, 8, 90); //TODO fix all blue
    public static final Pose POSE_SHOOT_BLUE_GARDEN = bluePoseFactory.of(56, 12, 90);
    public static final Pose POSE_PICKUP_BLUE_GARDEN = bluePoseFactory.of(10, 11, -90);
    public static final Pose POSE_PICKUP_BLUE_GARDEN_FLOWER_LEFT = bluePoseFactory.of(9, 40, 90);
    public static final Pose POSE_PARK_BLUE_GARDEN = bluePoseFactory.of(12, 88, 90);

    public static final Pose POSE_START_BLUE_FLOWER = bluePoseFactory.of(56, 132.5, -90);
    public static final Pose POSE_SHOOT_BLUE_FLOWER = bluePoseFactory.of(56, 129.5, -90);
    public static final Pose POSE_PICKUP_BLUE_FLOWER = bluePoseFactory.of(38, 132.5, 0);
    public static final Pose POSE_PARK_BLUE_FLOWER = bluePoseFactory.of(10, 119.7512, 11.9656);

    // --- Shoot-four-then-park autos (Red/Blue Near/Far). Blue = 180-deg rotation of the Red inputs about the field
    //     center (70.75, 70.75): feeding each Blue pose the Red numbers gives the rotated Blue pose. ---
    private static final PoseFactory blue180 = PoseFactory.degrees().rotateAround(70.75, 70.75, 180);

    public static final Pose POSE_SHOOT_BLUE_NEAR = blue180.of(32.07, 12.37, 150.98);   // 180-rot of POSE_SHOOT_RED_GARDEN
    public static final Pose POSE_PARK_BLUE_NEAR  = blue180.of(12, 89, 90);             // 180-rot of POSE_PARK_RED_GARDEN
    public static final Pose POSE_SHOOT_BLUE_FAR  = blue180.of(33.63, 128.89, 37.11);   // 180-rot of POSE_SHOOT_RED_FLOWER
    public static final Pose POSE_PARK_BLUE_FAR   = blue180.of(14, 117.7512, 11.9656);  // 180-rot of POSE_PARK_RED_FLOWER

    // Garden-side loading-zone push: start beside the loading zone in the first column, 3rd tile row from the top
    // (tiles ~23.58 in: col-1 center x 11.79, row-4 center y 82.54), facing the red wall (180 deg). Drive +y one tile
    // (24 in) holding that heading, so the robot's flat right side shoves the adjacent robot into the loading zone.
    public static final Pose POSE_PUSH_START_RED_GARDEN  = redPoseFactory.of(11.79, 82.54, 180);
    public static final Pose POSE_PUSH_END_RED_GARDEN    = redPoseFactory.of(11.79, 106.54, 180);
    public static final Pose POSE_PUSH_START_BLUE_GARDEN = blue180.of(11.79, 82.54, 180);    // 180-rot of the Red push start
    public static final Pose POSE_PUSH_END_BLUE_GARDEN   = blue180.of(11.79, 106.54, 180);   // 180-rot of the Red push end

    // --- Blue Garden cycle paths: the Red Garden cycle (RedGardenPaths below) rotated 180 deg about the field center.
    //     This is a separate copy of the Red numbers: a change in RedGardenPaths has to be repeated in GardenCyclePaths. ---
    public static final GardenCyclePaths BLUE_GARDEN_CYCLE = new GardenCyclePaths(blue180);

    public static class GardenCyclePaths {

        /** One tile from the Garden corner, facing the red wall (the Garden). */
        public final Pose start;
        /** Garden pickup spot (Blue copy: still the Dec 5 morning version, tilted approach then a twist). */
        public final Pose wall;
        /** End of the Garden pickup: turned ~20 deg right to push the ball out, 0.5 in back from {@link #wall}. */
        public final Pose sweep;
        /** Far side of the field, already facing the far flower. */
        public final Pose far;
        public final Pose farFlower;
        /** Back on the Garden side, already facing the near flower. */
        public final Pose near;
        public final Pose nearFlower;
        public final Pose park;

        // How far the Garden approach points toward the audience wall (the other wall of the corner) by the time the
        // robot reaches the pickup spot; 0 = straight at the red wall. The twist then swings back the other way.
        private static final double GARDEN_APPROACH_TILT_DEG = 10;

        private GardenCyclePaths(PoseFactory f) {
            // Flower headings point along the far->farFlower and near->nearFlower lines so the intake leads straight in.
            final double farFlowerHeading = Math.toDegrees(Math.atan2(125 - 128, 48 - 36));    // -14.04
            final double nearFlowerHeading = Math.toDegrees(Math.atan2(48 - 12, 12 - 36));     // 123.69

            start = f.of(36, 9, 180);
            wall = f.of(12.5, 9, 180 + GARDEN_APPROACH_TILT_DEG);
            sweep = f.of(13, 9, 160);
            far = f.of(36, 128, farFlowerHeading);
            farFlower = f.of(48, 125, farFlowerHeading);
            near = f.of(36, 12, nearFlowerHeading);
            nearFlower = f.of(12, 48, nearFlowerHeading);
            park = f.of(12, 94, 90);
        }

        /** Path 1a: the whole Garden pickup as one path: run in to the pickup spot (turning to the tilted approach on
         *  the way), then the twist to the right. Follow with {@link #sweepToFar()}. */
        public Path gardenPickup() {
            return path(
                    line(start, wall).linear(start, wall),
                    line(wall, sweep).linear(wall, sweep));
        }

        /** Path 1b: from the end of the twist across to the far side. */
        public Path sweepToFar() {
            return line(sweep, far).linear(sweep, far);
        }

        /** Path 2: out to the far flower and back. */
        public Path farFlowerCycle() {
            return path(pickupFarFlower(), farFlowerToFar());
        }

        public Path pickupFarFlower() {
            return line(far, farFlower).constant(far);
        }

        public Path farFlowerToFar() {
            return line(farFlower, far).constant(far);
        }

        /** Path 3: back across the field to the Garden side. */
        public Path farToNear() {
            return line(far, near).linear(far, near);
        }

        /** Path 4: out to the near flower and back. */
        public Path nearFlowerCycle() {
            return path(pickupNearFlower(), nearFlowerToNear());
        }

        public Path pickupNearFlower() {
            return line(near, nearFlower).constant(near);
        }

        public Path nearFlowerToNear() {
            return line(nearFlower, near).constant(near);
        }

        /** Short on time: straight from the far side to the parking zone, skipping the near flower. */
        public Path farToPark() {
            return line(far, park).linear(far, park);
        }

        /** Path 5: to the parking zone. */
        public Path nearToPark() {
            return line(near, park).linear(near, park);
        }
    }

    // Red Garden cycle auto (Dec 5: replaces the old shoot/pickup/park curves, which no program used): Garden corner
    // pickup, cross to the far side, cycle the far flower, cross back, cycle the near flower, park.
    public static class RedGardenPaths {

        // Flower headings point along the FAR->FAR_FLOWER and NEAR->NEAR_FLOWER lines so the intake leads straight in.
        private static final double FAR_FLOWER_HEADING = 90;   // Dec 5: was -14.04 (from 36, 128)
        private static final double NEAR_FLOWER_HEADING = Math.toDegrees(Math.atan2(48 - 12, 12 - 36));     // 123.69

        /** One tile from the Garden corner, facing forward: 90 deg, away from the audience wall, which the robot's
         *  back is against. (Dec 5: was 180, facing the red wall.) */
        public static final Pose START = redPoseFactory.of(36, 9, 90);
        /** Garden pickup spot: on the +y side of the balls in the Garden corner, with the intake extended down onto
         *  them from here. Dec 6: approached at an angle, facing -97.5 (7.5 deg past straight-down, nose toward the
         *  red wall) so one side of the intake reaches the balls first; it was -90 at x = 9.25, then -105.
         *  Turned 7.5 deg, the robot's front corner (plus the 3 in of extended intake) reaches 10.5 in toward the red
         *  wall, so x = 13 leaves that corner about 2.5 in off it. The middle of the intake mouth ends up at about
         *  x 11.4, y 2.1 (it was x 9.25, y 2 when straight). */
        public static final Pose WALL = redPoseFactory.of(13, 14, -97.5);
        /** Far side of the field (shoot spot) at 24, 119.7, facing -90 (toward the audience wall), the same heading
         *  as the Garden pickup spot, so the robot does not turn on the way here. (Dec 5: was 90; turret aim from
         *  here is now about +41 deg.) FAR_FLOWER is not straight ahead of it: pickupFarFlower() curves across,
         *  turns to 90 and then drives in. */
        public static final Pose FAR = redPoseFactory.of(24, 121.7, -90);   // Dec 6: 2 in further +y (y was 119.7)
        public static final Pose FAR_FLOWER = redPoseFactory.of(48, 125.5, FAR_FLOWER_HEADING);   // Dec 6: 1.5 in forward, into the flower (y was 124; 125 before that)
        /** Back on the Garden side, already facing the near flower. */
        public static final Pose NEAR = redPoseFactory.of(36, 12, NEAR_FLOWER_HEADING);
        public static final Pose NEAR_FLOWER = redPoseFactory.of(12, 48, NEAR_FLOWER_HEADING);
        public static final Pose PARK = redPoseFactory.of(12, 94, 90);

        // Control point of gardenPickup(): straight above the pickup spot, so the robot swings out to about y = 24
        // and comes down onto the spot travelling in -y, toward the balls.
        private static final Pose gardenPickupControl = redPoseFactory.of(13, 32, 0);

        /** The Garden pickup: a curve from START round to the +y side of the balls, coming down onto the spot moving
         *  straight in -y. The robot starts facing 90 and ends facing -97.5, turning to its RIGHT, through 0 (facing
         *  the field centre): that way the goal never passes behind the turret's +/-180 stop, and the intake swings
         *  round on the open side, away from the red wall. Heading by fraction of the path:
         *    0 - 10 %   holds 90 while the robot's back comes off the audience wall
         *    10 - 40 %  90 -> 0
         *    40 - 70 %  0 -> -97.5
         *    70 - 100 % holds -97.5 while it slides straight down in -y onto the balls. */
        public static Path gardenPickup() {
            final double up = Math.toRadians(90), across = 0, tilted = WALL.heading();
            return curve(START, gardenPickupControl, WALL).heading(Interpolator.piecewise()
                    .until(0.1, Interpolator.constant(up))
                    .until(0.4, Interpolator.linear(up, across))
                    .until(0.7, Interpolator.linear(across, tilted))
                    .until(1, Interpolator.constant(tilted)));
        }

        // Control point of wallToFar(): pulls the path toward the red wall so the robot runs up the field at x of
        // about 15-25 and only cuts in to FAR once it is past the Red HIVE (x 58, y about 53-88). At y = 88 the
        // robot's centre is near x = 24; the straight line was at x = 38 there, with the robot's side at about 47-51.
        private static final Pose wallToFarControl = redPoseFactory.of(15, 105, 0);

        /** From the Garden pickup spot across to the far side: a curve around the Red HIVE (Dec 5: was a straight line). */
        public static Path wallToFar() {
            return curve(WALL, wallToFarControl, FAR).linear(WALL, FAR);
        }

        // Control point of pickupFarFlower() and farFlowerToFar(): straight below the flower pickup point, so the
        // robot first slides across to x = 48 (dipping to about y = 111) and then drives the last 9 in or so straight
        // in +y, intake first, into the flower. The straight line it replaces (Dec 5) went from (24, 119.7) to
        // (48, 124) almost sideways and would have reached the flower side-on.
        private static final Pose farFlowerControl = redPoseFactory.of(48, 102, 0);

        // FAR faces -90 and the flower needs 90: a half turn, so the direction is spelled out. The robot turns to its
        // LEFT, through 0 (facing the field centre); that way the far CELL never passes behind the turret's stop
        // (turret aim goes about +41 -> -158 without unwinding).
        private static final double FACING_DOWN = Math.toRadians(-90), FACING_ACROSS = 0, FACING_UP = Math.toRadians(90);

        /** From the far shoot pose into the far flower: across while turning from -90 to 90 (done by 70 % of the
         *  path), then straight in, intake first. */
        public static Path pickupFarFlower() {
            return curve(FAR, farFlowerControl, FAR_FLOWER).heading(Interpolator.piecewise()
                    .until(0.35, Interpolator.linear(FACING_DOWN, FACING_ACROSS))
                    .until(0.7, Interpolator.linear(FACING_ACROSS, FACING_UP))
                    .until(1, Interpolator.constant(FACING_UP)));
        }

        /** Back out of the far flower to the far shoot pose: the same curve reversed. Backs straight out at 90 for
         *  the first 30 %, then turns back to -90 the same way round. */
        public static Path farFlowerToFar() {
            return curve(FAR_FLOWER, farFlowerControl, FAR).heading(Interpolator.piecewise()
                    .until(0.3, Interpolator.constant(FACING_UP))
                    .until(0.65, Interpolator.linear(FACING_UP, FACING_ACROSS))
                    .until(1, Interpolator.linear(FACING_ACROSS, FACING_DOWN)));
        }

        /** Back across the field to the Garden side. */
        public static Path farToNear() {
            return line(FAR, NEAR).linear(FAR, NEAR);
        }

        public static Path pickupNearFlower() {
            return line(NEAR, NEAR_FLOWER).constant(NEAR);
        }

        public static Path nearFlowerToNear() {
            return line(NEAR_FLOWER, NEAR).constant(NEAR);
        }

        /** Short on time: straight from the far side to the parking zone, skipping the near flower. */
        public static Path farToPark() {
            // -90 -> 90 is a half turn: go through 0 (facing the field centre), like the flower paths.
            return line(FAR, PARK).heading(Interpolator.piecewise()
                    .until(0.5, Interpolator.linear(FACING_DOWN, FACING_ACROSS))
                    .until(1, Interpolator.linear(FACING_ACROSS, FACING_UP)));
        }

        /** To the parking zone after the near flower. */
        public static Path nearToPark() {
            return line(NEAR, PARK).linear(NEAR, PARK);
        }

        /** Dec 6: from the far flower (after shooting there) to the parking zone. Backs straight out of the flower in
         *  -y first (same control point as the way in), then curves across to PARK, facing 90 the whole way. */
        public static Path farFlowerToPark() {
            return curve(FAR_FLOWER, farFlowerControl, PARK).constant(PARK);
        }
    }
    public static class RedFlowerPaths {
        
        private final Pose pickupRedFlowerControl1 = redPoseFactory.of(47, 117.5, 0);
        private final Pose redFlowerToShootControl1 = redPoseFactory.of(47, 117.5, 0);
        
        public Path startToShoot() {
            return line(POSE_START_RED_FLOWER, POSE_SHOOT_RED_FLOWER).linear(POSE_START_RED_FLOWER, POSE_SHOOT_RED_FLOWER);
        }

        public Path pickupRedFlower() {
            return curve(POSE_SHOOT_RED_FLOWER, pickupRedFlowerControl1, POSE_PICKUP_RED_FLOWER).linear(POSE_SHOOT_RED_FLOWER, POSE_PICKUP_RED_FLOWER);
        }

        public Path redFlowerToShoot() {
            return curve(POSE_PICKUP_RED_FLOWER, redFlowerToShootControl1, POSE_SHOOT_RED_FLOWER).linear(POSE_PICKUP_RED_FLOWER, POSE_SHOOT_RED_FLOWER);
        }

        public Path shootToPark() {
            return line(POSE_SHOOT_RED_FLOWER, POSE_PARK_RED_FLOWER).reverseTangent();
        }
    }
    public static class BlueGardenPaths {

        private static final Pose pickupGardenBlueControl1 = bluePoseFactory.of(34.5, 48, 0);
        private static final Pose pickupFlowerGardenControl1 = bluePoseFactory.of(24, 18, 0);
        private static final Pose shootToParkControl1 = bluePoseFactory.of(12, 24, 0);

        public static Path startToShoot() {
            return line(POSE_START_BLUE_GARDEN, POSE_SHOOT_BLUE_GARDEN).linear(POSE_START_BLUE_GARDEN, POSE_SHOOT_BLUE_GARDEN);
        }

        public static Path pickupGardenBlue() {
            return curve(POSE_SHOOT_BLUE_GARDEN, pickupGardenBlueControl1, POSE_PICKUP_BLUE_GARDEN).linear(POSE_SHOOT_BLUE_GARDEN, POSE_PICKUP_BLUE_GARDEN);
        }

        public static Path gardenToShoot() {
            return line(POSE_PICKUP_BLUE_GARDEN, POSE_SHOOT_BLUE_GARDEN).constant(POSE_SHOOT_BLUE_GARDEN);
        }

        public static Path pickupFlowerGarden() {
            return curve(POSE_SHOOT_BLUE_GARDEN, pickupFlowerGardenControl1, POSE_PICKUP_BLUE_GARDEN_FLOWER_LEFT).linear(POSE_SHOOT_BLUE_GARDEN, POSE_PICKUP_BLUE_GARDEN_FLOWER_LEFT);
        }

        public static Path flowerGardenToShoot() {
            return line(POSE_PICKUP_BLUE_GARDEN_FLOWER_LEFT, POSE_SHOOT_BLUE_GARDEN).constant(POSE_SHOOT_BLUE_GARDEN);
        }

        public static Path shootToPark() {
            return curve(POSE_SHOOT_BLUE_GARDEN, shootToParkControl1, POSE_PARK_BLUE_GARDEN).constant(POSE_PARK_BLUE_GARDEN);
        }
    }
    public static class BlueFlowerPaths {
        
        private final Pose pickupBlueFlowerControl1 = bluePoseFactory.of(47, 117.5, 0);
        private final Pose blueFlowerToShootControl1 = bluePoseFactory.of(47, 117.5, 0);

        public Path startToShoot() {
            return line(POSE_START_BLUE_FLOWER, POSE_SHOOT_BLUE_FLOWER).linear(POSE_START_BLUE_FLOWER, POSE_SHOOT_BLUE_FLOWER);
        }

        public Path pickupBlueFlower() {
            return curve(POSE_SHOOT_BLUE_FLOWER, pickupBlueFlowerControl1, POSE_PICKUP_BLUE_FLOWER).linear(POSE_SHOOT_BLUE_FLOWER, POSE_PICKUP_BLUE_FLOWER);
        }

        public Path blueFlowerToShoot() {
            return curve(POSE_PICKUP_BLUE_FLOWER, blueFlowerToShootControl1, POSE_SHOOT_BLUE_FLOWER).linear(POSE_PICKUP_BLUE_FLOWER, POSE_SHOOT_BLUE_FLOWER);
        }

        public Path shootToPark() {
            return line(POSE_SHOOT_BLUE_FLOWER, POSE_PARK_BLUE_FLOWER).reverseTangent();
        }
    }

}
