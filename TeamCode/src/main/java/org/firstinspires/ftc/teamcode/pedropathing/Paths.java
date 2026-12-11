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
        // Dec 6, 23:00: y 13.5 and heading -95 (was y 14, -97.5): from the corner the pickup was getting only two balls
        // and the robot was not square with the corner. The notes above describe the -97.5 pose.
        public static final Pose WALL = redPoseFactory.of(13, 13.5, -95);
        /** Far side of the field (shoot spot) at 24, 119.7, facing -90 (toward the audience wall), the same heading
         *  as the Garden pickup spot, so the robot does not turn on the way here. (Dec 5: was 90; turret aim from
         *  here is now about +41 deg.) FAR_FLOWER is not straight ahead of it: pickupFarFlower() curves across,
         *  turns to 90 and then drives in. */
        public static final Pose FAR = redPoseFactory.of(24, 121.7, -90);   // Dec 6: 2 in further +y (y was 119.7)
        public static final Pose FAR_FLOWER = redPoseFactory.of(48, 126, FAR_FLOWER_HEADING);   // Dec 10: 0.5 in further into the flower (y was 125.5 from Dec 6; 124 and 125 before that)
        /** Back on the Garden side, already facing the near flower. */
        public static final Pose NEAR = redPoseFactory.of(36, 12, NEAR_FLOWER_HEADING);
        public static final Pose NEAR_FLOWER = redPoseFactory.of(12, 48, NEAR_FLOWER_HEADING);
        /** Park pose. The red LOADING ZONE (the only park zone; manual TU12, section 9.3, figures 9-2 and 9-3) is
         *  x 0-11 against the red wall, y 94.3-117.9 (the 5th tile row from the audience wall); a robot parks by being
         *  at least partly inside it. Its halves meet at y 106.1. Garden programs take the BOTTOM half (y 94.3-106.1)
         *  and Flower programs the top half, so two robots fit. At y = 94 the 18 in robot covers y 85-103: 8.7 in
         *  deep into the bottom half and 3.1 in short of the top half. */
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

        // ---- Straight from the Garden pickup corner to the far flower (Dec 6, Red Garden with Hive, after a corner
        // volley: the robot is empty, so it does not stop at the far shoot pose). ----
        /** In line with the far flower and 12.5 in short of it, already facing it. The flower pickup starts here:
         *  the Pollen bar and the intake only come on for the last straight run in. */
        public static final Pose FAR_FLOWER_APPROACH = redPoseFactory.of(48, 113, 90);
        // Control point: keeps the robot near the red wall (x about 23 at y 86, x about 31 at y 102) until it is
        // past the Red HIVE frame (x from 46, y 51 to 90), like wallToFar(), then lets it cut across to x = 48.
        private static final Pose wallToFarFlowerControl = redPoseFactory.of(16, 108, 0);

        /** From the Garden pickup corner to FAR_FLOWER_APPROACH in one curve. Turns from the corner heading to 90 to
         *  its LEFT, through 0 (facing the field centre), the same way round as the other flower paths, so the CELL
         *  never passes behind the turret's stop. The turn is finished by 80 % of the path. */
        public static Path wallToFarFlowerApproach() {
            final double corner = WALL.heading();
            return curve(WALL, wallToFarFlowerControl, FAR_FLOWER_APPROACH).heading(Interpolator.piecewise()
                    .until(0.15, Interpolator.constant(corner))
                    .until(0.5, Interpolator.linear(corner, FACING_ACROSS))
                    .until(0.8, Interpolator.linear(FACING_ACROSS, FACING_UP))
                    .until(1, Interpolator.constant(FACING_UP)));
        }

        /** The last straight run from FAR_FLOWER_APPROACH into the far flower, intake first, facing 90. */
        public static Path approachToFarFlower() {
            return line(FAR_FLOWER_APPROACH, FAR_FLOWER).constant(FAR_FLOWER);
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

        // ---- Red Garden cycle (Dec 8): the paths of RedGardenAutonomous, in the order it drives them:
        //   shootToGarden -> gardenToNearFlowerLineup -> lineupToNearFlower -> nearFlowerToLineup
        //   -> nearFlowerLineupToFarShoot -> farShootToFarFlower -> farFlowerToPark.
        // The robot shoots at START (the shoot pose), in the Garden corner (GARDEN_CORNER), at FAR and in the far flower. ----

        /** Garden pickup corner from the Red Garden 2 tip auto (738303f, Dec 6 15:14): x 13, y 14, facing -97.5.
         *  Red Garden with Hive later moved WALL to y 13.5, -95 (Dec 6, 23:00); this program keeps the earlier spot.
         *  Dec 8: x 12 (was 13), 1 in toward the red wall. By the WALL notes above, the robot's front corner (with the
         *  extended intake) now ends about 1.5 in off the red wall (it was about 2.5). */
        public static final Pose GARDEN_CORNER = redPoseFactory.of(12, 14, -97.5);

        // Dec 9, Red Garden with Hive only (Red Garden keeps GARDEN_CORNER): square into the corner, to try for all
        // four Garden balls: x 9.5, facing -90. The tilted pickup always left the ball in the corner itself. Facing
        // -90 the 18 in robot's side is 0.5 in off the red wall and the middle of the intake mouth is at x 9.5 (about
        // x 10.4 at GARDEN_CORNER). y is the same. The curve in still comes down from the control point at x 13, so
        // the robot closes on the red wall over the last part. The first square pickup (before Dec 6) was at x 9.25.
        public static final Pose GARDEN_CORNER_SQUARE = redPoseFactory.of(9.5, 14, -90);

        /** shootToGarden() ending at GARDEN_CORNER_SQUARE. */
        public static Path shootToGardenSquare() {
            return shootToGarden(GARDEN_CORNER_SQUARE);
        }

        /** gardenToNearFlowerLineup() starting at GARDEN_CORNER_SQUARE. */
        public static Path gardenSquareToNearFlowerLineup() {
            return gardenToNearFlowerLineup(GARDEN_CORNER_SQUARE);
        }

        // Control point of gardenSquareToFar(). Dec 9: (36, 50), was wallToFarControl (15, 105). With that one the
        // robot ran up the red wall at x of about 14 (20:41 run: x 14.0 at y 49.8), so its side was about 5 in off the
        // wall and brushed the red wall flower at y 48. Now it swings out first: centre at about x 24.5 as it passes
        // y 48 (side 15 in off the red wall), widest at about x 27.6 near y 80-88 (side at x 36.6; the Red HIVE frame
        // starts at x 46), then back in to FAR.
        private static final Pose gardenSquareToFarControl = redPoseFactory.of(36, 50, 0);

        /** From GARDEN_CORNER_SQUARE to the far shoot pose, between the red wall flower and the Red HIVE, facing -90
         *  the whole way (for Red Garden with Hive when it does not shoot from the corner). */
        public static Path gardenSquareToFar() {
            return curve(GARDEN_CORNER_SQUARE, gardenSquareToFarControl, FAR).linear(GARDEN_CORNER_SQUARE, FAR);
        }

        /** From the shoot pose (START) into GARDEN_CORNER: gardenPickup() as it was in 738303f, the same curve and
         *  control point (13, 32) with the heading steps 90 -> 0 -> -97.5, ending at the earlier corner spot. */
        public static Path shootToGarden() {
            return shootToGarden(GARDEN_CORNER);
        }

        private static Path shootToGarden(Pose corner) {
            final double up = Math.toRadians(90), across = 0, tilted = corner.heading();
            return curve(START, gardenPickupControl, corner).heading(Interpolator.piecewise()
                    .until(0.1, Interpolator.constant(up))
                    .until(0.4, Interpolator.linear(up, across))
                    .until(0.7, Interpolator.linear(across, tilted))
                    .until(1, Interpolator.constant(tilted)));
        }

        // Near flower, entered straight (Dec 8): the robot faces the red wall (180) and drives straight in, Pollen bar
        // first, with no turning while the bar is near the flower; it backs straight out the same way. All turning is
        // done before NEAR_FLOWER_LINEUP and after it on the way out.
        // NEAR_FLOWER_IN started as an estimate (x 16, from the far flower); y 48 is the old NEAR_FLOWER y.
        // Dec 8: x 12 (was 16): at 16 the robot did not go far enough into the near flower to pick up.
        // Dec 9: x 14 (was 12): at 12 the robot pushed too far toward the red wall and broke the flower bar. The
        // robot's front is now about 5 in off the red wall. Do not go below 14 without checking the bar.
        private static final double FACING_RED_WALL = Math.toRadians(180);
        public static final Pose NEAR_FLOWER_IN = redPoseFactory.of(14, 48, 180);
        /** In line with the near flower, 14.5 in short of it, facing it. */
        public static final Pose NEAR_FLOWER_LINEUP = redPoseFactory.of(28.5, 48, 180);

        // Control point of gardenToNearFlowerLineup(): out toward the field centre, so the robot curves out of the
        // corner and comes up to the lineup spot from below. The curve stays at x 13-30 (Red HIVE starts at x 46).
        private static final Pose gardenToNearFlowerControl = redPoseFactory.of(34, 24, 0);

        /** From the Garden pickup corner to NEAR_FLOWER_LINEUP (about 41 in), facing the red wall when it gets there.
         *  Dec 8: takes the short turn, -97.5 -> 180 to its RIGHT (82.5 deg). It was a 277.5 deg turn to the left, kept
         *  so that the turret aim stayed inside its +/-180 stop; going right, the turret may have to unwind on the way.
         *  Heading by fraction of the path:
         *    0 - 15 %    holds -97.5 while the robot comes out of the corner
         *    15 - 70 %   -97.5 -> -180 (the same as 180)
         *    70 - 100 %  holds 180 into the lineup spot. */
        public static Path gardenToNearFlowerLineup() {
            return gardenToNearFlowerLineup(GARDEN_CORNER);
        }

        private static Path gardenToNearFlowerLineup(Pose from) {
            final double corner = from.heading(), redWallGoingRight = Math.toRadians(-180);
            return curve(from, gardenToNearFlowerControl, NEAR_FLOWER_LINEUP).heading(Interpolator.piecewise()
                    .until(0.15, Interpolator.constant(corner))
                    .until(0.7, Interpolator.linear(corner, redWallGoingRight))
                    .until(1, Interpolator.constant(FACING_RED_WALL)));
        }

        /** Red Garden with Hive (Dec 9), when the look after the first volley says the Hive tipped: from the shoot pose
         *  (START) straight to NEAR_FLOWER_LINEUP (about 40 in), skipping the Garden corner. Turns from 90 to 180 to
         *  its LEFT (a quarter turn): holds 90 for the first 10 % while the back comes off the audience wall, turns
         *  until 70 %, then holds 180 into the lineup spot. The line runs at x 28-36, clear of the Red HIVE (x from 46). */
        public static Path startToNearFlowerLineup() {
            return line(START, NEAR_FLOWER_LINEUP).heading(Interpolator.piecewise()
                    .until(0.1, Interpolator.constant(FACING_UP))
                    .until(0.7, Interpolator.linear(FACING_UP, FACING_RED_WALL))
                    .until(1, Interpolator.constant(FACING_RED_WALL)));
        }

        /** Straight into the near flower from the lineup spot, facing the red wall the whole way (14.5 in). */
        public static Path lineupToNearFlower() {
            return line(NEAR_FLOWER_LINEUP, NEAR_FLOWER_IN).constant(FACING_RED_WALL);
        }

        /** Straight back out of the near flower to the lineup spot, still facing the red wall (14.5 in). */
        public static Path nearFlowerToLineup() {
            return line(NEAR_FLOWER_IN, NEAR_FLOWER_LINEUP).constant(FACING_RED_WALL);
        }

        // Red Garden with Hive only (Dec 9): its own red wall flower spot, x 15.5 (Red Garden keeps NEAR_FLOWER_IN at
        // x 14). The robot never reached x 14: the flower stopped it at x 15.3-15.8 (21:10 and 22:46 runs) and it
        // leaned on the flower bar until the deadline. At 15.5 it stops where it ended up anyway, without pushing.
        // Dec 10: 14.75, halfway between that 15.5 and the 14 before it: the pickup needed to go further forward. The
        // robot will lean on the flower a little again; the drive-in is given up at its deadline either way.
        public static final Pose NEAR_FLOWER_IN_HIVE = redPoseFactory.of(14.75, 48, 180);

        /** lineupToNearFlower() ending at NEAR_FLOWER_IN_HIVE (13 in). */
        public static Path lineupToNearFlowerHive() {
            return line(NEAR_FLOWER_LINEUP, NEAR_FLOWER_IN_HIVE).constant(FACING_RED_WALL);
        }

        /** nearFlowerToLineup() starting at NEAR_FLOWER_IN_HIVE. */
        public static Path nearFlowerToLineupHive() {
            return line(NEAR_FLOWER_IN_HIVE, NEAR_FLOWER_LINEUP).constant(FACING_RED_WALL);
        }

        /** From the near flower lineup spot to the far shoot pose (about 74 in): nearly straight up the field at x 24-28,
         *  clear of the Red HIVE (x from 46). Turns from 180 to -90 to its RIGHT, through 90 and 0 (facing the field
         *  centre): turning left would take the turret aim past -180. Heading by fraction of the path:
         *    0 - 30 %    180 -> 90
         *    30 - 60 %   90 -> 0
         *    60 - 85 %   0 -> -90
         *    85 - 100 %  holds -90 into FAR. */
        public static Path nearFlowerLineupToFarShoot() {
            return line(NEAR_FLOWER_LINEUP, FAR).heading(Interpolator.piecewise()
                    .until(0.3, Interpolator.linear(FACING_RED_WALL, FACING_UP))
                    .until(0.6, Interpolator.linear(FACING_UP, FACING_ACROSS))
                    .until(0.85, Interpolator.linear(FACING_ACROSS, FACING_DOWN))
                    .until(1, Interpolator.constant(FACING_DOWN)));
        }

        // Red Garden with Hive only (Dec 10): a partner that cannot move may sit in the 18 in square just below the
        // red LOADING ZONE (x 0-18, y 76.3-94.3). The Red HIVE frame is on the other side (x from 46, y 51-90), so
        // the gap is 28 in wide and the 18 in robot is 25.5 in across its corners. This control point bows the drive
        // out to x 32 between y 68 and y 90, the middle of the gap.
        private static final Pose lineupToFarShootClearControl = redPoseFactory.of(38, 80, 0);

        /** nearFlowerLineupToFarShoot() for Red Garden with Hive, keeping out of the square below the LOADING ZONE
         *  (about 76 in). The robot does its turning before and after the gap and goes through it square, facing the
         *  field centre: sides at x 23 and 41, 5 in clear of the square and of the HIVE frame. Heading by fraction:
         *    0 - 15 %    180 -> 90
         *    15 - 30 %   90 -> 0      (done at y 68, before the front reaches the square at y 76.3)
         *    30 - 70 %   holds 0      (y 68 to 97.5)
         *    70 - 90 %   0 -> -90
         *    90 - 100 %  holds -90 into FAR. */
        public static Path nearFlowerLineupToFarShootClear() {
            return curve(NEAR_FLOWER_LINEUP, lineupToFarShootClearControl, FAR).heading(Interpolator.piecewise()
                    .until(0.15, Interpolator.linear(FACING_RED_WALL, FACING_UP))
                    .until(0.3, Interpolator.linear(FACING_UP, FACING_ACROSS))
                    .until(0.7, Interpolator.constant(FACING_ACROSS))
                    .until(0.9, Interpolator.linear(FACING_ACROSS, FACING_DOWN))
                    .until(1, Interpolator.constant(FACING_DOWN)));
        }

        /** From the far shoot pose into the far flower: the same tuned curve as pickupFarFlower() (about 36 in). */
        public static Path farShootToFarFlower() {
            return pickupFarFlower();
        }

        // The fifth path, from the far flower to the parking zone, is farFlowerToPark() above.

        // ---- Park and shoot (Dec 9, Red Garden with Hive): the far flower balls are not shot from the flower, where
        // the turret cannot reach the CELL. The robot backs out to a spot that is both a park and a shooting spot. ----
        /** In the top corner of the red LOADING ZONE (x 0-11, y 94.3-117.9) and facing -90 like FAR. The 18 in robot
         *  covers x 6-24, y 109-127: 5 in by 9 in of it is inside the zone, 6 in clear of the red wall and 14 in clear
         *  of the far wall. The launcher is then 39.9 in across and 35.7 in along from the far CELL, between the tuned
         *  shot-map rows (43.3, 37.8) and (33.0, 34.4), so the map gives about 1340. This is the TOP half of the zone;
         *  PARK above is in the bottom half. */
        public static final Pose PARK_SHOOT = redPoseFactory.of(15, 118, -90);

        /** Back out of the far flower to PARK_SHOOT: farFlowerToFar() with this end. Backs straight out at 90 for the
         *  first 30 %, then turns to -90 through 0 (facing the field centre). */
        public static Path farFlowerToParkShoot() {
            return curve(FAR_FLOWER, farFlowerControl, PARK_SHOOT).heading(Interpolator.piecewise()
                    .until(0.3, Interpolator.constant(FACING_UP))
                    .until(0.65, Interpolator.linear(FACING_UP, FACING_ACROSS))
                    .until(1, Interpolator.linear(FACING_ACROSS, FACING_DOWN)));
        }

        // ---- Garden Side Only (Dec 10, Auto Menu): the routine for a partner whose auto needs the far side. After
        // the red wall flower the robot goes back to the shoot pose (START), shoots, and parks in the bottom half of
        // the LOADING ZONE. Not run on the robot yet. ----

        /** Where Garden Side Only takes its last volley: the start spot, but 2 in off the audience wall. START itself
         *  has the 18 in robot's back touching the wall, and a drive that ends in contact with a wall may never
         *  finish. 2 in changes the shot by next to nothing. */
        public static final Pose GARDEN_SIDE_SHOOT = redPoseFactory.of(36, 11, 90);

        /** From the near flower lineup spot back to GARDEN_SIDE_SHOOT, about 38 in: the reverse of
         *  startToNearFlowerLineup(). Turns from 180 back to 90 over the first 70 %, then holds 90 while the robot
         *  backs down toward the audience wall. The shot is not taken at the lineup spot because y 48 is inside the
         *  no-aim zone. */
        public static Path nearFlowerLineupToGardenSideShoot() {
            return line(NEAR_FLOWER_LINEUP, GARDEN_SIDE_SHOOT).heading(Interpolator.piecewise()
                    .until(0.7, Interpolator.linear(FACING_RED_WALL, FACING_UP))
                    .until(1, Interpolator.constant(FACING_UP)));
        }

        // Control point of gardenSideShootToParkBottom(): keeps the robot out in the field until it is past the red
        // wall flower (centre at x 32.6 as it passes y 48, so its side is 23 in off the red wall), then lets it close
        // on the red wall: x 24 at y 76, x 20 at y 85. Its other side never gets past x 42.5 (the Red HIVE frame starts
        // at x 46, from y 51 up, and by then the centre is at x 32 or less).
        private static final Pose gardenSideShootToParkBottomControl = redPoseFactory.of(34, 75, 0);

        /** From GARDEN_SIDE_SHOOT to PARK, the bottom half of the LOADING ZONE (about 88 in), facing 90 the whole
         *  way. It ends in the square below the zone that Red Garden with Hive keeps free for a partner that cannot
         *  move, so it is not for that case. */
        public static Path gardenSideShootToParkBottom() {
            return curve(GARDEN_SIDE_SHOOT, gardenSideShootToParkBottomControl, PARK).constant(FACING_UP);
        }
    }
    public static class RedFlowerPaths {

        // --- "Red Flower" program (Dec 6): wait, shoot from the start, turn round into the far flower, pick up
        //     and shoot there, park in the top half of the loading zone. It uses the far flower control point from
        //     RedGardenPaths, but its own start, flower spot and park path. ---

        /** Start: the middle of the third column of tiles (x = 58.96), facing 90, directly toward the far wall
         *  (y = 141.5), with the robot's front against it. (Dec 6: was the second column, x = 35.375, then facing -90
         *  with the back against the wall.) */
        public static final Pose WAIT_START = redPoseFactory.of(58.96, 132.5, 90);

        /** This program's own far flower pickup spot: 1 in further into the flower than RedGardenPaths.FAR_FLOWER
         *  (y 126). Dec 6: the pickup missed 2 of the 4 Pollen, so it drives in further. */
        // Dec 10: 0.5 in further again, with the other flower pickups (y was 126.5; FAR_FLOWER is now 126).
        public static final Pose WAIT_FAR_FLOWER = redPoseFactory.of(48, 127, 90);

        /** From WAIT_START into the far flower, facing 90 the whole way (no turn): the robot backs off the wall,
         *  dips to about y = 115 as it slides across, then drives the last 8 in straight into the flower, intake
         *  first. */
        public static Path waitStartToFarFlower() {
            return curve(WAIT_START, RedGardenPaths.farFlowerControl, WAIT_FAR_FLOWER)
                    .constant(WAIT_FAR_FLOWER);
        }

        // Control point of farFlowerToFlowerPark(): straight below the flower, so the robot backs out in -y first.
        private static final Pose flowerParkControl = redPoseFactory.of(48, 108, 0);

        /** From the far flower to the Flower-side park pose (the top half of the loading zone): backs straight out of
         *  the flower, then curves across to the red wall, turning from 90 to the park pose's heading. */
        public static Path farFlowerToFlowerPark() {
            return curve(WAIT_FAR_FLOWER, flowerParkControl, POSE_PARK_RED_FLOWER)
                    .linear(WAIT_FAR_FLOWER, POSE_PARK_RED_FLOWER);
        }

        /** Dec 10 (Auto Menu, Flower routine): its start. The same spot as WAIT_START, the middle of the third column
         *  of tiles, but facing -90 (away from the far wall, toward the audience) with the robot's BACK against the
         *  far wall. The turret then aims about 0 at the far CELL, the middle of its travel (facing 90 it was at
         *  -177, 3 deg from its stop). Red Flower keeps WAIT_START. */
        public static final Pose MENU_FLOWER_START = redPoseFactory.of(58.96, 132.5, -90);

        /** From MENU_FLOWER_START into the far flower: waitStartToFarFlower() with a turn. Holds -90 for the first
         *  10 % (by then the centre is at y 127, 14.5 in off the far wall, so the 18 in robot can turn without a
         *  corner touching it), turns half a turn to 90 by 70 % (centre at y 117), through 0 (facing the field
         *  centre), then drives the rest straight in, intake first. Not run on the robot yet. */
        public static Path menuFlowerStartToFarFlower() {
            return curve(MENU_FLOWER_START, RedGardenPaths.farFlowerControl, WAIT_FAR_FLOWER).heading(Interpolator.piecewise()
                    .until(0.1, Interpolator.constant(Math.toRadians(-90)))
                    .until(0.4, Interpolator.linear(Math.toRadians(-90), 0))
                    .until(0.7, Interpolator.linear(0, Math.toRadians(90)))
                    .until(1, Interpolator.constant(Math.toRadians(90))));
        }

        /** Dec 10 (Auto Menu, Flower routine): where it parks and shoots the flower balls. RedGardenPaths.PARK_SHOOT
         *  (15, 118) moved 2 in closer to the red wall and 3 in toward the far wall: the 18 in robot covers x 4-22,
         *  y 112-130, so 7 in by 6 in of it is inside the LOADING ZONE (x 0-11, y 94.3-117.9), 4 in clear of the red
         *  wall and 11.5 in clear of the far wall. Garden with Hive keeps PARK_SHOOT. */
        public static final Pose MENU_FLOWER_PARK_SHOOT = redPoseFactory.of(13, 121, -90);

        /** Dec 10 (Auto Menu, Flower routine, no tip seen): where it parks without shooting. POSE_PARK_RED_FLOWER
         *  (14, 117.75) moved 2 in closer to the red wall and 3 in toward the far wall, same heading: the corner
         *  nearest the red wall is at x 1.3, and the robot reaches down to y 110, 8 in into the zone. */
        public static final Pose MENU_FLOWER_PARK = redPoseFactory.of(12, 120.7512, 11.9656);

        /** Dec 10 (Auto Menu, Flower routine): back out of this program's far flower spot to MENU_FLOWER_PARK_SHOOT,
         *  the park-and-shoot spot in the top half of the LOADING ZONE. RedGardenPaths.farFlowerToParkShoot() from
         *  WAIT_FAR_FLOWER (1 in deeper in the flower): backs straight out at 90 for the first 30 %, then turns to
         *  -90 through 0. */
        public static Path farFlowerToParkShoot() {
            return curve(WAIT_FAR_FLOWER, RedGardenPaths.farFlowerControl, MENU_FLOWER_PARK_SHOOT).heading(Interpolator.piecewise()
                    .until(0.3, Interpolator.constant(Math.toRadians(90)))
                    .until(0.65, Interpolator.linear(Math.toRadians(90), 0))
                    .until(1, Interpolator.linear(0, Math.toRadians(-90))));
        }

        // Control point of waitStartToFlowerPark(): below and a little toward the red wall, so the robot first backs
        // off the far wall (its front starts against it) and only then goes across.
        private static final Pose waitStartToFlowerParkControl = redPoseFactory.of(50, 118, 0);

        /** Dec 10 (Auto Menu, Flower routine, when no Hive tip is seen in time): from MENU_FLOWER_START straight
         *  to the Flower-side park pose, without shooting, about 48 in. Holds -90 for the first 25 % (by then the
         *  centre is at y 126, 15 in off the far wall, so the 18 in robot can turn without its corner touching it),
         *  then turns the 102 deg to the park pose's heading, through 0. Not run on the robot yet. */
        public static Path waitStartToFlowerPark() {
            return curve(MENU_FLOWER_START, waitStartToFlowerParkControl, MENU_FLOWER_PARK).heading(Interpolator.piecewise()
                    .until(0.25, Interpolator.constant(MENU_FLOWER_START.heading()))
                    .until(1, Interpolator.linear(MENU_FLOWER_START.heading(), MENU_FLOWER_PARK.heading())));
        }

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
    // Blue Garden auto paths (Dec 6): a copy of RedGardenPaths rotated 180 deg about the field centre (70.75, 70.75).
    // Every pose is written with the RED numbers and blue180 turns it (x -> 141.5 - x, y -> 141.5 - y, heading + 180),
    // so to copy a Red change over, repeat the same numbers here. The headings inside the paths are Red's + 180 too.
    // A rotation keeps left and right the same, so the robot and turret turn the same way round as on Red.
    // See RedGardenPaths for what each pose, control point and path is for.
    public static class BlueGardenPaths {

        private static final double FAR_FLOWER_HEADING = 90;
        private static final double NEAR_FLOWER_HEADING = Math.toDegrees(Math.atan2(48 - 12, 12 - 36));

        public static final Pose START = blue180.of(36, 9, 90);
        public static final Pose WALL = blue180.of(13, 14, -97.5);
        public static final Pose FAR = blue180.of(24, 121.7, -90);
        public static final Pose FAR_FLOWER = blue180.of(48, 125.5, FAR_FLOWER_HEADING);
        public static final Pose NEAR = blue180.of(36, 12, NEAR_FLOWER_HEADING);
        public static final Pose NEAR_FLOWER = blue180.of(12, 48, NEAR_FLOWER_HEADING);
        public static final Pose PARK = blue180.of(12, 94, 90);

        private static final Pose gardenPickupControl = blue180.of(13, 32, 0);

        public static Path gardenPickup() {
            final double up = Math.toRadians(90 + 180), across = Math.toRadians(180), tilted = Math.toRadians(-97.5 + 180);
            return curve(START, gardenPickupControl, WALL).heading(Interpolator.piecewise()
                    .until(0.1, Interpolator.constant(up))
                    .until(0.4, Interpolator.linear(up, across))
                    .until(0.7, Interpolator.linear(across, tilted))
                    .until(1, Interpolator.constant(tilted)));
        }

        private static final Pose wallToFarControl = blue180.of(15, 105, 0);

        public static Path wallToFar() {
            return curve(WALL, wallToFarControl, FAR).linear(WALL, FAR);
        }

        private static final Pose farFlowerControl = blue180.of(48, 102, 0);

        private static final double FACING_DOWN = Math.toRadians(-90 + 180), FACING_ACROSS = Math.toRadians(180), FACING_UP = Math.toRadians(90 + 180);

        public static Path pickupFarFlower() {
            return curve(FAR, farFlowerControl, FAR_FLOWER).heading(Interpolator.piecewise()
                    .until(0.35, Interpolator.linear(FACING_DOWN, FACING_ACROSS))
                    .until(0.7, Interpolator.linear(FACING_ACROSS, FACING_UP))
                    .until(1, Interpolator.constant(FACING_UP)));
        }

        public static Path farFlowerToFar() {
            return curve(FAR_FLOWER, farFlowerControl, FAR).heading(Interpolator.piecewise()
                    .until(0.3, Interpolator.constant(FACING_UP))
                    .until(0.65, Interpolator.linear(FACING_UP, FACING_ACROSS))
                    .until(1, Interpolator.linear(FACING_ACROSS, FACING_DOWN)));
        }

        public static Path farToNear() {
            return line(FAR, NEAR).linear(FAR, NEAR);
        }

        public static Path pickupNearFlower() {
            return line(NEAR, NEAR_FLOWER).constant(NEAR);
        }

        public static Path nearFlowerToNear() {
            return line(NEAR_FLOWER, NEAR).constant(NEAR);
        }

        public static Path farToPark() {
            return line(FAR, PARK).heading(Interpolator.piecewise()
                    .until(0.5, Interpolator.linear(FACING_DOWN, FACING_ACROSS))
                    .until(1, Interpolator.linear(FACING_ACROSS, FACING_UP)));
        }

        public static Path nearToPark() {
            return line(NEAR, PARK).linear(NEAR, PARK);
        }

        public static Path farFlowerToPark() {
            return curve(FAR_FLOWER, farFlowerControl, PARK).constant(PARK);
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
