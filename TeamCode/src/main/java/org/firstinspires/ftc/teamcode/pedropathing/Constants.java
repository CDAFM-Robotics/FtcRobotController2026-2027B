package org.firstinspires.ftc.teamcode.pedropathing;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Robot configuration for Pedro Pathing 3.0.
 *
 * <p>Pedro 3 builds a {@link Follower} from three explicit pieces — a drivetrain, a localizer and a
 * following algorithm — instead of the 2.x {@code FollowerBuilder}/{@code FollowerConstants}. Each
 * piece is configured below and assembled in {@link #createFollower(HardwareMap)}.
 *
 * <p>The localizer and Foresight blocks hold tuned values (Pinpoint Tuner and Foresight Tuner, Dec 1, 2026).
 * To re-tune, run the AutoTune procedures registered in {@link Tuning} <b>in this order</b>; each
 * produces the values the next one needs:
 *
 * <ol>
 *   <li><b>Mecanum Tuner</b> → the four {@code *Direction} values in {@link #drivetrainConfig}.
 *   <li><b>Pinpoint Tuner</b> → the pod directions and offsets in {@link #localizerConfig}.
 *   <li><b>Foresight Tuner</b> → the whole of {@link #foresightConfig}.
 *   <li><b>Tests</b> → verifies the result.
 * </ol>
 *
 * <p>Each tuner ends on a page of generated Java. Paste it over the matching block below.
 */
public class Constants {
    /**
     * Drivetrain: four-motor mecanum.
     *
     * <p>Motor names carried over from the previous drive-encoder config. Left side reversed
     * (mirror-mounted motors). Re-run the Mecanum Tuner if a motor is remounted or rewired.
     */
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeftDriveMotor");
        c.frontRightName.set("frontRightDriveMotor");
        c.backLeftName.set("backLeftDriveMotor");
        c.backRightName.set("backRightDriveMotor");

        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    /**
     * Localizer: goBILDA Pinpoint with 4-bar odometry pods.
     *
     * <p>Replaces the 2.x drive-encoder localizer, which Pedro 3 removed. The pod offsets and
     * directions are the Pinpoint Tuner's output for bot 1.5 (tuned Nov 2026). Re-run the tuner and
     * paste its {@code PinpointConfig} block over this one if a pod is moved.
     *
     * <p>{@code LocalizerSubsystem} (TeleOp) reads this same config, so TeleOp and autonomous always
     * configure the Pinpoint identically. Do not copy these numbers anywhere else.
     *
     * <p>{@code name} must match the Pinpoint's name in the Robot Controller configuration.
     */
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        // Dec 1: Pinpoint Tuner output with both directions switched to REVERSED and both offset signs flipped to
        // match (same pod geometry). The tuner printed FORWARD / FORWARD with -5.446 / 3.167 (and -5.217 / 3.737 on the
        // run before), but with that block deployed the Localization Test counted backwards: forward gave -x and left
        // gave -y, while a 180 deg spin moved x / y by under 1 in (it was 4.9 in with the old 7.449 / -2.694).
        // Do not trust the tuner's direction lines on this robot; check them with the Localization Test.
        // Check 1: push forward -> x goes up, push left -> y goes up.
        // Check 2: spin 180 deg in place - x and y should stay within about an inch.
        c.xPodOffset.set(5.446008396899607);
        c.yPodOffset.set(-3.1673942025252213);

        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);

        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });


    /**
     * Following algorithm: Foresight. Tuned with the Foresight Tuner (Dec 1, 2026).
     *
     * <p>These values are properties of this robot's mass, wheels and battery, so they have no
     * sensible defaults: twelve of {@link ForesightConfig}'s variables throw
     * {@code IllegalStateException} when read unset. After a significant mechanical change, re-run
     * the Foresight Tuner and paste its generated block in place of this lambda body.
     */
    public static ForesightConfig foresightConfig = new ForesightConfig(
        c -> {
            Controller primaryTranslationalForward = Controller.proportional(0.29565820984143243);
            Controller secondaryTranslationalForward = Controller.proportional(0.1092378084035435);
            Controller primaryTranslationalLateral = Controller.proportional(0.41489777810362877);
            Controller secondaryTranslationalLateral = Controller.proportional(0.1532936427364811);

            c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
            c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

            c.coast.set(Controller.proportionalFeedforward(0.012778231368070388));
            c.brake.set(Controller.proportionalFeedforward(0.01086149666285983));

            c.headingFeedback.set(Controller.proportional(5.390559540549541));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0423606314536155, 0.01084699610015268));

            c.linearBrakeCoefficients.set(Matrix.diag(0.08873829910805739, 0.043346131390755265));
            c.quadraticBrakeCoefficients.set(Matrix.diag(0.0016816836480466658, 0.0025990751523786576));

            c.maxAchievableForwardVelocity.set(76.02326434393112);
            c.maxAchievableStrafeVelocity.set(57.408933991034836);
            c.naturalForwardDeceleration.set(29.159992184324196);
            c.naturalStrafeDeceleration.set(69.17922191349918);
        }
    );

    public static Mecanum createDrivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, drivetrainConfig);
    }

    public static PinpointLocalizer createLocalizer(HardwareMap hardwareMap) {
        return new PinpointLocalizer(hardwareMap, localizerConfig);
    }

    /** Builds the Foresight algorithm from {@link #foresightConfig}. */
    public static Foresight createAlgorithm() {
        return new Foresight(foresightConfig);
    }

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new Follower(createLocalizer(hardwareMap), createDrivetrain(hardwareMap), createAlgorithm());
    }
}
