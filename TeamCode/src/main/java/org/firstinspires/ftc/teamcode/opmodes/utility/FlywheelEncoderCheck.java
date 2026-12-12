package org.firstinspires.ftc.teamcode.opmodes.utility;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * Checks that the flywheel (Pollen launcher) motor's encoder is read. Runs the flywheel at 0.3 for 1.5 s, which
 * reaches a few hundred ticks/s; the transfer and gate are not driven, so nothing is launched.
 * See {@link MotorCheckBase}.
 */
@Disabled   // Dec 11 2026: hidden for competition; remove this line to use it
@TeleOp(name = "Flywheel Encoder Check", group = "Utility")
public class FlywheelEncoderCheck extends MotorCheckBase {
    public FlywheelEncoderCheck() {
        // FORWARD as in LauncherSubsystem.
        super("FlywheelEncoderCheck", "pollenLauncherMotor", DcMotorSimple.Direction.FORWARD, true, 0.3, 1.5, 100);
    }
}
