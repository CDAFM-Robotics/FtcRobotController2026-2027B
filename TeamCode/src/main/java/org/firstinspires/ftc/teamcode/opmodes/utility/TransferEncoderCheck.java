package org.firstinspires.ftc.teamcode.opmodes.utility;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * Checks that the transfer motor's encoder is read. On Dec 7 2026, after a re-wire, it read 0 all session (a broken
 * encoder cable) and the transfer velocity loop ran at full power. Runs the transfer motor forward at 0.3 for 1.5 s.
 * See {@link MotorCheckBase}.
 */
@Disabled   // Dec 11 2026: hidden for competition; remove this line to use it
@TeleOp(name = "Transfer Encoder Check", group = "Utility")
public class TransferEncoderCheck extends MotorCheckBase {
    public TransferEncoderCheck() {
        // REVERSE as in TransferSubsystem.
        super("TransferEncoderCheck", "transferMotor", DcMotorSimple.Direction.REVERSE, true, 0.3, 1.5, 100);
    }
}
