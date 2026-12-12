package org.firstinspires.ftc.teamcode.opmodes.utility;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * Runs the intake motor inward at 0.25 for 1.5 s. The intake motor has no encoder, so there is no PASS / FAIL:
 * watch that it turns; the motor current is reported as a sign that it is connected.
 * See {@link MotorCheckBase}.
 */
@Disabled   // Dec 11 2026: hidden for competition; remove this line to use it
@TeleOp(name = "Intake Motor Check", group = "Utility")
public class IntakeMotorCheck extends MotorCheckBase {
    public IntakeMotorCheck() {
        super("IntakeMotorCheck", "intakeMotor", DcMotorSimple.Direction.FORWARD, false, 0.25, 1.5, 0);
    }
}
