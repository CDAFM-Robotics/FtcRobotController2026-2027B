package org.firstinspires.ftc.teamcode.opmodes.testing;

import com.bylazar.configurables.annotations.Configurable;
import com.cdarobotics.cdalib.opmodes.ModularOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;

/**
 * Test for the "full" light (goBILDA LED headlight, Control Hub servo port 5, config name "pollenFullLight").
 * Only the intake and the transfer run; the robot does not drive, aim or shoot.
 *
 * Two modes, switched with gamepad1 Triangle / Y:
 *   MANUAL      Cross / A toggles the light on and off. Checks the wiring, the config and the brightness values.
 *   BALL COUNT  the light follows the ball counter, exactly as in Whole Bot Test: on at 4 Pollen, off otherwise.
 *
 * gamepad1
 *   Triangle / Y    switch mode (starts in MANUAL, light off)
 *   Cross / A       MANUAL mode: light on / off
 *   right trigger   intake forward + transfer belt (balls are counted while this is held)
 *   left trigger    intake reverse (belt off, nothing counted)
 *   right bumper    hold: open the Pollen gate with the belt running. Opening the gate resets the count to 0.
 *   Square / X      reset the count to 0
 *
 * The flywheel does not run here, so an open gate lets balls roll out instead of launching them.
 */
@Configurable
@Disabled   // Dec 11 2026: hidden for competition; remove this line to use it
@TeleOp(name = "Full Light Test", group = "Testing")
public class FullLightTest extends ModularOpMode {

    public static double intakeSpeed = 1.0;
    public static double transferPower = 1.0;
    public static double triggerThreshold = 0.1;

    private IntakeSubsystem intakeSubsystem;
    private TransferSubsystem transferSubsystem;

    private boolean ballCountMode = false;   // false = MANUAL
    private boolean manualOn = false;

    @Override
    protected void preload() {
        intakeSubsystem = new IntakeSubsystem(
                hardwareMap, telemetry, "intakeMotor", "leftExtenderServo", "rightExtenderServo", "wedgeServo");
        intakeSubsystem.setBindings(bindingManager,
                () -> intakeReversing() ? -intakeSpeed : (intakeRunning() ? intakeSpeed : 0.0),
                () -> false,    // extender stays retracted
                () -> false,    // Flower bar stays up
                () -> false);
        registerSubsystem(intakeSubsystem);

        transferSubsystem = new TransferSubsystem(hardwareMap, "transferMotor", "pollenGateServo");
        transferSubsystem.setBindings(bindingManager,
                () -> intakeRunning() || gateOpen(),   // belt
                this::gateOpen);                       // gate
        transferSubsystem.setFeedHold(() -> true);     // no automatic nudge: the belt runs only on the rule above
        transferSubsystem.setFeedPower(() -> transferPower);
        transferSubsystem.setBallCountEnabled(this::intakeRunning);
        transferSubsystem.setFullLightOverride(false); // MANUAL mode, light off
        registerSubsystem(transferSubsystem);
    }

    private boolean intakeReversing() { return gamepad1.left_trigger > triggerThreshold; }
    private boolean intakeRunning()   { return !intakeReversing() && gamepad1.right_trigger > triggerThreshold; }
    private boolean gateOpen()        { return gamepad1.right_bumper; }

    @Override
    public void loop() {
        if (gamepad1.yWasPressed()) ballCountMode = !ballCountMode;
        if (gamepad1.aWasPressed() && !ballCountMode) manualOn = !manualOn;
        if (gamepad1.xWasPressed()) transferSubsystem.resetBallCount();

        // BALL COUNT mode hands the light back to the counter; MANUAL forces it to what Cross last chose.
        transferSubsystem.setFullLightOverride(ballCountMode ? null : manualOn);

        telemetry.addData("Mode (Triangle switches)", ballCountMode ? "BALL COUNT: light on at "
                + TransferSubsystem.maxBallsInTransfer + " Pollen" : "MANUAL: Cross toggles the light");
        telemetry.addData("Light", "%s%s", transferSubsystem.isFullLightOn() ? "ON" : "off",
                transferSubsystem.isFullLightConfigured() ? "" : "   (NOT CONFIGURED: no Servo named pollenFullLight)");
        telemetry.addData("Balls counted", "%d of %d", transferSubsystem.getBallCount(), TransferSubsystem.maxBallsInTransfer);
        telemetry.addData("Intake sensor", !transferSubsystem.isIntakeSensorConfigured() ? "NOT CONFIGURED (intakeColorSensor)"
                : String.format("%.2f cm, %s", transferSubsystem.getIntakeSensorDistance(),
                        transferSubsystem.isBallAtIntakeSensor() ? "BALL" : "clear"));
        telemetry.addData("Intake / gate", "%s / %s",
                intakeReversing() ? "REVERSE" : (intakeRunning() ? "RUNNING (counting)" : "off"),
                gateOpen() ? "OPEN" : "closed");
        telemetry.addLine("gp1: Triangle mode | Cross light on/off (manual) | RT intake | LT reverse | RB open gate | Square reset count");

        super.loop();
    }
}
