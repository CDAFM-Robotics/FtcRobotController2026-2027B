package org.firstinspires.ftc.teamcode.opmodes.testing;

import com.bylazar.configurables.annotations.Configurable;
import com.cdarobotics.cdalib.opmodes.ModularOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalizerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveTrainSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.util.LoopProfiler;

/**
 * Whole Bot Test (rewritten Nov 28 2026).
 *
 * gamepad1 - drive and intake
 *   sticks          field-centric drive (left stick move, right stick turn)
 *   Share / Back    hold: reset the position to our Garden corner
 *   B / X           before Start only: alliance Red / Blue
 *   right trigger   run the intake
 *   right bumper    pull the intake in (retract the extender)
 *   left bumper     extend the intake
 *   left trigger    Flower bar down while held
 *   The intake motor runs while any of those four is pressed and stops when none is.
 *
 * gamepad2 - shooter
 *   right bumper    spin the flywheel up
 *   right trigger   shoot: the gate opens only while the flywheel is at its target speed
 *
 * The turret always points at our CELL and the flywheel speed comes from the distance table (ShooterSubsystem).
 * The transfer runs whenever the gate is open or the intake is running.
 */
@Configurable
@TeleOp(name = "Whole Bot Test", group = "Testing")
public class WholeBotTest extends ModularOpMode {

    public static double intakeMotorSpeed = 1.0;
    public static double triggerThreshold = 0.1;   // a trigger counts as pressed above this

    private LocalizerSubsystem localizerSubsystem;
    private ShooterSubsystem shooterSubsystem;
    private IntakeSubsystem intakeSubsystem;
    private TransferSubsystem transferSubsystem;
    private MecanumDriveTrainSubsystem mecanumDriveTrainSubsystem;

    // gp1 LB sets this, gp1 RB clears it; the extender stays where it was last sent.
    private boolean extenderOut = false;

    @Override
    protected void preload() {
        // First, so every subsystem after it sees this loop's pose.
        localizerSubsystem = new LocalizerSubsystem(hardwareMap, "pinpoint");
        localizerSubsystem.setBindings(bindingManager,
                () -> gamepad1.back,     // Share / Back, held: position reset (Garden corner)
                () -> false,             // heading-only reset: not on this OpMode
                () -> gamepad1.b,        // before Start: Red
                () -> gamepad1.x,        // before Start: Blue
                gamepad1);
        registerSubsystem(localizerSubsystem);

        // Flywheel + aim + turret. The flywheel spins for gp2 RB, and for gp2 RT so a shot never waits on RB.
        shooterSubsystem = new ShooterSubsystem(hardwareMap, telemetry, localizerSubsystem, "pollenLauncherMotor",
                "pollenLauncherServo", "frontRightDriveMotor", "pollenLauncherServoVoltage");
        shooterSubsystem.setBindings(bindingManager, () -> gamepad2.right_bumper || shooting());
        registerSubsystem(shooterSubsystem);

        intakeSubsystem = new IntakeSubsystem(
                hardwareMap, telemetry, "intakeMotor", "leftExtenderServo", "rightExtenderServo", "wedgeServo");
        intakeSubsystem.setBindings(bindingManager,
                () -> intakeRunning() ? intakeMotorSpeed : 0.0,
                () -> extenderOut,
                this::flowerBar,
                () -> false);
        registerSubsystem(intakeSubsystem);

        transferSubsystem = new TransferSubsystem(hardwareMap, "transferMotor", "pollenGateServo");
        transferSubsystem.setBindings(bindingManager,
                () -> gateOpen() || intakeRunning(),   // belt motor
                this::gateOpen);                       // Pollen gate
        // The belt runs only on the rule above: no automatic nudge when a sensor sees a ball.
        transferSubsystem.setFeedHold(() -> true);
        registerSubsystem(transferSubsystem);

        mecanumDriveTrainSubsystem = new MecanumDriveTrainSubsystem(
                hardwareMap, "frontLeftDriveMotor", "backLeftDriveMotor", "frontRightDriveMotor", "backRightDriveMotor");
        mecanumDriveTrainSubsystem.setBindings(bindingManager,
                () -> -gamepad1.left_stick_y,
                () -> gamepad1.left_stick_x,
                () -> gamepad1.right_stick_x,
                () -> 1,
                localizerSubsystem::getDriveHeading);   // always field-centric, alliance-adjusted
        registerSubsystem(mecanumDriveTrainSubsystem);
    }

    /** gp1 LT: Flower bar down while held. */
    private boolean flowerBar() {
        return gamepad1.left_trigger > triggerThreshold;
    }

    /** The intake motor runs while any gp1 intake control is pressed. */
    private boolean intakeRunning() {
        return gamepad1.right_trigger > triggerThreshold || gamepad1.right_bumper
                || flowerBar() || gamepad1.left_bumper;
    }

    /** gp2 RT: shoot. */
    private boolean shooting() {
        return gamepad2.right_trigger > triggerThreshold;
    }

    /** The gate is open only while shooting with the flywheel at its target speed. */
    private boolean gateOpen() {
        return shooting() && shooterSubsystem.isAtSpeed();
    }

    @Override
    public void init_loop() {
        super.init_loop();
        localizerSubsystem.addTelemetry(telemetry);
    }

    @Override
    public void loop() {
        LoopProfiler.begin();

        // Extender: LB sends it out, RB pulls it in (RB wins if both are held).
        if (gamepad1.left_bumper) extenderOut = true;
        if (gamepad1.right_bumper) extenderOut = false;

        localizerSubsystem.addTelemetry(telemetry);
        shooterSubsystem.addTelemetry(telemetry);
        telemetry.addData("Gate", gateOpen() ? "OPEN"
                : (shooting() ? "waiting for flywheel" : "closed"));
        telemetry.addData("Intake", "%s   extender %s   Flower bar %s", intakeRunning() ? "RUNNING" : "off",
                extenderOut ? "OUT" : "in", intakeSubsystem.isWedgeDown() ? "DOWN" : "up");
        telemetry.addData("Transfer", transferSubsystem.getMode());
        telemetry.addLine("gp1: RT intake | RB pull in | LB extend | LT Flower bar | hold Share: reset position");
        telemetry.addLine("gp2: RB spin up | RT shoot");

        LoopProfiler.mark("opmode");
        super.loop();
        LoopProfiler.end();
    }
}
