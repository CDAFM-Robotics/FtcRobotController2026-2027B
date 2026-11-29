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
 *   right trigger   held: intake forward, extender at INIT (furthest in)
 *   right bumper    held: intake forward, extender at retracted
 *   left bumper     held: intake forward, extender out
 *   Circle / B      press to toggle Flower pickup: bar down, intake forward, extender at retracted
 *   left trigger    held: intake in reverse, extender at retracted (the transfer does not run for this)
 *   Triangle / Y    press: restart the extender servos after they have shut themselves off
 *   Nothing held (and Flower pickup off): intake stopped, extender at retracted. Retracted beats extended if both are asked for.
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
                () -> intakeReversing() ? -intakeMotorSpeed : (intakeRunning() ? intakeMotorSpeed : 0.0),
                this::extenderOut,
                this::flowerBar,
                this::extenderInit);   // nothing held: retracted (IntakeSubsystem's default)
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

    // gp1 Circle / B toggles this. Off at Start.
    private boolean flowerMode = false;
    private boolean prevCircle = false;
    private boolean prevTriangle = false;

    /** Flower pickup is toggled on: bar down, intake forward, extender retracted. */
    private boolean flowerBar() {
        return flowerMode;
    }

    /** gp1 RB, the Flower bar (Circle) or reverse (LT) held: extender at its retracted position. */
    private boolean extenderRetracted() {
        return gamepad1.right_bumper || flowerBar() || intakeReversing();
    }

    /** gp1 RT held, and nothing asking for retracted or extended: extender at INIT (furthest in). */
    private boolean extenderInit() {
        return gamepad1.right_trigger > triggerThreshold && !extenderRetracted() && !gamepad1.left_bumper;
    }

    /** gp1 LB held, and nothing asking for retracted: extender out. */
    private boolean extenderOut() {
        return gamepad1.left_bumper && !extenderRetracted();
    }

    /** gp1 LT held: intake in reverse. Beats the forward controls. */
    private boolean intakeReversing() {
        return gamepad1.left_trigger > triggerThreshold;
    }

    /** The intake motor runs forward while any gp1 intake control is pressed (and reverse is not). */
    private boolean intakeRunning() {
        return !intakeReversing() && (gamepad1.right_trigger > triggerThreshold || gamepad1.right_bumper
                || flowerBar() || gamepad1.left_bumper);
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
        prevCircle = gamepad1.b;   // B picks Red before Start; don't let that press toggle Flower pickup at Start
        localizerSubsystem.addTelemetry(telemetry);
    }

    @Override
    public void loop() {
        LoopProfiler.begin();

        // gp1 Circle / B: toggle Flower pickup on each press.
        boolean circleNow = gamepad1.b;
        if (circleNow && !prevCircle) flowerMode = !flowerMode;
        prevCircle = circleNow;

        // gp1 Triangle / Y: restart the extender servos (signal off for a moment, then on again).
        boolean triangleNow = gamepad1.y;
        if (triangleNow && !prevTriangle) intakeSubsystem.restartExtender();
        prevTriangle = triangleNow;

        localizerSubsystem.addTelemetry(telemetry);
        shooterSubsystem.addTelemetry(telemetry);
        telemetry.addData("Gate", gateOpen() ? "OPEN"
                : (shooting() ? "waiting for flywheel" : "closed"));
        telemetry.addData("Intake", "%s   extender %s   Flower bar %s",
                intakeReversing() ? "REVERSE" : (intakeRunning() ? "RUNNING" : "off"),
                extenderOut() ? "OUT" : (extenderInit() ? "init" : "retracted"),
                intakeSubsystem.isWedgeDown() ? "DOWN" : (flowerMode ? "lowering" : "up"));
        if (intakeSubsystem.isExtenderRestarting()) telemetry.addLine("Extender servos restarting...");
        telemetry.addData("Transfer", transferSubsystem.getMode());
        telemetry.addLine("gp1: RT intake (init) | RB intake (retracted) | LB intake (extended) | Circle Flower pickup on/off | LT reverse | Triangle restart extender | hold Share: reset position");
        telemetry.addLine("gp2: RB spin up | RT shoot");

        LoopProfiler.mark("opmode");
        super.loop();
        LoopProfiler.end();
    }
}
