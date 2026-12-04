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
 *   right trigger   shoot: the gate opens once the flywheel has held its target speed for gateSettleSec and stays
 *                   open until released
 *   dpad up / down  transfer belt power while spinning up or shooting, +/- transferPowerStep
 *   dpad right/left transfer belt power while only intaking, +/- transferPowerStep
 *
 * The turret always points at our CELL and the flywheel speed comes from the distance table (ShooterSubsystem).
 * The transfer runs at launchTransferPower whenever the flywheel is spinning up or shooting (gp2 RB / RT), and at
 * intakeTransferPower while only the intake is running. They start at 0.7 (shooting) and 1.0 (intake) and are stepped with the gp2 dpad;
 * the stepped values stay until the robot app restarts (same fields as in Panels).
 */
@Configurable
@TeleOp(name = "Whole Bot Test", group = "Testing")
public class WholeBotTest extends ModularOpMode {

    public static double intakeMotorSpeed = 1.0;
    public static double triggerThreshold = 0.1;   // a trigger counts as pressed above this
    public static double intakeTransferPower = 1.0;   // transfer belt power while only the intake is running
    public static double launchTransferPower = 0.7;   // transfer belt power while the flywheel is spinning up or shooting (Dec 1: 1.0 -> 0.7)
    public static double transferPowerStep = 0.05;    // one gp2 dpad press changes a transfer power by this much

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
                // Belt motor: while the intake runs, and for the whole time the flywheel is asked to spin (gp2 RB or
                // RT) - so it is already feeding balls up to the closed gate during spin-up, and keeps running once
                // the gate opens.
                () -> shooterSubsystem.isSpinning() || intakeRunning(),
                this::gateOpen);                       // Pollen gate
        // The belt runs only on the rule above: no automatic nudge when a sensor sees a ball.
        transferSubsystem.setFeedHold(() -> true);
        // Belt power: launchTransferPower while the flywheel is spinning up or shooting, intakeTransferPower while only intaking.
        // The launcher wins when both are happening.
        transferSubsystem.setFeedPower(() -> shooterSubsystem.isSpinning() ? launchTransferPower : intakeTransferPower);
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

    // Gate latch. The gate opens the first time the flywheel reaches its target speed while gp2 RT is held, and then
    // STAYS open until RT is released. (Until Nov 29 it followed "at speed" every loop: each ball slows the wheel for
    // a moment, so the gate shut after every shot and looked like it was closing at random.)
    // gateRecloseDropTicks > 0 brings back a safety re-close: the gate shuts again if the wheel falls that many
    // ticks/s below its target, and re-opens when it is back at speed. 0 = never re-close while RT is held.
    public static double gateRecloseDropTicks = 0;
    // Settle time (Dec 4 2026): the wheel must have been at speed for this long, without a break, before the gate
    // opens. Without it the gate opened the instant the wheel first touched the ready band, still accelerating, and
    // with the belt speed loop the ball is at the wheel 0.1-0.18 s later. In seven such shots the exit speed spread
    // was +/-3.6 % and rose with how late the ball arrived; with the wheel in band 0.4-1.3 s first (driver pre-spin)
    // it was +/-1.3 %. A pre-spin on gp2 RB counts, so RT after a settled pre-spin opens the gate at once. 0 = no wait.
    public static double gateSettleSec = 0.3;
    private boolean gateLatched = false;
    private long atSpeedSinceNs = 0;   // when the wheel last entered the ready band; 0 = not at speed

    /** Run once per loop, before the subsystems update. */
    private void updateGateLatch() {
        long now = System.nanoTime();
        if (!shooterSubsystem.isAtSpeed()) atSpeedSinceNs = 0;
        else if (atSpeedSinceNs == 0) atSpeedSinceNs = now;
        boolean settled = atSpeedSinceNs != 0 && (now - atSpeedSinceNs) >= (long) (gateSettleSec * 1e9);

        if (!shooting()) {
            gateLatched = false;
        } else if (settled) {
            gateLatched = true;
        } else if (gateRecloseDropTicks > 0
                && shooterSubsystem.getCurrentVelocity() < shooterSubsystem.getTargetVelocity() - gateRecloseDropTicks) {
            gateLatched = false;
        }
    }

    /** The gate opens once the flywheel has held its target speed for gateSettleSec, and stays open while gp2 RT is held. */
    private boolean gateOpen() {
        return gateLatched;
    }

    // Ball count (Dec 1). A ball is counted each time the wheel falls more than ballDropTicks below its target; two
    // balls going through together count as one. The count starts again at the next gate opening.
    public static double ballDropTicks = 40;
    public static double ballRecoverTicks = 15;   // the wheel is back from a ball once it is within this of target
    private int ballsShot = 0;
    private boolean wheelInDip = false;

    // Belt travel per volley (Dec 1), to find how many belt encoder ticks it takes to shoot all four balls. The count
    // starts at 0 when the gate opens; ballBeltTicks[i] is the travel when ball i+1 slowed the wheel. The numbers
    // stay on the Driver Station after RT is released and go to the log under "BeltTicks". The wheel reading lags the
    // ball by a few hundredths of a second, so each number is slightly more than the belt really needed.
    private boolean volleyRunning = false;
    private int volleyStartPos = 0;
    private int volleyBeltTicks = 0;
    private final int[] ballBeltTicks = new int[12];

    /** Run once per loop, after updateGateLatch(). */
    private void updateBallCount() {
        int pos = transferSubsystem.getMotorPosition();
        if (!gateLatched) {
            if (volleyRunning) {
                volleyRunning = false;
                com.qualcomm.robotcore.util.RobotLog.dd("BeltTicks", "volley end: balls=%d ticks_at_balls=%s total_while_open=%d",
                        ballsShot, ballBeltTicksText(), volleyBeltTicks);
            }
            wheelInDip = false;
            return;
        }
        if (!volleyRunning) {
            volleyRunning = true;
            volleyStartPos = pos;
            ballsShot = 0;
        }
        volleyBeltTicks = Math.abs(pos - volleyStartPos);
        double below = shooterSubsystem.getTargetVelocity() - Math.abs(shooterSubsystem.getCurrentVelocity());
        if (!wheelInDip && below > ballDropTicks) {
            wheelInDip = true;
            if (ballsShot < ballBeltTicks.length) ballBeltTicks[ballsShot] = volleyBeltTicks;
            ballsShot++;
            com.qualcomm.robotcore.util.RobotLog.dd("BeltTicks", "ball=%d ticks=%d", ballsShot, volleyBeltTicks);
        } else if (wheelInDip && below <= ballRecoverTicks) {
            wheelInDip = false;
        }
    }

    private String ballBeltTicksText() {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < Math.min(ballsShot, ballBeltTicks.length); i++) {
            if (i > 0) sb.append(", ");
            sb.append(ballBeltTicks[i]);
        }
        return sb.length() == 0 ? "-" : sb.toString();
    }

    /** One dpad step of a transfer power, kept within 0..1 and rounded so repeated steps do not drift. */
    private static double stepTransferPower(double power, int direction) {
        double stepped = power + direction * transferPowerStep;
        return Math.max(0, Math.min(1, Math.round(stepped * 1000) / 1000.0));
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
        updateGateLatch();
        updateBallCount();
        telemetry.addData("Shooting belt", "%.2f   balls counted %d", launchTransferPower, ballsShot);
        telemetry.addData("Belt ticks", "at each ball: %s   total with gate open: %d", ballBeltTicksText(), volleyBeltTicks);

        // gp1 Circle / B: toggle Flower pickup on each press.
        boolean circleNow = gamepad1.b;
        if (circleNow && !prevCircle) flowerMode = !flowerMode;
        prevCircle = circleNow;

        // gp2 dpad: step the transfer belt power. Up/down = while launching, right/left = while only intaking.
        if (gamepad2.dpadUpWasPressed())    launchTransferPower = stepTransferPower(launchTransferPower, +1);
        if (gamepad2.dpadDownWasPressed())  launchTransferPower = stepTransferPower(launchTransferPower, -1);
        if (gamepad2.dpadRightWasPressed()) intakeTransferPower = stepTransferPower(intakeTransferPower, +1);
        if (gamepad2.dpadLeftWasPressed())  intakeTransferPower = stepTransferPower(intakeTransferPower, -1);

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
        telemetry.addData("Belt", "%.0f / %.0f ticks/s   power %.2f", transferSubsystem.getBeltVelocity(),
                transferSubsystem.getBeltTargetVelocity(), transferSubsystem.getBeltPower());
        telemetry.addData("Transfer power", "launching %.2f (gp2 dpad up/down)   intaking %.2f (gp2 dpad right/left)",
                launchTransferPower, intakeTransferPower);
        telemetry.addLine("gp1: RT intake (init) | RB intake (retracted) | LB intake (extended) | Circle Flower pickup on/off | LT reverse | Triangle restart extender | hold Share: reset position");
        telemetry.addLine("gp2: RB spin up | RT shoot | dpad up/down: launch transfer power | dpad right/left: intake transfer power");

        LoopProfiler.mark("opmode");
        super.loop();
        LoopProfiler.end();
    }
}
