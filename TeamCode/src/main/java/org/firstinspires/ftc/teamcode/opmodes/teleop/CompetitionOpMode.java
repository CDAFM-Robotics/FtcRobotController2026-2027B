package org.firstinspires.ftc.teamcode.opmodes.teleop;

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
 * Competition TeleOp. This file is a copy of Whole Bot Test, taken Dec 11 2026; everything below describes both.
 * (Whole Bot Test was rewritten Nov 28 2026.)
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
 *   Gamepad 1 rumbles once when the robot holds 4 Pollen (when the full light comes on).
 *
 * gamepad2 - shooter
 *   right bumper    spin the flywheel up; gamepad 2 rumbles when the flywheel reaches its target speed
 *   right trigger   shoot: the gate opens once the flywheel has held its target speed for gateSettleSec and stays
 *                   open until released
 *   dpad up / down  flywheel speed, +/- flywheelTrimStep (20 ticks/s) on top of the shot map, at every position
 *   dpad right/left transfer belt power while only intaking, +/- transferPowerStep
 *   Triangle / Cross (Y / A)  transfer belt speed while spinning up or shooting, +/- transferPowerStep
 *
 * The turret always points at our CELL and the flywheel speed comes from the distance table (ShooterSubsystem).
 * The transfer runs at launchTransferPower whenever the flywheel is spinning up or shooting (gp2 RB / RT), and at
 * intakeTransferPower while only the intake is running. They start at 0.65 (shooting) and 1.0 (intake). The intake one is
 * stepped with gp2 dpad right/left, the shooting one with gp2 Triangle / Cross. Both stay until the robot app restarts
 * (same fields as in Panels). With the gate open the shooting value is a fraction of TransferSubsystem.beltMaxVelocity.
 */
@Configurable
// Competition TeleOp: a copy of WholeBotTest, synced Dec 11 2026. Keep the two in sync - test changes in WholeBotTest first.
@TeleOp(name = "Competition TeleOp", group = "0Competition")
public class CompetitionOpMode extends ModularOpMode {

    public static double intakeMotorSpeed = 1.0;
    // Reverse runs slower than intake so a ball is dropped just outside the robot, not thrown. 0.4 is a first guess
    // (Dec 4, not measured); change it in Panels.
    public static double intakeReverseSpeed = 0.4;
    public static double triggerThreshold = 0.1;   // a trigger counts as pressed above this
    public static double intakeTransferPower = 1.0;   // transfer belt power while only the intake is running
    public static double launchTransferPower = 0.65;  // transfer belt power while the flywheel is spinning up or shooting (Dec 1: 1.0 -> 0.7; Dec 5: 0.75, then 0.80; Dec 7: 0.65, the same as the autos = 1560 ticks/s with the gate open: fewer last-ball stalls, same wheel sag)
    public static double flywheelTrimStep = 20;       // one gp2 dpad up/down press changes the flywheel speed by this many ticks/s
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
        shooterSubsystem.setBindings(bindingManager, () -> spinRequested() || flywheelHolding());
        registerSubsystem(shooterSubsystem);

        intakeSubsystem = new IntakeSubsystem(
                hardwareMap, telemetry, "intakeMotor", "leftExtenderServo", "rightExtenderServo", "wedgeServo");
        intakeSubsystem.setBindings(bindingManager,
                () -> intakeReversing() ? -intakeReverseSpeed : (intakeRunning() ? intakeMotorSpeed : 0.0),
                this::extenderOut,
                this::flowerBar,
                this::extenderInit);   // nothing held: retracted (IntakeSubsystem's default)
        registerSubsystem(intakeSubsystem);

        transferSubsystem = new TransferSubsystem(hardwareMap, "transferMotor", "pollenGateServo");
        transferSubsystem.setBindings(bindingManager,
                // Belt motor: while the intake runs, and for the whole time the flywheel is asked to spin (gp2 RB or
                // RT) - so it is already feeding balls up to the closed gate during spin-up, and keeps running once
                // the gate opens.
                // (Not during the flywheel hold after RT is let go: the gate is shut then, so the belt stops.)
                () -> spinRequested() || intakeRunning(),
                this::gateOpen);                       // Pollen gate
        // The belt runs only on the rule above: no automatic nudge when a sensor sees a ball.
        transferSubsystem.setFeedHold(() -> true);
        // Belt power: launchTransferPower while the flywheel is spinning up or shooting, intakeTransferPower while only intaking.
        // The launcher wins when both are happening.
        transferSubsystem.setFeedPower(() -> spinRequested() ? launchTransferPower : intakeTransferPower);
        // Balls are counted into the transfer only while the intake runs forward.
        transferSubsystem.setBallCountEnabled(this::intakeRunning);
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

    /** gp2 RB or RT held: the drivers are asking for the flywheel (and the belt) right now. */
    private boolean spinRequested() {
        return gamepad2.right_bumper || shooting();
    }

    // Flywheel hold (Dec 5): after gp2 RT is let go the flywheel stays at its target speed for this long, so a ball
    // still on its way through gets full speed and a quick second pull of RT does not wait for a spin-up. Only the
    // flywheel: the gate shuts and the belt stops the moment RT is released, as before. 0 = stop at once.
    public static double flywheelHoldSec = 1.0;
    private long lastShootingNs = 0;   // last loop gp2 RT was held; 0 = not since INIT

    /** gp2 RT was let go less than flywheelHoldSec ago. */
    private boolean flywheelHolding() {
        return lastShootingNs != 0 && (System.nanoTime() - lastShootingNs) < (long) (flywheelHoldSec * 1e9);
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

    // At-speed rumble (Dec 7): gamepad 2 rumbles once, for this long, each time the flywheel reaches its target speed
    // while gp2 RB is held (the same "at speed" the gate uses: within the ready band of the target). It rumbles again
    // only after the wheel has dropped out of the band or RB has been released. 0 = no rumble.
    public static int atSpeedRumbleMs = 300;
    private boolean rbAtSpeedPrev = false;

    /** Run once per loop. */
    private void updateAtSpeedRumble() {
        boolean rbAtSpeed = gamepad2.right_bumper && shooterSubsystem.isAtSpeed();
        if (rbAtSpeed && !rbAtSpeedPrev && atSpeedRumbleMs > 0) gamepad2.rumble(atSpeedRumbleMs);
        rbAtSpeedPrev = rbAtSpeed;
    }

    // Full rumble (Dec 8): gamepad 1 (the driver) rumbles once, for this long, when the ball counter reaches
    // maxBallsInTransfer (4) - the same moment the full light comes on. It rumbles again only after the count has
    // dropped (the gate opening resets it). 0 = no rumble.
    public static int fullRumbleMs = 400;
    private boolean fullPrev = false;

    /** Run once per loop. */
    private void updateFullRumble() {
        boolean full = transferSubsystem.getBallCount() >= TransferSubsystem.maxBallsInTransfer;
        if (full && !fullPrev && fullRumbleMs > 0) gamepad1.rumble(fullRumbleMs);
        fullPrev = full;
    }

    /** Run once per loop, before the subsystems update. */
    private void updateGateLatch() {
        long now = System.nanoTime();
        if (shooting()) lastShootingNs = now;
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
        return gateLatched && !gateSweeping;
    }

    // Gate sweep (Dec 5 2026). The last ball of a feed has nothing behind it to push it across the gap between the
    // transfer and the flywheel, and often stops there until the gate closes and knocks it into the wheel (in the
    // Dec 5 bench videos that took 1-3.5 s, waiting for the driver to let go of RT). So once per RT pull, when feeding
    // has clearly stopped, the gate closes by itself for a moment and re-opens if RT is still held. "Feeding has
    // stopped" = the transfer has turned gateSweepMinBeltTicks since the gate opened (a ball needs about 100) AND the
    // wheel has been at speed for gateSweepQuietSec without a break since then. It does not try to tell whether a
    // ball is really stuck: with nothing there the sweep does nothing.
    // To switch it off: set gateSweepEnabled = false here and deploy (or untick it in Panels for a quick try).
    public static boolean gateSweepEnabled = true;
    public static double gateSweepMinBeltTicks = 700;
    public static double gateSweepQuietSec = 0.15;
    public static double gateSweepHoldSec = 0.25;   // how long the gate stays closed for the sweep
    private boolean gateSweeping = false;
    private boolean gateSweepDone = false;   // one sweep per RT pull
    private boolean gateWasLatched = false;
    private int gateOpenBeltPos = 0;         // transfer encoder when the gate opened
    private long gateSweepUntilNs = 0;
    private long gateQuietSinceNs = 0;       // wheel at speed since, counted from the gate opening; 0 = not at speed
    private int gateSweeps = 0;

    /** Run once per loop, after updateGateLatch(). */
    private void updateGateSweep() {
        long now = System.nanoTime();
        if (!gateLatched) {
            gateWasLatched = false;
            gateSweeping = false;
            gateSweepDone = false;
            gateQuietSinceNs = 0;
            return;
        }
        if (!gateWasLatched) {
            gateWasLatched = true;
            gateOpenBeltPos = transferSubsystem.getMotorPosition();
        }
        if (gateSweeping) {
            if (now >= gateSweepUntilNs) {
                gateSweeping = false;
                com.qualcomm.robotcore.util.RobotLog.dd("GateSweep", "end: gate re-opens");
            }
            return;
        }
        if (!shooterSubsystem.isAtSpeed()) gateQuietSinceNs = 0;
        else if (gateQuietSinceNs == 0) gateQuietSinceNs = now;
        if (!gateSweepEnabled || gateSweepDone) return;
        int beltTicks = Math.abs(transferSubsystem.getMotorPosition() - gateOpenBeltPos);
        boolean quiet = gateQuietSinceNs != 0 && (now - gateQuietSinceNs) >= (long) (gateSweepQuietSec * 1e9);
        if (quiet && beltTicks >= gateSweepMinBeltTicks) {
            gateSweeping = true;
            gateSweepDone = true;
            gateSweepUntilNs = now + (long) (gateSweepHoldSec * 1e9);
            gateSweeps++;
            com.qualcomm.robotcore.util.RobotLog.dd("GateSweep", "start: belt_ticks=%d wheel=%.0f hold_ms=%.0f",
                    beltTicks, shooterSubsystem.getCurrentVelocity(), gateSweepHoldSec * 1000);
        }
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
        updateGateSweep();
        updateAtSpeedRumble();
        updateFullRumble();
        telemetry.addData("Gate sweep", "%s   sweeps %d", gateSweepEnabled ? "ON" : "off", gateSweeps);

        // gp1 Circle / B: toggle Flower pickup on each press.
        boolean circleNow = gamepad1.b;
        if (circleNow && !prevCircle) flowerMode = !flowerMode;
        prevCircle = circleNow;

        // gp2 dpad up/down: flywheel speed, added to the shot map's speed everywhere until the OpMode stops.
        // (Dec 5: these two used to step launchTransferPower; that moved to gp2 Triangle / Cross below.)
        if (gamepad2.dpadUpWasPressed())    shooterSubsystem.setVelocityTrim(shooterSubsystem.getVelocityTrim() + flywheelTrimStep);
        if (gamepad2.dpadDownWasPressed())  shooterSubsystem.setVelocityTrim(shooterSubsystem.getVelocityTrim() - flywheelTrimStep);
        // gp2 dpad right/left: transfer belt power while only intaking.
        if (gamepad2.dpadRightWasPressed()) intakeTransferPower = stepTransferPower(intakeTransferPower, +1);
        if (gamepad2.dpadLeftWasPressed())  intakeTransferPower = stepTransferPower(intakeTransferPower, -1);
        // gp2 Triangle / Cross (Y / A): transfer belt speed while spinning up or shooting.
        if (gamepad2.yWasPressed()) launchTransferPower = stepTransferPower(launchTransferPower, +1);
        if (gamepad2.aWasPressed()) launchTransferPower = stepTransferPower(launchTransferPower, -1);

        // gp1 Triangle / Y: restart the extender servos (signal off for a moment, then on again).
        boolean triangleNow = gamepad1.y;
        if (triangleNow && !prevTriangle) intakeSubsystem.restartExtender();
        prevTriangle = triangleNow;

        localizerSubsystem.addTelemetry(telemetry);
        shooterSubsystem.addTelemetry(telemetry);
        telemetry.addData("Gate", gateOpen() ? "OPEN"
                : (gateSweeping ? "SWEEP" : (shooting() ? "waiting for flywheel" : "closed")));
        telemetry.addData("Intake", "%s   extender %s   Flower bar %s",
                intakeReversing() ? "REVERSE" : (intakeRunning() ? "RUNNING" : "off"),
                extenderOut() ? "OUT" : (extenderInit() ? "init" : "retracted"),
                intakeSubsystem.isWedgeDown() ? "DOWN" : (flowerMode ? "lowering" : "up"));
        if (intakeSubsystem.isExtenderRestarting()) telemetry.addLine("Extender servos restarting...");
        telemetry.addData("Transfer", transferSubsystem.getMode());
        if (transferSubsystem.isIntakeSensorConfigured()) {
            telemetry.addData("Balls in transfer", "%d   (sensor %.2f cm, %s)", transferSubsystem.getBallCount(),
                    transferSubsystem.getIntakeSensorDistance(),
                    transferSubsystem.isBallAtIntakeSensor() ? "BALL" : "clear");
        } else {
            telemetry.addData("Balls in transfer", "sensor NOT CONFIGURED (intakeColorSensor)");
        }
        telemetry.addData("Belt", "%.0f / %.0f ticks/s   power %.2f", transferSubsystem.getBeltVelocity(),
                transferSubsystem.getBeltTargetVelocity(), transferSubsystem.getBeltPower());
        telemetry.addData("Flywheel adjust", "%+.0f ticks/s (gp2 dpad up/down)", shooterSubsystem.getVelocityTrim());
        telemetry.addData("Transfer power", "launching %.2f = %.0f ticks/s (gp2 Triangle/Cross)   intaking %.2f (gp2 dpad right/left)",
                launchTransferPower, launchTransferPower * TransferSubsystem.beltMaxVelocity, intakeTransferPower);
        telemetry.addLine("gp1: RT intake (init) | RB intake (retracted) | LB intake (extended) | Circle Flower pickup on/off | LT reverse | Triangle restart extender | hold Share: reset position");
        telemetry.addLine("gp2: RB spin up | RT shoot | dpad up/down: flywheel speed +/-20 | Triangle/Cross: shooting transfer speed | dpad right/left: intake transfer power");

        LoopProfiler.mark("opmode");
        super.loop();
        LoopProfiler.end();
    }
}
