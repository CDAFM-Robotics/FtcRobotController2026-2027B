package org.firstinspires.ftc.teamcode.tasks;

import com.cdarobotics.cdalib.bindings.BindingManager;
import com.cdarobotics.cdalib.tasks.InstantTask;
import com.cdarobotics.cdalib.tasks.NullTask;
import com.cdarobotics.cdalib.tasks.ParallelTask;
import com.cdarobotics.cdalib.tasks.RaceTask;
import com.cdarobotics.cdalib.tasks.SequentialTask;
import com.cdarobotics.cdalib.tasks.SleepTask;
import com.cdarobotics.cdalib.tasks.Task;
import com.cdarobotics.cdalib.tasks.WaitUntilTask;
import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LauncherSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

public class Tasks {

    private Follower follower;
    private IntakeSubsystem intake;
    private TransferSubsystem transfer;
    private LauncherSubsystem launcher;

    private double intakeSpeed;
    private boolean intakeExtend;
    private boolean pollenBarDown;   // the Flower bar (wedgeServo): the same request as TeleOp's Flower pickup

    private boolean intakeBeltActive;   // belt on for intaking, at transferMotorPower (1.0)
    private boolean launchBeltActive;   // belt on for launching, at launchFeedPower (0.75); wins if both are on
    private boolean gateOpen;

    private boolean launcherActive;
    // Set by autoGetSpinUpLauncherTask(double): the launcher runs at exactly this speed (ticks/s) instead of the
    // automatic one. NaN = automatic (the pollenBaseVelocity source given to the constructor).
    private double fixedLauncherVelocity = Double.NaN;

    // How close the wheel must sit to its target before we feed (ticks/s). Hub velocity arrives in ~20 ticks/s
    // steps and the flywheel PID settles with a little steady-state error, so we wait for "at speed", not an exact match.
    private static final double LAUNCHER_AT_SPEED_TOLERANCE = 30;
    // Give up waiting for "at speed" after this long and shoot anyway, so a wheel that never gets there (loose motor or
    // encoder cable, jammed ball) can't stall the auto before it parks. Normal spin-up from 0 takes ~1 s.
    private static final long LAUNCHER_SPIN_UP_TIMEOUT_MS = 3000;
    // Dec 1: the first Red Garden shot left 1.4 s after Start, as soon as the wheel was at speed, while the turret was
    // still swinging ~110 deg to the CELL. The launch now also waits for the turret, up to this long (covers a full
    // unwind, and the ~2.5 s the turret needs after INIT before it can home), then shoots anyway.
    private static final long TURRET_ON_TARGET_TIMEOUT_MS = 3000;
    // Dec 5: the last ball of a feed often stops in the gap between the transfer and the flywheel until the closing gate
    // knocks it into the wheel (it reaches the wheel 0.1-0.3 s after the gate is told to close). The launch used to stop
    // the flywheel just before closing the gate, so that ball met a wheel already slowing down and left about 11 % slow.
    // Now the gate closes first and the flywheel and transfer keep running this long before they stop.
    private static final long LAST_BALL_SWEEP_MS = 400;
    private BooleanSupplier turretOnTarget = () -> true;   // no turret given: never wait

    /**
     * @param pollenBaseVelocity base Pollen target (ticks/s), e.g. AutoAimSubsystem::getPollenBaseVelocity. Return NaN
     *                           (no pose) to let the launcher use its fixed default. Pass {@code () -> Double.NaN} to
     *                           always use defaults.
     */
    public Tasks(Follower follower, IntakeSubsystem intake, TransferSubsystem transfer, LauncherSubsystem launcher,
                 BindingManager bindingManager, DoubleSupplier pollenBaseVelocity) {
        this.follower = follower;
        this.intake = intake;
        this.transfer = transfer;
        this.launcher = launcher;

        intake.setBindings(bindingManager, () -> intakeSpeed, () -> intakeExtend, () -> pollenBarDown, () -> false);
        // TransferSubsystem.setBindings(belt, gate). The belt runs only when one of its four tasks has switched it on:
        //   autoGetStart/StopIntakeTransferTask  - belt for intaking, at transferMotorPower (1.0)
        //   autoGetStart/StopLaunchTransferTask  - belt for launching, at launchFeedPower (0.75)
        // If both are on, the launch power is used. (Dec 5: it no longer follows the intake or the flywheel by itself.)
        // The gate is closed whenever gateOpen is false, so it is closed from INIT until a launch opens it.
        transfer.setBindings(bindingManager, () -> intakeBeltActive || launchBeltActive, () -> gateOpen);
        transfer.setFeedPower(() -> launchBeltActive ? TransferSubsystem.launchFeedPower : TransferSubsystem.transferMotorPower);
        launcher.setBindings(bindingManager, () -> launcherActive);
        // The launcher recomputes its target as base + manual offset every loop, so the automatic distance-based speed
        // is applied continuously while the wheels are on; the launch task just opens the gate and waits for "at speed".
        // A fixed velocity from autoGetSpinUpLauncherTask(double) takes over while it is set.
        launcher.setVelocitySource(() -> Double.isNaN(fixedLauncherVelocity) ? pollenBaseVelocity.getAsDouble() : fixedLauncherVelocity);
    }




    /** Opens the Pollen gate. */
    public Task autoGetOpenGateTask() {
        return new InstantTask(
            () -> gateOpen = true
        );
    }

    /** Closes the Pollen gate. */
    public Task autoGetCloseGateTask() {
        return new InstantTask(
            () -> gateOpen = false
        );
    }

    /** Transfer belt on for intaking: full power (TransferSubsystem.transferMotorPower, 1.0). */
    public Task autoGetStartIntakeTransferTask() {
        return new InstantTask(
            () -> intakeBeltActive = true
        );
    }

    /** Ends the intaking belt request. The belt stops unless the launch request is on. */
    public Task autoGetStopIntakeTransferTask() {
        return new InstantTask(
            () -> intakeBeltActive = false
        );
    }

    /** Transfer belt on for launching: TransferSubsystem.launchFeedPower (0.75; 1800 ticks/s once the gate is open). */
    public Task autoGetStartLaunchTransferTask() {
        return new InstantTask(
            () -> launchBeltActive = true
        );
    }

    /** Ends the launching belt request. The belt stops unless the intaking request is on. */
    public Task autoGetStopLaunchTransferTask() {
        return new InstantTask(
            () -> launchBeltActive = false
        );
    }

    public Task autoGetSpinUpLauncherTask() {
        // Just open the gate: the launcher pulls its target from the velocity sources (AutoAim's distance table, or the
        // fixed defaults when a source returns NaN) every loop, so there is no fixed speed to set here.
        return new InstantTask(
            () -> {
                fixedLauncherVelocity = Double.NaN;   // back to the automatic speed
                launcherActive = true;
            }
        );
    }

    /**
     * Like {@link #autoGetSpinUpLauncherTask()}, but spins the Pollen wheel up to exactly this velocity instead of the
     * automatic distance-based one. The fixed velocity stays in force (autoGetWaitForLauncherVelocityTask waits for it)
     * until autoGetStopLauncherTask() or the no-argument autoGetSpinUpLauncherTask() runs.
     *
     * @param velocity flywheel target in ticks/s
     */
    public Task autoGetSpinUpLauncherTask(double velocity) {
        return new InstantTask(
            () -> {
                fixedLauncherVelocity = velocity;
                launcherActive = true;
            }
        );
    }

    public Task autoGetStopLauncherTask() {
        return new InstantTask(
            () -> {
                launcherActive = false;
                fixedLauncherVelocity = Double.NaN;   // the next spin-up is automatic unless it names a velocity
            }
        );
    }

    /**
     * Wait until the Pollen wheel is within tolerance of its live target, or LAUNCHER_SPIN_UP_TIMEOUT_MS passes,
     * whichever comes first.
     */
    public Task autoGetWaitForLauncherVelocityTask() {
        return new RaceTask(
            new WaitUntilTask(
                () -> launcher.getPollenCurrentVelocity() >= launcher.getPollenTargetVelocity() - LAUNCHER_AT_SPEED_TOLERANCE
            ),
            new SleepTask(LAUNCHER_SPIN_UP_TIMEOUT_MS)
        );
    }

    /** Makes every launch wait for the turret, e.g. TurretSubsystem::isOnTarget. */
    public void setTurretOnTarget(BooleanSupplier turretOnTarget) {
        this.turretOnTarget = turretOnTarget;
    }

    /** Wait until the turret is settled on the CELL, or TURRET_ON_TARGET_TIMEOUT_MS passes, whichever comes first. */
    public Task autoGetWaitForTurretTask() {
        return new RaceTask(
            new WaitUntilTask(() -> turretOnTarget.getAsBoolean()),
            new SleepTask(TURRET_ON_TARGET_TIMEOUT_MS)
        );
    }

    public Task autoGetLaunchAllTask() {
        return new SequentialTask(
            autoGetSpinUpLauncherTask(),
            autoGetStartLaunchTransferTask(),
            new ParallelTask(
                autoGetWaitForLauncherVelocityTask(),
                autoGetWaitForTurretTask()
            ),
            autoGetOpenGateTask(),
            new SleepTask(1000),
            autoGetCloseGateTask(),               // sweeps a stalled last ball into the wheel...
            new SleepTask(LAST_BALL_SWEEP_MS),    // ...which is still at full speed while it gets there
            autoGetStopLauncherTask(),
            autoGetStopLaunchTransferTask()
        );
    }

    /** Intake on, gate closed (a launch opens it again), so nothing taken in can roll through to the flywheel. */
    public Task autoGetStartIntakeTask() {
        return new InstantTask(
            () -> {
                gateOpen = false;
                intakeSpeed = 1;
            }
        );
    }
    public Task autoGetStopIntakeTask() {
        return new InstantTask(
            () -> intakeSpeed = 0
        );
    }
    public Task autoGetReverseIntakeTask() {
        return new InstantTask(
            () -> intakeSpeed = -1
        );
    }

    public Task autoGetExtendIntakeTask() {
        return new InstantTask(
            () -> intakeExtend = true
        );
    }
    public Task autoGetRetractIntakeTask() {
        return new InstantTask(
            () -> intakeExtend = false
        );
    }

    /**
     * Lower the Pollen (Flower) bar. Same request as TeleOp's Flower pickup, handled inside IntakeSubsystem: the bar
     * only goes down once the extender is retracted, and the intake runs by itself while the bar is down.
     */
    public Task autoGetPollenBarDownTask() {
        return new InstantTask(
            () -> pollenBarDown = true
        );
    }

    /** Raise the Pollen (Flower) bar. The intake keeps running briefly after the raise starts, then stops. */
    public Task autoGetPollenBarUpTask() {
        return new InstantTask(
            () -> pollenBarDown = false
        );
    }
}
