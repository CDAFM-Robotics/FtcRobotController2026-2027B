package org.firstinspires.ftc.teamcode.tasks;

import com.cdarobotics.cdalib.bindings.BindingManager;
import com.cdarobotics.cdalib.tasks.InstantTask;
import com.cdarobotics.cdalib.tasks.NullTask;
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

    private boolean transferServoActive;
    private boolean transferActive;

    private boolean launcherActive;
    // Set by autoSpinUpLauncherTask(double): the launcher runs at exactly this speed (ticks/s) instead of the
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

        intake.setBindings(bindingManager, () -> intakeSpeed, () -> intakeExtend, () -> false, () -> false);
        transfer.setBindings(bindingManager, () -> transferServoActive, () -> transferActive);
        launcher.setBindings(bindingManager, () -> launcherActive);
        // The launcher recomputes its target as base + manual offset every loop, so the automatic distance-based speed
        // is applied continuously while the wheels are on; the launch task just opens the gate and waits for "at speed".
        // A fixed velocity from autoSpinUpLauncherTask(double) takes over while it is set.
        launcher.setVelocitySource(() -> Double.isNaN(fixedLauncherVelocity) ? pollenBaseVelocity.getAsDouble() : fixedLauncherVelocity);
    }




    public Task autoStartTransferTask() {
        return new InstantTask(
            () -> transferActive = true
        );
    }

    public Task autoStopTransferTask() {
        return new InstantTask(
            () -> transferActive = false
        );
    }

    public Task autoStartTransferServoTask() {
        return new InstantTask(
            () -> transferServoActive = true
        );
    }

    public Task autoStopTransferServoTask() {
        return new InstantTask(
            () -> transferServoActive = false
        );
    }

    public Task autoSpinUpLauncherTask() {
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
     * Like {@link #autoSpinUpLauncherTask()}, but spins the Pollen wheel up to exactly this velocity instead of the
     * automatic distance-based one. The fixed velocity stays in force (autoWaitForLauncherVelocityTask waits for it)
     * until autoStopLauncherTask() or the no-argument autoSpinUpLauncherTask() runs.
     *
     * @param velocity flywheel target in ticks/s
     */
    public Task autoSpinUpLauncherTask(double velocity) {
        return new InstantTask(
            () -> {
                fixedLauncherVelocity = velocity;
                launcherActive = true;
            }
        );
    }

    public Task autoStopLauncherTask() {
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
    public Task autoWaitForLauncherVelocityTask() {
        return new RaceTask(
            new WaitUntilTask(
                () -> launcher.getPollenCurrentVelocity() >= launcher.getPollenTargetVelocity() - LAUNCHER_AT_SPEED_TOLERANCE
            ),
            new SleepTask(LAUNCHER_SPIN_UP_TIMEOUT_MS)
        );
    }

    /** Makes every launch wait for the turret, e.g. AutoTurretAimSubsystem::isOnTarget. */
    public void setTurretOnTarget(BooleanSupplier turretOnTarget) {
        this.turretOnTarget = turretOnTarget;
    }

    /** Wait until the turret is settled on the CELL, or TURRET_ON_TARGET_TIMEOUT_MS passes, whichever comes first. */
    public Task autoWaitForTurretTask() {
        return new RaceTask(
            new WaitUntilTask(() -> turretOnTarget.getAsBoolean()),
            new SleepTask(TURRET_ON_TARGET_TIMEOUT_MS)
        );
    }

    public Task autoGetLaunchAllTask() {
        return new SequentialTask(
            autoSpinUpLauncherTask(),
            autoWaitForLauncherVelocityTask(),
            autoWaitForTurretTask(),          // the turret has been moving during the spin-up; usually already there
            autoStartTransferTask(),
            autoStartTransferServoTask(),
            new SleepTask(1000),
            autoStopLauncherTask(),
            autoStopTransferTask(),
            autoStopTransferServoTask()
        );
    }

    public Task autoGetStartIntakeTask() {
        return new InstantTask(
            () -> intakeSpeed = 1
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
}
