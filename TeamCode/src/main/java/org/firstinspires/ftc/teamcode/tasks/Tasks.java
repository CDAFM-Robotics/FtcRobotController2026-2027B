package org.firstinspires.ftc.teamcode.tasks;

import com.cdarobotics.cdalib.bindings.BindingManager;
import com.cdarobotics.cdalib.tasks.FollowPathTask;
import com.cdarobotics.cdalib.tasks.InstantTask;
import com.cdarobotics.cdalib.tasks.NullTask;
import com.cdarobotics.cdalib.tasks.ParallelTask;
import com.cdarobotics.cdalib.tasks.RaceTask;
import com.cdarobotics.cdalib.tasks.SequentialTask;
import com.cdarobotics.cdalib.tasks.DeferredTask;
import com.cdarobotics.cdalib.tasks.SleepTask;
import com.cdarobotics.cdalib.tasks.Task;
import com.cdarobotics.cdalib.tasks.WaitUntilTask;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;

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
    private boolean intakePullIn;   // extender at INIT, its furthest-in position (what gp1 RT does in the test OpModes)
    private boolean pollenBarDown;

    private boolean intakeBeltActive;
    private boolean launchBeltActive;
    private boolean gateOpen;

    private boolean launcherActive;
    private double fixedLauncherVelocity = Double.NaN;

    // How far below its target the Pollen wheel may be and still count as at speed (ticks/s), and how long to wait
    // after the wheel and turret are ready before the gate opens. Defaults 30 and 0 (as before Dec 8); an OpMode can
    // change them with setLauncherAtSpeedTolerance() and setPreShotDelayMs().
    private double launcherAtSpeedTolerance = 30;
    private long preShotDelayMs = 0;
    private static final long LAUNCHER_SPIN_UP_TIMEOUT_MS = 3000;
    private static final long TURRET_ON_TARGET_TIMEOUT_MS = 3000;
    private static final long LAST_BALL_SWEEP_MS = 400;
    private BooleanSupplier turretOnTarget = () -> true;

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

        intake.setBindings(bindingManager, () -> intakeSpeed, () -> intakeExtend, () -> pollenBarDown, () -> intakePullIn);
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

    /** Transfer belt on for launching: TransferSubsystem.launchFeedPower (0.65; 1560 ticks/s once the gate is open). */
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
                () -> launcher.getPollenCurrentVelocity() >= launcher.getPollenTargetVelocity() - launcherAtSpeedTolerance
            ),
            new SleepTask(LAUNCHER_SPIN_UP_TIMEOUT_MS)
        );
    }

    /** How far below its target (ticks/s) the Pollen wheel counts as at speed. 0: it must reach the target. */
    public void setLauncherAtSpeedTolerance(double ticksPerSecond) {
        this.launcherAtSpeedTolerance = ticksPerSecond;
    }

    /** Wait this long after the wheel is at speed and the turret on target, before the gate opens. */
    public void setPreShotDelayMs(long ms) {
        this.preShotDelayMs = ms;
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
        return autoGetLaunchAllTask(1000);
    }

    /** A launch with the gate held open for gateOpenMs (the plain autoGetLaunchAllTask() uses 1000). */
    public Task autoGetLaunchAllTask(long gateOpenMs) {
        return new SequentialTask(
            autoGetSpinUpLauncherTask(),
            autoGetStartLaunchTransferTask(),
            new ParallelTask(
                autoGetWaitForLauncherVelocityTask(),
                autoGetWaitForTurretTask()
            ),
            new DeferredTask(() -> new SleepTask(preShotDelayMs)),   // read when the launch gets here
            autoGetOpenGateTask(),
            new SleepTask(gateOpenMs),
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
     * Pulls the extender in past its retracted position to INIT, the furthest in it goes, holds it there for holdMs and
     * lets it go back to retracted (Dec 9). The same as holding gp1 RT in Whole Bot Test and the Shooter Velocity
     * Tuner, without the intake motor: start that separately. Off unless a program runs this task.
     */
    public Task autoGetPullIntakeInTask(long holdMs) {
        return new SequentialTask(
            new InstantTask(() -> intakePullIn = true),
            new SleepTask(holdMs),
            new InstantTask(() -> intakePullIn = false)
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

    // How long after the drive back starts the Pollen bar is raised in autoGetFlowerIntakeTask().
    private static final long FLOWER_BAR_UP_DELAY_MS = 500;

    /**
     * A whole Garden pickup (the sequence from Red Garden, Dec 5):
     *   1. drive up with the intake on, the intake belt on and the intake extended (the gate closes);
     *   2. wait there;
     *   3. retract and drive back, with the intake and belt still running (both at full power) for the first part
     *      of the way.
     *
     * @param driveUp              path to the balls
     * @param driveBack            path away from them (e.g. to the shoot pose)
     * @param driveUpTimeoutMs     give up on the drive up after this long (robot stuck) and carry on
     * @param waitMs               how long to stay at the end of the drive up, intake extended and running
     * @param intakeOnDriveBackMs  how long the intake and belt keep running after the drive back starts
     * @param duringDriveBack      optional: more tasks started together with the drive back, e.g. a flywheel pre-spin
     */
    public Task autoGetGardenIntakeTask(Path driveUp, Path driveBack, long driveUpTimeoutMs, long waitMs,
                                        long intakeOnDriveBackMs, Task... duringDriveBack) {
        return new SequentialTask(
            new ParallelTask(
                new FollowPathTask(follower, driveUp)
                        .raceWith(new SleepTask(driveUpTimeoutMs)),
                autoGetStartIntakeTask(),
                autoGetStartIntakeTransferTask(),
                autoGetExtendIntakeTask()
            ),
            new SleepTask(waitMs),
            new ParallelTask(withExtras(duringDriveBack,
                autoGetRetractIntakeTask(),
                new FollowPathTask(follower, driveBack),
                new SequentialTask(
                    new SleepTask(intakeOnDriveBackMs),
                    autoGetStopIntakeTask(),
                    autoGetStopIntakeTransferTask()
                )
            ))
        );
    }

    /**
     * A Garden pickup that stays in the corner (Dec 8), for shooting from there: the same first two steps as the
     * method above, then the intake is retracted and keeps running (with the belt) for intakeAfterRetractMs while the
     * robot stays where it is, then intake and belt stop. Same steps as STEP A and C in Red Garden with Hive.
     *
     * @param driveUp               path to the balls
     * @param driveUpTimeoutMs      give up on the drive up after this long (robot stuck) and carry on
     * @param waitMs                how long to stay at the end of the drive up, intake extended and running
     * @param intakeAfterRetractMs  how long the intake and belt keep running after the retract
     * @param afterRetract          optional: more tasks started together with the retract, e.g. a flywheel pre-spin
     */
    public Task autoGetGardenIntakeTask(Path driveUp, long driveUpTimeoutMs, long waitMs, long intakeAfterRetractMs,
                                        Task... afterRetract) {
        return new SequentialTask(
            new ParallelTask(
                new FollowPathTask(follower, driveUp)
                        .raceWith(new SleepTask(driveUpTimeoutMs)),
                autoGetStartIntakeTask(),
                autoGetStartIntakeTransferTask(),
                autoGetExtendIntakeTask()
            ),
            new SleepTask(waitMs),
            new ParallelTask(withExtras(afterRetract,
                autoGetRetractIntakeTask(),
                new SequentialTask(
                    new SleepTask(intakeAfterRetractMs),
                    autoGetStopIntakeTask(),
                    autoGetStopIntakeTransferTask()
                )
            ))
        );
    }

    /**
     * A whole Flower pickup (the sequence from Red Garden, Dec 5):
     *   1. drive up with the intake on, the intake belt on and the Pollen bar down (the gate closes);
     *   2. wait there;
     *   3. drive back; the bar is raised FLOWER_BAR_UP_DELAY_MS after the drive back starts, and the intake and belt
     *      keep running for the first part of the way.
     *
     * @param driveUp              path into the Flower
     * @param driveBack            path away from it (e.g. to the shoot pose)
     * @param driveUpTimeoutMs     give up on the drive up after this long (robot stuck) and carry on
     * @param waitMs               how long to stay at the Flower with the bar down
     * @param intakeOnDriveBackMs  how long the intake and belt keep running after the drive back starts
     * @param duringDriveBack      optional: more tasks started together with the drive back, e.g. a flywheel pre-spin
     */
    public Task autoGetFlowerIntakeTask(Path driveUp, Path driveBack, long driveUpTimeoutMs, long waitMs,
                                        long intakeOnDriveBackMs, Task... duringDriveBack) {
        return new SequentialTask(
            new ParallelTask(
                new FollowPathTask(follower, driveUp)
                        .raceWith(new SleepTask(driveUpTimeoutMs)),
                autoGetStartIntakeTask(),
                autoGetPollenBarDownTask(),
                autoGetStartIntakeTransferTask()
            ),
            new SleepTask(waitMs),
            new ParallelTask(withExtras(duringDriveBack,
                new SequentialTask(
                    new SleepTask(FLOWER_BAR_UP_DELAY_MS),
                    autoGetPollenBarUpTask()
                ),
                new FollowPathTask(follower, driveBack),
                new SequentialTask(
                    new SleepTask(intakeOnDriveBackMs),
                    autoGetStopIntakeTask(),
                    autoGetStopIntakeTransferTask()
                )
            ))
        );
    }

    /**
     * A Flower pickup that shoots from the Flower instead of driving back (Dec 6):
     *   1. drive up with the intake on, the intake belt on, the Pollen bar down (the gate closes) and the flywheel
     *      spinning up;
     *   2. as soon as the robot is in position, launch from where it stands: no wait. The gate opens once the
     *      flywheel is at speed and the turret is on target, and stays open for gateOpenMs while the intake keeps
     *      pulling Pollen out of the Flower, so it intakes and shoots at the same time.
     * The robot does not move and the bar STAYS DOWN: nothing in here raises it, so it is still down when this task
     * ends (raise it with autoGetPollenBarUpTask() if needed). The intake keeps running through the launch:
     * IntakeSubsystem runs it by itself for as long as the bar is down.
     *
     * @param driveUp           path into the Flower
     * @param driveUpTimeoutMs  give up on the drive up after this long (robot stuck) and carry on
     * @param gateOpenMs        how long the gate stays open, i.e. how long it shoots what the intake brings in
     */
    public Task autoGetFlowerIntakeAndLaunchTask(Path driveUp, long driveUpTimeoutMs, long gateOpenMs) {
        return new SequentialTask(
            new ParallelTask(
                new FollowPathTask(follower, driveUp)
                        .raceWith(new SleepTask(driveUpTimeoutMs)),
                autoGetStartIntakeTask(),
                autoGetPollenBarDownTask(),
                autoGetStartIntakeTransferTask(),
                autoGetSpinUpLauncherTask()   // pre-spin on the way in, at the shooting-table speed
            ),
            autoGetStopIntakeTransferTask(),  // the launch switches the belt to its launch feed
            autoGetLaunchAllTask(gateOpenMs)
        );
    }

    /** The given tasks followed by the caller's optional extras, as one array for a ParallelTask. */
    private static Task[] withExtras(Task[] extras, Task... tasks) {
        Task[] all = new Task[tasks.length + extras.length];
        System.arraycopy(tasks, 0, all, 0, tasks.length);
        System.arraycopy(extras, 0, all, tasks.length, extras.length);
        return all;
    }
}
