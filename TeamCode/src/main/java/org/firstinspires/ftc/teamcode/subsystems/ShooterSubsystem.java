package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.cdarobotics.cdalib.bindings.BindingManager;
import com.cdarobotics.cdalib.subsystems.Subsystem;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.devices.FusedTurretAngleSource;

import java.util.function.BooleanSupplier;

/**
 * The whole Pollen shooter as one subsystem: the flywheel ({@link LauncherSubsystem}), the aim maths
 * ({@link AutoAimSubsystem}) and the turret ({@link TurretSubsystem}) fused behind one constructor, one
 * registration and one binding. The three classes still exist because Competition TeleOp, the autonomous OpModes
 * and the turret test OpModes use them directly; this class owns one of each and runs them in the right order.
 *
 * Every loop:
 *  - Turret: points Pollen at our CELL. That needs the turret homed and the field pose known (alliance picked and
 *    a position reset done); until then it holds mechanical zero. In the centre two tile rows, where neither CELL
 *    can be reached (AutoAimSubsystem.isInNoAimZone), it stops and holds the angle it had on entering.
 *  - Flywheel: spins at the speed for the current distance to the CELL while the spin-up binding is on, otherwise
 *    stops. The speed comes from the distance -> velocity table in AutoAimSubsystem (dist1..5 / pollenVel1..5).
 *    TODO: that table is NOT tuned for bot 1.5 yet (the numbers are bot 1.0's, measured Nov 18 2026). Tune it.
 *    Without a known pose the flywheel uses LauncherSubsystem's fixed default speed.
 *
 * Register this AFTER the LocalizerSubsystem that supplies the pose, so the aim uses this loop's pose.
 */
@Configurable
public class ShooterSubsystem extends Subsystem {

    // The wheel counts as "at speed" when it is within this many ticks/s below its target; above target also counts.
    // Hub velocity comes in 20 ticks/s steps and the hold scatter is one step, so 40 = two steps.
    public static double readyBandTicks = 40;

    private final LauncherSubsystem launcher;
    private final AutoAimSubsystem autoAim;
    private final TurretSubsystem turret;

    private BooleanSupplier spinUp = () -> false;
    private boolean wasInNoAimZone = false;

    /**
     * @param pose                   field pose + alliance (the LocalizerSubsystem in TeleOp)
     * @param flywheelMotorName      Pollen flywheel motor
     * @param turretServoName        turret Axon (Continuous Rotation Servo)
     * @param turretEncoderMotorName motor port whose encoder input carries the turret's Through Bore encoder
     * @param turretAxonSignalName   analog input carrying the turret Axon's feedback
     */
    public ShooterSubsystem(HardwareMap hardwareMap, Telemetry telemetry, PoseSource pose, String flywheelMotorName,
                            String turretServoName, String turretEncoderMotorName, String turretAxonSignalName) {
        launcher = new LauncherSubsystem(hardwareMap, telemetry, flywheelMotorName);
        autoAim = new AutoAimSubsystem(pose);
        turret = new TurretSubsystem(hardwareMap, turretServoName,
                new FusedTurretAngleSource(hardwareMap, turretEncoderMotorName, turretAxonSignalName));
        launcher.setVelocitySource(autoAim::getPollenBaseVelocity);
    }

    /** @param spinUp while true the flywheel runs at the table speed; while false it stops. */
    public void setBindings(BindingManager bindingManager, BooleanSupplier spinUp) {
        this.spinUp = spinUp;
        launcher.setBindings(bindingManager, spinUp);
    }

    // ---- Status ----

    /** The flywheel is being asked to spin. */
    public boolean isSpinning() { return spinUp.getAsBoolean(); }

    /** Spinning and within readyBandTicks below the target speed (overshoot counts as ready). */
    public boolean isAtSpeed() {
        return isSpinning() && Math.abs(launcher.getPollenCurrentVelocity()) >= launcher.getPollenTargetVelocity() - readyBandTicks;
    }

    /** The turret is following the CELL: homed, pose known and outside the no-aim zone. */
    public boolean isAiming() { return turret.isHomed() && autoAim.isAvailable() && !autoAim.isInNoAimZone(); }

    /** Robot is in the centre two tile rows: the turret holds still. */
    public boolean isInNoAimZone() { return autoAim.isInNoAimZone(); }

    /** Aiming and settled on the CELL. */
    public boolean isTurretOnTarget() { return isAiming() && turret.isOnTarget(); }

    public double getTargetVelocity() { return launcher.getPollenTargetVelocity(); }
    public double getCurrentVelocity() { return launcher.getPollenCurrentVelocity(); }

    // ---- Loop ----

    @Override
    public void init() {
        autoAim.init();
        turret.init();
        launcher.init();
    }

    @Override
    public void init_loop() {
        autoAim.init_loop();
        turret.init_loop();
        launcher.init_loop();
    }

    @Override
    public void start() {
        autoAim.start();
        turret.start();
        launcher.start();
    }

    @Override
    public void update() {
        autoAim.update();
        boolean inNoAimZone = autoAim.isInNoAimZone();
        if (isAiming()) {
            turret.setAimDeg(autoAim.getTurretTargetDeg());   // unwinds across the seam when it must
        } else if (inNoAimZone) {
            // Hold where it is: freeze at the current angle on entering, then leave the target alone.
            if (!wasInNoAimZone && turret.isHomed()) turret.setTargetDeg(turret.getAngleDeg());
        } else if (turret.isHomed()) {
            turret.setTargetDeg(TurretSubsystem.homeAngleDeg);
        }
        wasInNoAimZone = inNoAimZone;
        turret.update();
        launcher.update();   // pulls this loop's table speed from autoAim
    }

    @Override
    public void stop() {
        launcher.stop();
        turret.stop();
        autoAim.stop();
    }

    /** Target, turret and flywheel lines for the Driver Station. */
    public void addTelemetry(Telemetry telemetry) {
        autoAim.addTelemetry(telemetry);
        turret.addTelemetry(telemetry);
        telemetry.addData("Flywheel", "%s  %.0f / %.0f%s", isSpinning() ? "ON" : "OFF",
                getCurrentVelocity(), getTargetVelocity(), isAtSpeed() ? "  AT SPEED" : "");
    }
}
