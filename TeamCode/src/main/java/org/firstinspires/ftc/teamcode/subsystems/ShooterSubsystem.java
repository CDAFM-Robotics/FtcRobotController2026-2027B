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
 *  - Flywheel: spins while the spin-up binding is on, otherwise stops. The speed comes from the 2D shot map in
 *    AutoAimSubsystem (SHOT_MAP_POINTS: velocity by the launcher's position relative to the CELL).
 *    TODO: that map is EMPTY - not measured on bot 1.5 yet. Until it has entries the old distance table is used
 *    (dist1..5 / pollenVel1..5, bot 1.0's numbers from Nov 18 2026). Fill the map with Shooter Velocity Tuner.
 *    Without a known pose the flywheel uses LauncherSubsystem's fixed default speed.
 *    {@link #setManualVelocity} replaces all of that with a fixed speed, for tuning.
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
    private final PoseSource pose;

    // Aim log (Dec 11, for "Blue aims a steady angle off"): one line under tag TurretAim every aimLogPeriodMs with
    // everything the aim is worked out from and what the turret did with it. Read with: adb logcat -s TurretAim
    // 0 = off.
    public static int aimLogPeriodMs = 200;
    private long lastAimLogNs = 0;
    private final StringBuilder aimLog = new StringBuilder(220);

    private BooleanSupplier spinUp = () -> false;
    private boolean wasInNoAimZone = false;
    private double manualVelocity = Double.NaN;   // NaN = use the map / table
    private double velocityTrim = 0;              // ticks/s added to the map (or manual) speed; the drivers' adjustment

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
        this.pose = pose;
        turret = new TurretSubsystem(hardwareMap, turretServoName,
                new FusedTurretAngleSource(hardwareMap, turretEncoderMotorName, turretAxonSignalName));
        // NaN (no pose, no manual speed) stays NaN, so the launcher still falls back to its own default.
        launcher.setVelocitySource(() -> (Double.isNaN(manualVelocity) ? autoAim.getPollenBaseVelocity() : manualVelocity) + velocityTrim);
    }

    /** @param spinUp while true the flywheel runs at the table speed; while false it stops. */
    public void setBindings(BindingManager bindingManager, BooleanSupplier spinUp) {
        this.spinUp = spinUp;
        launcher.setBindings(bindingManager, spinUp);
    }

    /** Run the flywheel at exactly this speed (ticks/s) instead of the map's; NaN goes back to the map. For tuning. */
    public void setManualVelocity(double ticksPerSec) { manualVelocity = ticksPerSec; }

    /** Add this many ticks/s to the map (or manual) speed at every position; 0 = no adjustment. */
    public void setVelocityTrim(double ticksPerSec) { velocityTrim = ticksPerSec; }
    public double getVelocityTrim() { return velocityTrim; }

    /**
     * Shoot-while-moving, the OpMode's switch: false turns the compensation off until set true again; can be called
     * at any time. It only matters while the feature is compiled in (AutoAimSubsystem.SHOOT_WHILE_MOVING).
     */
    public void setMovingCompensationEnabled(boolean enabled) { autoAim.setMovingCompensationEnabled(enabled); }
    public boolean isMovingCompensationEnabled() { return autoAim.isMovingCompensationEnabled(); }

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

    /** What the map / table asks for at the current position, ignoring any manual velocity; NaN without a pose. */
    public double getMapVelocity() { return autoAim.getPollenBaseVelocity(); }
    /** The aim maths, for OpModes that record shots (position relative to the CELL, target CELL, distance). */
    public AutoAimSubsystem getAutoAim() { return autoAim; }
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
        logAim();
    }

    private static double r1(double v) { return Math.round(v * 10) / 10.0; }

    private void logAim() {
        long now = System.nanoTime();
        if (aimLogPeriodMs <= 0 || (now - lastAimLogNs) / 1_000_000L < aimLogPeriodMs || !autoAim.isAvailable()) return;
        lastAimLogNs = now;
        aimLog.setLength(0);
        aimLog.append("t_ms=").append(now / 1_000_000L)
              .append(" alliance=").append(pose.getAlliance())
              .append(" x=").append(r1(pose.getX())).append(" y=").append(r1(pose.getY()))
              .append(" heading=").append(r1(Math.toDegrees(pose.getHeading())))
              .append(" cell=").append(autoAim.getTargetCell())
              .append(" target_x=").append(r1(autoAim.getTargetX())).append(" target_y=").append(r1(autoAim.getTargetY()))
              .append(" dist=").append(r1(autoAim.getPollenDistance()))
              .append(" aim=").append(r1(autoAim.getTurretTargetDeg()))
              .append(" lead_shift=").append(r1(autoAim.getMovingAimShiftDeg()))
              .append(" no_aim_zone=").append(autoAim.isInNoAimZone() ? 1 : 0)
              .append(" turret_target=").append(r1(turret.getTargetDeg()))
              .append(" turret_angle=").append(r1(turret.getAngleDeg()))
              .append(" on_target=").append(turret.isOnTarget() ? 1 : 0);
        android.util.Log.d("TurretAim", aimLog.toString());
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
        telemetry.addData("Flywheel", "%s  %.0f / %.0f%s%s", isSpinning() ? "ON" : "OFF",
                getCurrentVelocity(), getTargetVelocity(), isAtSpeed() ? "  AT SPEED" : "",
                velocityTrim == 0 ? "" : String.format("   (map %+.0f)", velocityTrim));
    }
}
