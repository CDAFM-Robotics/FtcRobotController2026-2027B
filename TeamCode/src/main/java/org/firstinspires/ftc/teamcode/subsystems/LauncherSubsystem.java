package org.firstinspires.ftc.teamcode.subsystems;

import com.cdarobotics.cdalib.bindings.BindingManager;
import com.cdarobotics.cdalib.subsystems.Subsystem;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import android.util.Log;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.devices.FlywheelMotorDevice;
import org.firstinspires.ftc.teamcode.util.LoopProfiler;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

@Configurable
public class LauncherSubsystem extends Subsystem {

    // Flywheel loop gains. These are pushed into the motor devices every loop, so Panels edits are live.
    // power = (kS + kV*target + kP*err + kI*integral) * (nominalVoltage / Vbat), clamped to [0, 1]. No kD on purpose:
    // hub velocity comes in 20 ticks/s steps and a derivative term only amplifies that.
    public static double kP = 0.004;           // Dec 1: was 0.002. Recovery after a ball took 0.3-0.8 s; try 0.006 if it stays smooth
    public static double kI = 0.0005;          // Dec 1: was 0.0001, which needed ~20 s to remove an offset
    public static double kIMax = 0.1;          // cap on the integral's contribution, in power units
    // Measured Nov 6 2026 with Launcher Open Loop Test (7 levels 0.2-0.8, both wheels, R^2 0.9994):
    //   pollen kS 0.068 kV 3.72e-4   nectar kS 0.065 kV 3.74e-4   => 12 V free speed ~2500 ticks/s, 0.61 power at 1460
    // Dec 4 2026, bot 1.5 (second shaft with the 36 mm acceleration wheel added since the Nov 6 fit): Launcher Open
    // Loop Test with 8 s per level (the old 2.5 s was too short to settle, see that OpMode), no balls, 12.3-12.6 V.
    // Settled speeds 322 / 592 / 862 / 1084 / 1346 / 1636 / 1907 ticks/s at 0.2 .. 0.8 power. It is not one straight
    // line: about 0.02 power of extra drag comes in between 860 and 1080 ticks/s. kS and kV are the fit over the four
    // levels from 1084 up (the shooting range), good to 0.004 power there; below ~1000 this reads up to 0.03 high,
    // which only matters during spin-up. Before: kS 0.067 (bot 1.0) with kV 1/2335.
    // Checked the same day with Launcher Step Test at 1460: mean 1460, 89 % of samples exactly on target, integral
    // under 0.002 power, +20 overshoot, at speed in 1.30 s.
    public static double kS = 0.122;           // constant-drag power at nominalVoltage, for 1000-1900 ticks/s
    // Dec 1: kV 1/2680 -> 1/2335. Bot 1.5 logs (Nov 30 and Dec 1, 92 steady windows at 1265-1440 ticks/s) showed the
    // feedforward about 0.07 power short, so the wheel sat ~27 ticks/s under its target. The Nov 6 fit above was bot 1.0.
    // Dec 4: 1/2335 -> 1/2720 together with kS 0.067 -> 0.122 (see above). The slope is almost bot 1.0's again; the
    // extra shaft shows up as constant drag. The Dec 1 change had put its whole shortfall into kV because its data
    // (1265-1440 ticks/s) could not tell kS from kV.
    public static double kV = 1.0 / 2720.0;    // power per tick/s at nominalVoltage
    public static double nominalVoltage = 12.0; // battery compensation reference; 0 disables it
    public static int voltageReadPeriodMs = 250;
    public static int logEveryNLoops = 0;      // LauncherVelocity Log.d cadence; 0 = off. Dec 11: log off for loop speed; put back to bring the log back (was 1)

    // Bot 1.5 is Pollen-only: one flywheel, on the turret (Nectar removed Nov 21 2026).
    private final FlywheelMotorDevice pollenLauncherMotor;

    private BindingManager bindingManager;

    private final Telemetry telemetry;
    private final TelemetryManager panelsTelemetry;

    public LauncherSubsystem(HardwareMap hardwareMap, Telemetry telemetry, String pollenLauncherMotorName) {
        pollenLauncherMotor = new FlywheelMotorDevice(hardwareMap, pollenLauncherMotorName);

        this.telemetry = telemetry;
        this.panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
    }
    public void setBindings(BindingManager bindingManager, BooleanSupplier pollenMotor, BooleanSupplier increasePollenMotorVelocity, BooleanSupplier decreasePollenMotorVelocity) {
        bindingManager.addBinding("pollenMotor", pollenMotor);
        bindingManager.addBinding("increasePollenMotorVelocity", increasePollenMotorVelocity);
        bindingManager.addBinding("decreasePollenMotorVelocity", decreasePollenMotorVelocity);

        this.bindingManager = bindingManager;
    }

    public void setBindings(BindingManager bindingManager, BooleanSupplier pollenMotor) {
        setBindings(bindingManager, pollenMotor, () -> false, () -> false);
    }

    @Override
    public void init() {
        // Software loop drives raw power: make sure the hub's own velocity PID is not cascaded underneath it.
        // BRAKE so a wheel at target 0 stops quickly (Nov 15: coasting looked like the stop had failed). Each is set once; nothing re-reads them later.
        pollenLauncherMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        pollenLauncherMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        pollenLauncherMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        applyGains();
    }

    @Override
    public void init_loop() {

    }
    @Override
    public void start() {

    }

    private static final double POLLEN_LAUNCHER_DEFAULT_VELOCITY = 1460; // ~3321 RPM (ticks/sec = RPM / 60 * 28)

    private double pollenLauncherVelocity = POLLEN_LAUNCHER_DEFAULT_VELOCITY;

    // Target = base + offset. The base is the default above, or a supplier (AutoAimSubsystem's distance table) when
    // setVelocitySource was called and it returns a number (NaN = no value, use the default). The +/-20 buttons move
    // the offset, so they keep working on top of auto velocity.
    private DoubleSupplier pollenBaseSource = null;
    private double pollenOffset = 0;

    /** Use this as the base target velocity (ticks/s) instead of the fixed default. */
    public void setVelocitySource(DoubleSupplier pollenBase) {
        pollenBaseSource = pollenBase;
    }

    public double getPollenOffset() { return pollenOffset; }
    public void resetOffsets() { pollenOffset = 0; }

    /** The source's value, or the default when there is no source or it returns NaN. */
    private static double base(DoubleSupplier source, double defaultVelocity) {
        if (source == null) return defaultVelocity;
        double v = source.getAsDouble();
        return Double.isNaN(v) ? defaultVelocity : v;
    }

    public double getPollenTargetVelocity() { return pollenLauncherVelocity; }
    public double getPollenCurrentVelocity() { return pollenLauncherMotor.getCurrentVelocity(); }

    private final double LAUNCHER_MOTOR_VELOCITY_TUNING = 20;

    private boolean prevIncreasePollenVelocity = false;
    private boolean prevDecreasePollenVelocity = false;

    private long loopCount = 0;
    private final StringBuilder logLine = new StringBuilder(160);

    private void applyGains() {
        pollenLauncherMotor.setGains(kS, kV, kP, kI, kIMax).setNominalVoltage(nominalVoltage).setVoltageReadPeriodMs(voltageReadPeriodMs);
    }

    public void setPollenLauncherVelocity(double velocity) {
        pollenLauncherVelocity = velocity;
    }

    @Override
    public void update() {
        applyGains();   // cheap field copies; this is what makes the Panels sliders live

        boolean increasePollenNow = bindingManager.checkBinding("increasePollenMotorVelocity");
        boolean decreasePollenNow = bindingManager.checkBinding("decreasePollenMotorVelocity");

        if (increasePollenNow && !prevIncreasePollenVelocity) pollenOffset += LAUNCHER_MOTOR_VELOCITY_TUNING;
        if (decreasePollenNow && !prevDecreasePollenVelocity) pollenOffset -= LAUNCHER_MOTOR_VELOCITY_TUNING;

        prevIncreasePollenVelocity = increasePollenNow;
        prevDecreasePollenVelocity = decreasePollenNow;

        pollenLauncherVelocity = base(pollenBaseSource, POLLEN_LAUNCHER_DEFAULT_VELOCITY) + pollenOffset;

        if (bindingManager.checkBinding("pollenMotor")) {
            pollenLauncherMotor.setVelocity(pollenLauncherVelocity);
        } else {
            pollenLauncherMotor.setVelocity(0);
        }

        // Run the loop first so telemetry and the log describe this loop's command.
        pollenLauncherMotor.update();

        double pollenActual = pollenLauncherMotor.getCurrentVelocity();

        telemetry.addData("Pollen Launcher Target Velocity", pollenLauncherVelocity);
        telemetry.addData("Pollen Launcher Actual Velocity", pollenActual);

        panelsTelemetry.addData("Pollen Target Velocity", pollenLauncherVelocity);
        panelsTelemetry.addData("Pollen Actual Velocity", pollenActual);
        panelsTelemetry.addData("Pollen Power", pollenLauncherMotor.getLastOutput());
        panelsTelemetry.addData("Battery V", pollenLauncherMotor.getBatteryVoltage());
        // Panels only. Until Dec 10 this was update(telemetry), which also copied these four lines to the Driver
        // Station, where they flickered under the two steady lines above and said the same thing.
        if (panelsTelemetry.getShouldUpdateLines()) panelsTelemetry.update();

        // Per-loop record for offline analysis. Pollen keys unchanged (the log parsers rely on them); nectar_* keys
        // dropped with the Nectar wheel. Built without String.format; cadence from Panels.
        loopCount++;
        if (logEveryNLoops > 0 && loopCount % logEveryNLoops == 0) {
            StringBuilder sb = logLine;
            sb.setLength(0);
            sb.append("t_ms=").append(System.nanoTime() / 1_000_000L)
              .append(" pollen_target=").append((int) pollenLauncherMotor.getTargetVelocity())   // commanded: 0 when off
              .append(" pollen_actual=").append((int) pollenActual)
              .append(" pollen_power=").append(Math.round(pollenLauncherMotor.getLastOutput() * 1000) / 1000.0)
              .append(" vbat=").append(Math.round(pollenLauncherMotor.getBatteryVoltage() * 100) / 100.0);
            Log.d("LauncherVelocity", sb.toString());
        }
        LoopProfiler.mark("launcher");   // includes the bulk read when this is the first subsystem
    }

    @Override
    public void stop() {


    }
}
