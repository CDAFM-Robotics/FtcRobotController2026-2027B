package org.firstinspires.ftc.teamcode.opmodes.testing;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.devices.FlywheelMotorDevice;
import org.firstinspires.ftc.teamcode.devices.FusedTurretAngleSource;
import org.firstinspires.ftc.teamcode.subsystems.LauncherSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;

/**
 * Turret PID tuning rig, driven from a laptop over adb so gains can be changed without re-installing.
 *
 * While running it watches /sdcard/FIRST/turret_pid.txt (key=value lines). Each time the "run" number in that file
 * changes it copies the gains into TurretSubsystem, steps the turret through "steps" (comma-separated target angles,
 * each held for "hold" seconds), records every loop, and writes /sdcard/FIRST/turret_pid_log.csv
 * (run,t,target,angle,power,stage,step,phase,fly). Then it returns to 0 and waits for the next run number.
 *
 * mode=open makes "steps" raw servo powers instead of angles (open loop, for measuring the servo's response).
 * loopMs pads each loop to that period, so the gains are tuned at the loop rate of the real TeleOp (about 20 ms)
 * rather than this OpMode's bare 5 ms.
 *
 * mode=breakaway measures the rubber band on the wire umbilical (Dec 10 2026). "steps" are angles. At each one the
 * turret is positioned closed loop for "hold" seconds, left unpowered for restSec (does the band pull it back?), then
 * the power is ramped up from 0 at rampRate per second until the turret has moved breakDeg (or the power reaches
 * rampMax); then the same again with the power ramped the other way. The log's phase column says which part each
 * sample belongs to: 0 positioning, 1 rest, 2 ramp counterclockwise (+), 3 positioning, 4 rest, 5 ramp clockwise (-).
 * The power that balances the band at that angle is midway between the two breakaway powers.
 *
 * Keys: run, mode, loopMs, steps, hold, primaryKP, primaryKI, primaryKD, secondaryKP, secondaryKI, secondaryKD,
 *       secondarySwitchDeg, integralMaxPower, derivativeFilter, leadSec, coastBandDeg, settleRateDegPerSec,
 *       maxPower, toleranceDeg, integralFloorPower, integralReverseFloorPower, integralBandFloorPower,
 *       integralSlowRate, servoDeadPower, springBandZonePower,
 *       springCompensation (true/false), springAngles and springPowers (comma-separated, same length),
 *       springHoldScale, sweepRate, trackMinRate, trackDeadPower, trackSpeedPerPower, trackLeadSec, trackKP, stopDecel, accelLeadSec, noReverseRate, restSec, rampRate, rampMax, breakDeg.
 *
 * mode=sweep moves the target smoothly instead of stepping it: from each angle in "steps" to the next at sweepRate
 * degrees per second, then holding there for "hold" seconds. For checking how the turret follows a moving aim
 * (shoot-while-moving). The log's phase column is 1 while the target is moving and 0 while it holds.
 *
 * mode=hold applies each of "holdPowers" for restSec at each angle in "steps" (positioning closed loop for "hold"
 * seconds before each one), to find the power that just stops the band pulling the turret back. Phase column: 0
 * positioning, 10 + the index of the power while it is applied.
 *
 * servoRestart=<number>: each time the number changes, the servo's signal is dropped for 0.6 s and restored, which
 * brings back an Axon that shut itself off after an overload. (Dec 10: a straight reversal from +0.3 to -0.3 power at
 * 245 deg/s did that. In open mode put a 0 step between powers of opposite sign.)
 *
 * flywheel=<ticks/s> spins the launcher wheel at that speed during the runs (0 = off, the default), to check the
 * turret behaves the same with the wheel turning. It uses LauncherSubsystem's gains. The wheel stops on a fault and
 * when the OpMode stops.
 *
 * Only the turret (and the flywheel, when asked for) moves. Start with the turret near mechanical zero. gamepad1 B (Circle) aborts the current run.
 */
@Disabled   // Dec 11 2026: hidden for competition; remove this line to use it
@TeleOp(name = "Turret PID Tuner", group = "Testing")
public class TurretPidTuner extends OpMode {

    private static final String CONFIG = "/sdcard/FIRST/turret_pid.txt";
    private static final String LOG = "/sdcard/FIRST/turret_pid_log.csv";
    private static final int MAX_SAMPLES = 30000;

    // Safety: stop driving if the angle is not changing while real power is applied (stale sensor read, jam, cord),
    // or if the angle leaves the range a healthy run can reach.
    private static final double STALL_POWER = 0.25, STALL_SEC = 0.4, STALL_MOVE_DEG = 0.5, ANGLE_LIMIT_DEG = 200;

    private TurretSubsystem turret;
    private FlywheelMotorDevice flywheel;
    private double flywheelTps = 0;
    private java.util.List<LynxModule> hubs;
    private boolean faulted = false;
    private double stallRefAngle = Double.NaN;
    private long stallRefNs = 0;

    private long lastRun = Long.MIN_VALUE;
    private boolean firstRead = true;
    private double[] steps = new double[0];
    private double holdSec = 1.2;
    private boolean openLoop = false;
    private boolean breakaway = false;
    private boolean holdMode = false;
    private boolean sweepMode = false;
    private double sweepRate = 40, sweepFrom = 0;
    private double[] holdPowers = new double[0];
    private int holdIndex = 0;
    private long servoRestart = Long.MIN_VALUE;
    private long signalOnAtNs = 0;       // not 0: the servo signal is off until then
    private double restSec = 0.6, rampRate = 0.04, rampMax = 0.35, breakDeg = 1.5;
    private int phase = 0;               // breakaway mode: see the class comment
    private long phaseStartNs = 0;
    private double phaseStartAngle = 0;
    private double loopMs = 20;
    private long lastLoopStartNs = 0;
    private int stepIndex = -1;          // -1 = idle
    private long runStartNs, stepStartNs, lastConfigCheckNs;
    private long activeRun = 0;
    private String status = "waiting for a run number in " + CONFIG;

    private final float[] sT = new float[MAX_SAMPLES], sTarget = new float[MAX_SAMPLES],
            sAngle = new float[MAX_SAMPLES], sPower = new float[MAX_SAMPLES];
    private final byte[] sStage = new byte[MAX_SAMPLES], sPhase = new byte[MAX_SAMPLES];
    private final short[] sStep = new short[MAX_SAMPLES], sFly = new short[MAX_SAMPLES];
    private int n = 0;

    @Override
    public void init() {
        org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem.fullLightOff(hardwareMap);   // nothing else here drives the light
        turret = new TurretSubsystem(hardwareMap, "pollenLauncherServo",
                new FusedTurretAngleSource(hardwareMap, "frontRightDriveMotor", "pollenLauncherServoVoltage"));
        turret.init();
        saveTurretSettings();
        flywheel = new FlywheelMotorDevice(hardwareMap, "pollenLauncherMotor");
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        // This is a plain OpMode, not a ModularOpMode, so nothing clears the hubs' bulk cache for us. An earlier
        // ModularOpMode leaves the hubs in MANUAL mode, where every read returns the same stale value forever
        // (Nov 28: the angle froze and the turret was driven at full power for the whole run). Clear it every loop.
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
    }

    @Override
    public void init_loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        turret.init_loop();
        telemetry.addLine("Turret PID Tuner: only the turret moves. Start near mechanical zero.");
    }

    @Override
    public void loop() {
        // Pad the loop to loopMs so the controller sees the same period as in the real TeleOp.
        if (loopMs > 0 && lastLoopStartNs != 0) {
            long waitNs = (long) (loopMs * 1e6) - (System.nanoTime() - lastLoopStartNs);
            if (waitNs > 0) {
                try { Thread.sleep(waitNs / 1_000_000L, (int) (waitNs % 1_000_000L)); } catch (InterruptedException e) { Thread.currentThread().interrupt(); }
            }
        }
        long now = System.nanoTime();
        lastLoopStartNs = now;
        for (LynxModule hub : hubs) hub.clearBulkCache();

        flywheel.setGains(LauncherSubsystem.kS, LauncherSubsystem.kV, LauncherSubsystem.kP, LauncherSubsystem.kI, LauncherSubsystem.kIMax)
                .setNominalVoltage(LauncherSubsystem.nominalVoltage).setVoltageReadPeriodMs(LauncherSubsystem.voltageReadPeriodMs);
        flywheel.setVelocity(faulted ? 0 : Math.max(0, Math.min(2000, flywheelTps)));
        flywheel.update();

        if (faulted) {
            turret.setManualPower(0);
            turret.update();
            if (now - lastConfigCheckNs > 300_000_000L) {   // only to see a servoRestart request, which clears the fault
                lastConfigCheckNs = now;
                readConfig();
            }
            if (signalOnAtNs != 0 && now >= signalOnAtNs) {
                turret.setServoSignal(true);
                signalOnAtNs = 0;
                faulted = false;
                stallRefAngle = Double.NaN;
                status = "servo restarted; fault cleared";
            }
            telemetry.addLine("FAULT: " + status);
            telemetry.addLine("Turret power is off. Check the turret and its cord, then stop the OpMode or send servoRestart.");
            return;
        }

        if (stepIndex < 0) {
            if (now - lastConfigCheckNs > 300_000_000L) {
                lastConfigCheckNs = now;
                readConfig();
            }
            if (turret.isHomed()) turret.setTargetDeg(0);
        } else {
            if (gamepad1.b) {
                status = "run " + activeRun + " ABORTED";
                finishRun();
            } else {
                if (sweepMode) {
                    runSweep(now);
                } else if (holdMode) {
                    runHold(now);
                } else if (breakaway) {
                    runBreakaway(now);
                } else if ((now - stepStartNs) / 1e9 >= holdSec) {
                    stepIndex++;
                    stepStartNs = now;
                }
                if (stepIndex >= steps.length) {
                    status = "run " + activeRun + " done, " + n + " samples";
                    finishRun();
                } else if (breakaway || holdMode || sweepMode) {
                    // commanded in runBreakaway() / runHold()
                } else if (openLoop) {
                    turret.setManualPower(steps[stepIndex]);
                } else {
                    turret.setTargetDeg(steps[stepIndex]);
                }
            }
        }

        turret.update();
        if (signalOnAtNs != 0 && now >= signalOnAtNs) {
            turret.setServoSignal(true);
            signalOnAtNs = 0;
        }

        // Safety checks, on what was just commanded and read.
        double a = turret.getAngleDeg(), pw = turret.getPower();
        if (!Double.isNaN(a)) {
            if (Math.abs(a) > ANGLE_LIMIT_DEG) fault("angle " + Math.round(a) + " deg is outside +/-" + (int) ANGLE_LIMIT_DEG);
            boolean ramping = stepIndex >= 0 && breakaway && (phase == 2 || phase == 5);   // a ramp is meant to push a still turret; it is bounded by rampMax
            if (ramping || Math.abs(pw) < STALL_POWER || Double.isNaN(stallRefAngle) || Math.abs(a - stallRefAngle) > STALL_MOVE_DEG) {
                stallRefAngle = a;
                stallRefNs = now;
            } else if ((now - stallRefNs) / 1e9 > STALL_SEC) {
                fault("angle stuck at " + Math.round(a) + " deg with power " + pw);
            }
        }

        if (stepIndex >= 0 && n < MAX_SAMPLES) {
            sT[n] = (float) ((now - runStartNs) / 1e9);
            sTarget[n] = (float) turret.getTargetDeg();
            sAngle[n] = (float) turret.getAngleDeg();
            sPower[n] = (float) turret.getPower();
            sStage[n] = (byte) (turret.isSecondaryStage() ? 2 : 1);
            sStep[n] = (short) stepIndex;
            sPhase[n] = (byte) (breakaway || holdMode || sweepMode ? phase : 0);
            sFly[n] = (short) flywheel.getLastVelocity();
            n++;
        }

        telemetry.addLine(status);
        turret.addTelemetry(telemetry);
        if (turret.getShakeTrips() > 0 && !faulted) fault("shake guard tripped: the loop was reversing hard");
        telemetry.addData("Step", stepIndex < 0 ? "-" : (stepIndex + 1) + " / " + steps.length + (breakaway ? "  phase " + phase : ""));
        telemetry.addData("Flywheel", "%.0f -> %.0f ticks/s", flywheel.getLastVelocity(), flywheel.getTargetVelocity());
        telemetry.addData("Band compensation", "%s  %.3f", TurretSubsystem.springCompensation ? "ON" : "off", turret.getSpringPower());
        telemetry.addLine("gp1 B: abort the current run");
    }

    @Override
    public void stop() {
        restoreTurretSettings();
        flywheel.setVelocity(0);
        flywheel.update();
        turret.stop();
    }

    /** One loop of sweep mode: the target glides from the previous waypoint to steps[stepIndex], then holds. */
    private void runSweep(long now) {
        if (stepIndex >= steps.length) return;
        double t = (now - stepStartNs) / 1e9;
        double to = steps[stepIndex], span = Math.abs(to - sweepFrom);
        double rate = Math.max(1, sweepRate);
        double moved = Math.min(span, rate * t);
        phase = moved < span ? 1 : 0;
        turret.setTargetDeg(sweepFrom + Math.signum(to - sweepFrom) * moved);
        if (t >= span / rate + holdSec) {
            sweepFrom = to;
            stepIndex++;
            stepStartNs = now;
        }
    }

    /** One loop of hold mode: position, then apply holdPowers[holdIndex] for restSec; next power, then next angle. */
    private void runHold(long now) {
        if (stepIndex >= steps.length) return;
        double t = (now - phaseStartNs) / 1e9;
        boolean next;
        if (phase == 0) {
            turret.setTargetDeg(steps[stepIndex]);
            next = t >= holdSec;
        } else {
            turret.setManualPower(holdPowers[holdIndex]);
            next = t >= restSec;
        }
        if (!next) return;
        phaseStartNs = now;
        if (phase == 0) {
            phase = 10 + holdIndex;
        } else {
            phase = 0;
            holdIndex++;
            if (holdIndex >= holdPowers.length) {
                holdIndex = 0;
                stepIndex++;
                stepStartNs = now;
            }
        }
    }

    /** One loop of breakaway mode: commands the turret for the current phase and moves on when the phase is over. */
    private void runBreakaway(long now) {
        if (stepIndex >= steps.length) return;
        double t = (now - phaseStartNs) / 1e9;
        double a = turret.getAngleDeg();
        boolean next = false;
        switch (phase) {
            case 0: case 3:   // position closed loop
                turret.setTargetDeg(steps[stepIndex]);
                next = t >= holdSec;
                break;
            case 1: case 4:   // unpowered
                turret.setManualPower(0);
                next = t >= restSec;
                break;
            default: {        // 2: ramp +, 5: ramp -
                double p = Math.min(rampMax, rampRate * t) * (phase == 2 ? 1 : -1);
                boolean moved = Math.abs(a - phaseStartAngle) >= breakDeg;
                turret.setManualPower(moved ? 0 : p);
                next = moved || rampRate * t >= rampMax + rampRate * 0.3;   // hold rampMax 0.3 s before giving up
                break;
            }
        }
        if (next) {
            phase++;
            phaseStartNs = now;
            phaseStartAngle = a;
            if (phase > 5) {
                phase = 0;
                stepIndex++;
                stepStartNs = now;
            }
        }
    }

    private void fault(String why) {
        if (faulted) return;
        faulted = true;
        status = why;
        turret.setManualPower(0);
        turret.stop();
        if (stepIndex >= 0) finishRun();
    }

    private void finishRun() {
        writeLog();
        stepIndex = -1;
    }

    private void readConfig() {
        File f = new File(CONFIG);
        if (!f.exists()) return;
        long run = Long.MIN_VALUE;
        double[] newSteps = steps;
        try (BufferedReader br = new BufferedReader(new FileReader(f))) {
            String line;
            while ((line = br.readLine()) != null) {
                int eq = line.indexOf('=');
                if (eq < 0) continue;
                String k = line.substring(0, eq).trim(), v = line.substring(eq + 1).trim();
                switch (k) {
                    case "run": run = Long.parseLong(v); break;
                    case "hold": holdSec = Double.parseDouble(v); break;
                    case "mode": openLoop = v.equalsIgnoreCase("open"); breakaway = v.equalsIgnoreCase("breakaway"); holdMode = v.equalsIgnoreCase("hold"); sweepMode = v.equalsIgnoreCase("sweep"); break;
                    case "sweepRate": sweepRate = Double.parseDouble(v); break;
                    case "trackMinRate": TurretSubsystem.trackMinRateDegPerSec = Double.parseDouble(v); break;
                    case "trackDeadPower": TurretSubsystem.trackDeadPower = Double.parseDouble(v); break;
                    case "trackSpeedPerPower": TurretSubsystem.trackSpeedPerPower = Double.parseDouble(v); break;
                    case "trackLeadSec": TurretSubsystem.trackLeadSec = Double.parseDouble(v); break;
                    case "trackKP": TurretSubsystem.trackKP = Double.parseDouble(v); break;
                    case "holdPowers": holdPowers = parseList(v); break;
                    case "servoRestart": {
                        long r = Long.parseLong(v);
                        if (servoRestart != Long.MIN_VALUE && r != servoRestart && turret.setServoSignal(false)) {
                            signalOnAtNs = System.nanoTime() + 600_000_000L;
                        }
                        servoRestart = r;
                        break;
                    }
                    case "flywheel": flywheelTps = Double.parseDouble(v); break;
                    case "restSec": restSec = Double.parseDouble(v); break;
                    case "rampRate": rampRate = Double.parseDouble(v); break;
                    case "rampMax": rampMax = Math.min(0.5, Double.parseDouble(v)); break;
                    case "breakDeg": breakDeg = Double.parseDouble(v); break;
                    case "springCompensation": TurretSubsystem.springCompensation = Boolean.parseBoolean(v); break;
                    case "springHoldScale": TurretSubsystem.springHoldScale = Double.parseDouble(v); break;
                    case "springAngles": TurretSubsystem.springAnglesDeg = parseList(v); break;
                    case "springPowers": TurretSubsystem.springPowers = parseList(v); break;
                    case "loopMs": loopMs = Double.parseDouble(v); break;
                    case "steps": {
                        String[] parts = v.split(",");
                        newSteps = new double[parts.length];
                        for (int i = 0; i < parts.length; i++) newSteps[i] = Double.parseDouble(parts[i].trim());
                        break;
                    }
                    case "primaryKP": TurretSubsystem.primaryKP = Double.parseDouble(v); break;
                    case "primaryKI": TurretSubsystem.primaryKI = Double.parseDouble(v); break;
                    case "primaryKD": TurretSubsystem.primaryKD = Double.parseDouble(v); break;
                    case "secondaryKP": TurretSubsystem.secondaryKP = Double.parseDouble(v); break;
                    case "secondaryKI": TurretSubsystem.secondaryKI = Double.parseDouble(v); break;
                    case "secondaryKD": TurretSubsystem.secondaryKD = Double.parseDouble(v); break;
                    case "secondarySwitchDeg": TurretSubsystem.secondarySwitchDeg = Double.parseDouble(v); break;
                    case "integralMaxPower": TurretSubsystem.integralMaxPower = Double.parseDouble(v); break;
                    case "derivativeFilter": TurretSubsystem.derivativeFilter = Double.parseDouble(v); break;
                    case "integralFloorPower": TurretSubsystem.integralFloorPower = Double.parseDouble(v); break;
                    case "integralReverseFloorPower": TurretSubsystem.integralReverseFloorPower = Double.parseDouble(v); break;
                    case "integralBandFloorPower": TurretSubsystem.integralBandFloorPower = Double.parseDouble(v); break;
                    case "springPulsePower": TurretSubsystem.springPulsePower = Double.parseDouble(v); break;
                    case "springBandZonePower": TurretSubsystem.springBandZonePower = Double.parseDouble(v); break;
                    case "servoDeadPower": TurretSubsystem.servoDeadPower = Double.parseDouble(v); break;
                    case "integralSlowRate": TurretSubsystem.integralSlowRate = Double.parseDouble(v); break;
                    case "stopDecel": TurretSubsystem.stopDecelDegPerSec2 = Double.parseDouble(v); break;
                    case "accelLeadSec": TurretSubsystem.accelLeadSec = Double.parseDouble(v); break;
                    case "noReverseRate": TurretSubsystem.noReverseRateDegPerSec = Double.parseDouble(v); break;
                    case "leadSec": TurretSubsystem.leadSec = Double.parseDouble(v); break;
                    case "coastBandDeg": TurretSubsystem.coastBandDeg = Double.parseDouble(v); break;
                    case "settleRateDegPerSec": TurretSubsystem.settleRateDegPerSec = Double.parseDouble(v); break;
                    case "maxPower": TurretSubsystem.maxPower = Double.parseDouble(v); break;
                    case "toleranceDeg": TurretSubsystem.toleranceDeg = Double.parseDouble(v); break;
                    default: break;
                }
            }
        } catch (IOException | NumberFormatException e) {
            status = "bad " + CONFIG + ": " + e.getMessage();
            return;
        }
        if (run == Long.MIN_VALUE) return;
        if (firstRead) {            // a file left over from an earlier session must not start a run by itself
            firstRead = false;
            lastRun = run;
            status = "ready; waiting for a new run number (file has " + run + ")";
            return;
        }
        if (run != lastRun && !faulted && turret.isHomed() && newSteps.length > 0) {
            lastRun = run;
            activeRun = run;
            steps = newSteps;
            n = 0;
            if (holdMode && holdPowers.length == 0) { status = "mode=hold needs holdPowers"; return; }
            stepIndex = 0;
            sweepFrom = turret.getAngleDeg();
            holdIndex = 0;
            phase = 0;
            runStartNs = stepStartNs = phaseStartNs = System.nanoTime();
            status = "run " + run + " in progress";
        }
    }

    // Everything a run changes in TurretSubsystem is put back when this OpMode stops. Until Dec 10 it was not: a last
    // run with springCompensation=false left the compensation off for the Whole Bot Test that followed (the values
    // live until the robot app restarts), and the turret hunted through a volley.
    private final java.util.Map<java.lang.reflect.Field, Object> savedSettings = new java.util.HashMap<>();

    private void saveTurretSettings() {
        for (java.lang.reflect.Field f : TurretSubsystem.class.getFields()) {
            int m = f.getModifiers();
            if (!java.lang.reflect.Modifier.isStatic(m) || java.lang.reflect.Modifier.isFinal(m)) continue;
            try {
                Object v = f.get(null);
                savedSettings.put(f, v instanceof double[] ? ((double[]) v).clone() : v);
            } catch (IllegalAccessException ignored) { }
        }
    }

    private void restoreTurretSettings() {
        for (java.util.Map.Entry<java.lang.reflect.Field, Object> e : savedSettings.entrySet()) {
            try { e.getKey().set(null, e.getValue()); } catch (IllegalAccessException ignored) { }
        }
    }

    private static double[] parseList(String v) {
        String[] parts = v.split(",");
        double[] out = new double[parts.length];
        for (int i = 0; i < parts.length; i++) out[i] = Double.parseDouble(parts[i].trim());
        return out;
    }

    private void writeLog() {
        StringBuilder sb = new StringBuilder(n * 40 + 64);
        sb.append("run,t,target,angle,power,stage,step,phase,fly\n");
        for (int i = 0; i < n; i++) {
            sb.append(activeRun).append(',').append(sT[i]).append(',').append(sTarget[i]).append(',')
              .append(sAngle[i]).append(',').append(sPower[i]).append(',').append(sStage[i]).append(',')
              .append(sStep[i]).append(',').append(sPhase[i]).append(',').append(sFly[i]).append('\n');
        }
        try (FileWriter fw = new FileWriter(LOG + ".tmp")) {
            fw.write(sb.toString());
        } catch (IOException e) {
            status = "could not write the log: " + e.getMessage();
            return;
        }
        new File(LOG + ".tmp").renameTo(new File(LOG));
    }
}
