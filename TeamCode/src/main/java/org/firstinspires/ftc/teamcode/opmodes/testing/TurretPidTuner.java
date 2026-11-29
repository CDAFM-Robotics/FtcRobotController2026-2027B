package org.firstinspires.ftc.teamcode.opmodes.testing;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.devices.FusedTurretAngleSource;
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
 * (run,t,target,angle,power,stage). Then it returns to 0 and waits for the next run number.
 *
 * mode=open makes "steps" raw servo powers instead of angles (open loop, for measuring the servo's response).
 * loopMs pads each loop to that period, so the gains are tuned at the loop rate of the real TeleOp (about 20 ms)
 * rather than this OpMode's bare 5 ms.
 *
 * Keys: run, mode, loopMs, steps, hold, primaryKP, primaryKI, primaryKD, secondaryKP, secondaryKI, secondaryKD,
 *       secondarySwitchDeg, integralMaxPower, derivativeFilter, leadSec, coastBandDeg, settleRateDegPerSec,
 *       maxPower, toleranceDeg.
 *
 * Only the turret moves. Start with the turret near mechanical zero. gamepad1 B (Circle) aborts the current run.
 */
@TeleOp(name = "Turret PID Tuner", group = "Testing")
public class TurretPidTuner extends OpMode {

    private static final String CONFIG = "/sdcard/FIRST/turret_pid.txt";
    private static final String LOG = "/sdcard/FIRST/turret_pid_log.csv";
    private static final int MAX_SAMPLES = 6000;

    // Safety: stop driving if the angle is not changing while real power is applied (stale sensor read, jam, cord),
    // or if the angle leaves the range a healthy run can reach.
    private static final double STALL_POWER = 0.25, STALL_SEC = 0.4, STALL_MOVE_DEG = 0.5, ANGLE_LIMIT_DEG = 200;

    private TurretSubsystem turret;
    private java.util.List<LynxModule> hubs;
    private boolean faulted = false;
    private double stallRefAngle = Double.NaN;
    private long stallRefNs = 0;

    private long lastRun = Long.MIN_VALUE;
    private boolean firstRead = true;
    private double[] steps = new double[0];
    private double holdSec = 1.2;
    private boolean openLoop = false;
    private double loopMs = 20;
    private long lastLoopStartNs = 0;
    private int stepIndex = -1;          // -1 = idle
    private long runStartNs, stepStartNs, lastConfigCheckNs;
    private long activeRun = 0;
    private String status = "waiting for a run number in " + CONFIG;

    private final float[] sT = new float[MAX_SAMPLES], sTarget = new float[MAX_SAMPLES],
            sAngle = new float[MAX_SAMPLES], sPower = new float[MAX_SAMPLES];
    private final byte[] sStage = new byte[MAX_SAMPLES];
    private int n = 0;

    @Override
    public void init() {
        turret = new TurretSubsystem(hardwareMap, "pollenLauncherServo",
                new FusedTurretAngleSource(hardwareMap, "frontRightDriveMotor", "pollenLauncherServoVoltage"));
        turret.init();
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

        if (faulted) {
            turret.setManualPower(0);
            turret.update();
            telemetry.addLine("FAULT: " + status);
            telemetry.addLine("Turret power is off. Stop the OpMode and check the turret and its cord.");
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
                if ((now - stepStartNs) / 1e9 >= holdSec) {
                    stepIndex++;
                    stepStartNs = now;
                }
                if (stepIndex >= steps.length) {
                    status = "run " + activeRun + " done, " + n + " samples";
                    finishRun();
                } else if (openLoop) {
                    turret.setManualPower(steps[stepIndex]);
                } else {
                    turret.setTargetDeg(steps[stepIndex]);
                }
            }
        }

        turret.update();

        // Safety checks, on what was just commanded and read.
        double a = turret.getAngleDeg(), pw = turret.getPower();
        if (!Double.isNaN(a)) {
            if (Math.abs(a) > ANGLE_LIMIT_DEG) fault("angle " + Math.round(a) + " deg is outside +/-" + (int) ANGLE_LIMIT_DEG);
            if (Math.abs(pw) < STALL_POWER || Double.isNaN(stallRefAngle) || Math.abs(a - stallRefAngle) > STALL_MOVE_DEG) {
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
            n++;
        }

        telemetry.addLine(status);
        turret.addTelemetry(telemetry);
        if (turret.getShakeTrips() > 0 && !faulted) fault("shake guard tripped: the loop was reversing hard");
        telemetry.addData("Step", stepIndex < 0 ? "-" : (stepIndex + 1) + " / " + steps.length);
        telemetry.addLine("gp1 B: abort the current run");
    }

    @Override
    public void stop() {
        turret.stop();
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
                    case "mode": openLoop = v.equalsIgnoreCase("open"); break;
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
                    case "integralSlowRate": TurretSubsystem.integralSlowRate = Double.parseDouble(v); break;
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
        if (run != lastRun && turret.isHomed() && newSteps.length > 0) {
            lastRun = run;
            activeRun = run;
            steps = newSteps;
            n = 0;
            stepIndex = 0;
            runStartNs = stepStartNs = System.nanoTime();
            status = "run " + run + " in progress";
        }
    }

    private void writeLog() {
        StringBuilder sb = new StringBuilder(n * 40 + 64);
        sb.append("run,t,target,angle,power,stage\n");
        for (int i = 0; i < n; i++) {
            sb.append(activeRun).append(',').append(sT[i]).append(',').append(sTarget[i]).append(',')
              .append(sAngle[i]).append(',').append(sPower[i]).append(',').append(sStage[i]).append('\n');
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
