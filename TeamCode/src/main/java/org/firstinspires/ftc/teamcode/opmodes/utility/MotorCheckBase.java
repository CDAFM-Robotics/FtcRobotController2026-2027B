package org.firstinspires.ftc.teamcode.opmodes.utility;

import android.util.Log;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * One-motor wiring check (Dec 8 2026). On start it runs ONE motor at a low power for a short time, then stops
 * itself. No gamepad input. Nothing else is driven: no servos, and never the drive base.
 *
 * <p>With an encoder it reports the ticks moved and PASS / FAIL; without one (the intake) it reports only the motor
 * current, which shows that the motor is connected and drawing power. While running it also watches the encoder
 * counts of the other two Expansion Hub motor ports (read only), so an encoder cable in the wrong port shows up as
 * that port moving instead.
 *
 * <p>Every loop logs {@code <tag>: t_ms power pos vel amps}; the last line is {@code RESULT ...}.
 */
public abstract class MotorCheckBase extends OpMode {

    private static final String[] EXPANSION_HUB_MOTORS = {"pollenLauncherMotor", "transferMotor", "intakeMotor"};

    private final String tag, motorName;
    private final DcMotorSimple.Direction direction;
    private final boolean hasEncoder;
    private final double power, runSeconds;
    private final int passTicks;

    private DcMotorEx motor;
    private final DcMotorEx[] watched = new DcMotorEx[EXPANSION_HUB_MOTORS.length];
    private final int[] watchedStart = new int[EXPANSION_HUB_MOTORS.length];
    private int startPos;
    private double peakVel, peakAmps;
    private boolean done;

    protected MotorCheckBase(String tag, String motorName, DcMotorSimple.Direction direction, boolean hasEncoder,
                             double power, double runSeconds, int passTicks) {
        this.tag = tag;
        this.motorName = motorName;
        this.direction = direction;
        this.hasEncoder = hasEncoder;
        this.power = power;
        this.runSeconds = runSeconds;
        this.passTicks = passTicks;
    }

    @Override
    public void init() {
        org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem.fullLightOff(hardwareMap);   // nothing else here drives the light
        motor = hardwareMap.get(DcMotorEx.class, motorName);
        motor.setDirection(direction);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        for (int i = 0; i < watched.length; i++) {
            watched[i] = EXPANSION_HUB_MOTORS[i].equals(motorName) ? null
                    : hardwareMap.tryGet(DcMotorEx.class, EXPANSION_HUB_MOTORS[i]);
        }
        telemetry.addLine("START runs " + motorName + " at " + power + " for " + runSeconds + " s, then stops.");
    }

    @Override
    public void start() {
        startPos = motor.getCurrentPosition();
        for (int i = 0; i < watched.length; i++) watchedStart[i] = watched[i] == null ? 0 : watched[i].getCurrentPosition();
        peakVel = 0;
        peakAmps = 0;
        done = false;
        resetRuntime();
    }

    @Override
    public void loop() {
        double t = getRuntime();
        boolean running = t < runSeconds;
        double p = running ? power : 0;
        motor.setPower(p);
        int pos = motor.getCurrentPosition();
        double vel = motor.getVelocity();
        double amps = motor.getCurrent(CurrentUnit.AMPS);
        peakVel = Math.max(peakVel, Math.abs(vel));
        peakAmps = Math.max(peakAmps, amps);
        int moved = Math.abs(pos - startPos);
        String verdict = !hasEncoder ? "NO-ENCODER" : (moved >= passTicks ? "PASS" : "FAIL");
        if (t < runSeconds + 1.0) {
            Log.d(tag, String.format("t_ms=%d power=%.2f pos=%d vel=%.0f amps=%.2f", (long) (t * 1000), p, pos, vel, amps));
        } else if (!done) {
            done = true;
            Log.d(tag, String.format("RESULT moved=%d peak_vel=%.0f peak_amps=%.2f %s", moved, peakVel, peakAmps, verdict));
            for (int i = 0; i < watched.length; i++) {
                if (watched[i] == null) continue;
                Log.d(tag, String.format("OTHER %s moved=%d", EXPANSION_HUB_MOTORS[i],
                        watched[i].getCurrentPosition() - watchedStart[i]));
            }
        }
        telemetry.addData(motorName, running ? "RUNNING" : "stopped");
        telemetry.addData("Peak current", "%.2f A", peakAmps);
        if (hasEncoder) {
            telemetry.addData("Ticks moved", moved);
            telemetry.addData("Peak speed", "%.0f ticks/s", peakVel);
            if (!running) telemetry.addData("Encoder", moved >= passTicks ? "PASS" : "FAIL (no counts: check the cable)");
        } else {
            telemetry.addLine("No encoder on this motor: watch that it turns.");
        }
    }

    @Override
    public void stop() {
        motor.setPower(0);
    }
}
