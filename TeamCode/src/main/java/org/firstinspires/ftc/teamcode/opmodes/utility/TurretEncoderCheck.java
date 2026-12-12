package org.firstinspires.ftc.teamcode.opmodes.utility;

import android.util.Log;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

import java.util.List;

/**
 * Turret wiring check (Dec 10 2026): does the turret servo turn, and are both of its sensors read? On Dec 10 the
 * turret stopped answering during tuning and from the laptop a dead servo could not be told from a dead encoder.
 *
 * On start it turns the turret counterclockwise at 0.2 power for 0.5 s (about 50 deg), waits, turns it back
 * clockwise the same, and stops itself. No gamepad input. Start with the turret near straight forward. Only the
 * turret servo is driven; the Through Bore encoder is READ through the front-right drive motor's port, and that motor
 * is never powered.
 *
 * It reads the raw encoder count and the raw Axon feedback voltage, not the turret angle, so it works with no home.
 * Verdict:
 *   PASS                     - both sensors changed in both moves
 *   ENCODER NOT READ         - the Axon voltage changed, the encoder count did not (cable, port)
 *   AXON FEEDBACK NOT READ   - the other way round
 *   SERVO DID NOT MOVE       - neither changed (servo shut off after an overload, unplugged, or jammed)
 *
 * Every loop logs {@code TurretEncoderCheck: t_ms power counts volts}; the last line is {@code RESULT ...}.
 */
@Disabled   // Dec 11 2026: hidden for competition; remove this line to use it
@TeleOp(name = "Turret Encoder Check", group = "Utility")
public class TurretEncoderCheck extends OpMode {

    private static final String TAG = "TurretEncoderCheck";
    private static final double POWER = 0.2, MOVE_SEC = 0.5, PAUSE_SEC = 0.6;
    private static final int PASS_COUNTS = 200;        // about 4 turret degrees (16384 counts per turret turn)
    private static final double PASS_VOLTS = 0.05;     // about 5 servo degrees

    private CRServo servo;
    private DcMotorEx encoder;
    private AnalogInput axon;
    private List<LynxModule> hubs;

    private long startNs;
    private int c0, c1, c2;          // count at start, after the first move, after the second
    private double v0, vMin, vMax;   // Axon volts at start; range seen (it wraps, so the range is what counts)
    private int stage = 0;           // 0 ccw, 1 pause, 2 cw, 3 pause, 4 done
    private String result = "";

    @Override
    public void init() {
        org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem.fullLightOff(hardwareMap);   // nothing else here drives the light
        servo = hardwareMap.tryGet(CRServo.class, "pollenLauncherServo");
        encoder = hardwareMap.tryGet(DcMotorEx.class, "frontRightDriveMotor");
        axon = hardwareMap.tryGet(AnalogInput.class, "pollenLauncherServoVoltage");
        if (servo != null) servo.setDirection(DcMotorSimple.Direction.REVERSE);   // as in TurretSubsystem
        // An earlier ModularOpMode leaves the hubs in MANUAL bulk caching, where a read repeats until cleared.
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        telemetry.addLine("Turret Encoder Check: on START the turret turns about 50 deg left, then back.");
        telemetry.addLine("Start with the turret near straight forward. Nothing else moves.");
        if (servo == null) telemetry.addLine("pollenLauncherServo is NOT in the configuration");
        if (encoder == null) telemetry.addLine("frontRightDriveMotor is NOT in the configuration");
        if (axon == null) telemetry.addLine("pollenLauncherServoVoltage is NOT in the configuration");
    }

    @Override
    public void start() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        startNs = System.nanoTime();
        c0 = c1 = c2 = encoder == null ? 0 : encoder.getCurrentPosition();
        v0 = vMin = vMax = axon == null ? 0 : axon.getVoltage();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        double t = (System.nanoTime() - startNs) / 1e9;
        int counts = encoder == null ? 0 : encoder.getCurrentPosition();
        double volts = axon == null ? 0 : axon.getVoltage();
        vMin = Math.min(vMin, volts);
        vMax = Math.max(vMax, volts);

        double p = 0;
        if (t < MOVE_SEC) { stage = 0; p = POWER; }
        else if (t < MOVE_SEC + PAUSE_SEC) { stage = 1; c1 = counts; }
        else if (t < 2 * MOVE_SEC + PAUSE_SEC) { stage = 2; p = -POWER; }
        else if (t < 2 * MOVE_SEC + 2 * PAUSE_SEC) { stage = 3; c2 = counts; }
        else if (stage != 4) {
            stage = 4;
            boolean enc = Math.abs(c1 - c0) >= PASS_COUNTS && Math.abs(c2 - c1) >= PASS_COUNTS;
            boolean ax = vMax - vMin >= PASS_VOLTS;
            String verdict = enc && ax ? "PASS" : (ax ? "ENCODER NOT READ" : (enc ? "AXON FEEDBACK NOT READ" : "SERVO DID NOT MOVE"));
            result = String.format("%s  encoder counts %d then %d (%.0f, %.0f turret deg)  Axon %.3f V at start, range %.3f V",
                    verdict, c1 - c0, c2 - c1, (c1 - c0) * 360.0 / 16384, (c2 - c1) * 360.0 / 16384, v0, vMax - vMin);
            Log.i(TAG, "RESULT " + result);
        }
        if (servo != null) servo.setPower(TurretSubsystem.servoReversed ? -p : p);
        if (stage != 4) Log.d(TAG, String.format("t_ms=%d power=%.2f counts=%d volts=%.3f", (long) (t * 1000), p, counts, volts));

        telemetry.addData("Stage", stage == 4 ? "done" : stage == 0 ? "turning left" : stage == 2 ? "turning right" : "pause");
        telemetry.addData("Encoder count", "%d (start %d)", counts, c0);
        telemetry.addData("Axon volts", "%.3f (start %.3f)", volts, v0);
        if (stage == 4) telemetry.addLine(result);
    }

    @Override
    public void stop() {
        if (servo != null) servo.setPower(0);
    }
}
