package org.firstinspires.ftc.teamcode.opmodes.utility;

import android.util.Log;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.devices.AxonTurretAngleSource;
import org.firstinspires.ftc.teamcode.devices.FusedTurretAngleSource;

/**
 * Clocks the turret servo for re-assembly: turns the Axon, with its gear OFF the turret, to the shaft angle the code
 * expects when the turret is at mechanical zero. Mesh the gear at that point and the calibration in the code
 * ({@link AxonTurretAngleSource#servoDegAtZero}) is true again, so the absolute start and the fusion work as before
 * with nothing re-measured.
 *
 * The target is servoDegAtZero (plus the servo angle for clockTurretDeg, if the turret is held somewhere other than
 * mechanical zero). Mechanical zero is the launcher pointing straight out the robot's FRONT with the cord untwisted
 * (AutoAimSubsystem.turretZeroDirectionDeg = 0).
 *
 * How to use:
 *   1. Take the servo gear out of mesh with the turret gear. THE SERVO MUST BE FREE: this OpMode turns it up to one
 *      full turn and would drag the turret half a turn with it.
 *   2. Point the turret straight forward, cord untwisted.
 *   3. INIT. Nothing moves; the screen shows the servo's angle and the target.
 *   4. START. The servo turns to the target and stops (gp1 A repeats the move, gp1 B stops the servo).
 *   5. Mesh the gears without turning either one. The teeth only let it go on every 9 servo deg, so it can end up to
 *      2.25 turret deg off; "Off by" shows how far. If that matters, put the "servoDegAtZero now" value in the code.
 *   6. Stop. The saved turret home was cleared at START, so the next OpMode starts fresh from this position: leave the
 *      turret within a quarter turn of forward until then.
 *
 * It finds which way the servo's feedback counts by nudging the servo first, so it does not depend on the direction
 * flags, and it never moves across the feedback's 0 / 3.3 V seam, where the reading is unreliable.
 *
 * The last few degrees are done in short nudges with the servo stopped in between: the feedback is noisy and late
 * while the servo is powered (several degrees), so steering on the live reading makes it hunt back and forth around
 * the target (seen Nov 30). Stopped, the reading is steady to about 0.1 deg, so each nudge is judged from a stopped,
 * averaged reading.
 */
@Configurable
@Utility(name = "Turret Servo Clocking", description = "Turns the freed turret servo to its mechanical-zero angle for re-assembly")
public class TurretServoClocking extends OpMode {

    private static final String TAG = "TurretClocking";

    // Turret angle the turret is held at while the gear goes back on (0 = mechanical zero, straight forward).
    public static double clockTurretDeg = 0;
    public static double probePower = 0.15;       // nudge used to find the feedback direction
    public static double probeDeg = 8;            // ... until the servo has turned this far
    public static double probeTimeoutSec = 2.0;
    public static double kP = 0.004;              // power per servo degree of error
    public static double minPower = 0.09;         // just enough to turn the unloaded servo
    public static double maxPower = 0.30;
    public static double toleranceDeg = 1.0;      // servo degrees (half that at the turret)
    public static double fineBandDeg = 15;        // closer than this: nudge-and-measure instead of driving
    public static double measureSec = 0.35;       // servo stopped this long before a reading is trusted ...
    public static double averageSec = 0.15;       // ... averaged over the last part of it
    // Nudge length = part of the error / how fast the servo turns at minPower. The speed starts from this guess and
    // is re-measured from every nudge (Nov 30: the free servo did about 125 deg/s at 0.09, far more than first
    // assumed, and fixed-length nudges overshot by 20 deg each way).
    public static double nudgeDegPerSec = 125;
    public static double nudgeFraction = 0.6;     // aim each nudge at this much of the remaining error
    public static double pulseMaxSec = 0.15;
    public static double seekTimeoutSec = 40.0;   // whole move

    private enum State { WARMUP, PROBE, SEEK, MEASURE, PULSE, DONE, STOPPED, FAULT }

    private CRServo servo;
    private AnalogInput signal;
    private final ElapsedTime sinceInit = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime moveTimer = new ElapsedTime();
    private double sumDeg = 0;
    private int sumCount = 0;
    private double pulseSec = 0;
    private double speedDegPerSec = 0;        // measured servo speed during a nudge
    private double degBeforePulse = Double.NaN;
    private double actualPulseSec = 0;
    private double pulseDir = 0;
    private int pulses = 0;
    private final ElapsedTime logTimer = new ElapsedTime();

    private State state = State.WARMUP;
    private String fault = "";
    private double voltage = Double.NaN;
    private double servoDeg = Double.NaN;
    private double probeStartDeg;
    private int feedbackSign = 0;   // +1: positive power raises the feedback angle, -1: lowers it
    private double power = 0;
    private boolean homeCleared = false;

    @Override
    public void init() {
        org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem.fullLightOff(hardwareMap);   // nothing else here drives the light
        servo = hardwareMap.tryGet(CRServo.class, "pollenLauncherServo");
        signal = hardwareMap.tryGet(AnalogInput.class, "pollenLauncherServoVoltage");
        if (servo != null) servo.setPower(0);   // powers the servo port; the feedback reads 0 V until then
        sinceInit.reset();
    }

    /** Servo shaft angle 0..360 from the feedback voltage, same scaling as AxonTurretAngleSource. */
    private void read() {
        if (signal == null) return;
        voltage = signal.getVoltage();
        double span = AxonTurretAngleSource.maxVoltage - AxonTurretAngleSource.minVoltage;
        double frac = span > 0 ? (voltage - AxonTurretAngleSource.minVoltage) / span : 0;
        servoDeg = Math.max(0, Math.min(1, frac)) * 360.0;
    }

    private static double sign() { return AxonTurretAngleSource.reversed ? -1 : 1; }

    /** Servo angle (0..360) that belongs to clockTurretDeg under the calibration in the code. */
    private static double targetServoDeg() {
        double t = (AxonTurretAngleSource.servoDegAtZero + sign() * AxonTurretAngleSource.gearRatio * clockTurretDeg) % 360.0;
        return t < 0 ? t + 360.0 : t;
    }

    /** servoDegAtZero that would make the current reading mean clockTurretDeg. */
    private double impliedServoDegAtZero() {
        double z = (servoDeg - sign() * AxonTurretAngleSource.gearRatio * clockTurretDeg) % 360.0;
        return z < 0 ? z + 360.0 : z;
    }

    private boolean warmedUp() { return sinceInit.seconds() >= AxonTurretAngleSource.warmupSec; }

    private void setPower(double p) {
        power = p;
        if (servo != null) servo.setPower(p);
    }

    private void go(State s) {
        state = s;
        stateTimer.reset();
        if (s != State.MEASURE && s != State.PULSE) Log.i(TAG, "state " + s + (s == State.FAULT ? ": " + fault : ""));
    }

    private void startMeasure() {
        sumDeg = 0;
        sumCount = 0;
        go(State.MEASURE);
    }

    private void fail(String why) {
        fault = why;
        setPower(0);
        go(State.FAULT);
    }

    private void beginMove() {
        if (servo == null) { fail("servo pollenLauncherServo is not in the configuration"); return; }
        if (signal == null) { fail("feedback pollenLauncherServoVoltage is not in the configuration"); return; }
        if (Double.isNaN(AxonTurretAngleSource.servoDegAtZero)) { fail("AxonTurretAngleSource.servoDegAtZero is not set"); return; }
        moveTimer.reset();
        pulses = 0;
        speedDegPerSec = nudgeDegPerSec;
        degBeforePulse = Double.NaN;
        go(State.WARMUP);
    }

    @Override
    public void init_loop() {
        read();
        setPower(0);
        telemetry.addLine("TURRET SERVO CLOCKING");
        telemetry.addLine("The servo gear must be OUT OF MESH with the turret.");
        telemetry.addLine("Point the turret straight forward, cord untwisted, then press START.");
        showReadings();
        telemetry.addLine("Nothing moves until START.");
    }

    @Override
    public void start() {
        // The servo is about to turn freely, so every remembered turret home is wrong from here on: forget them all
        // (the two sources' carried-over homes and the saved-angle file), as Turret Home Reset does.
        FusedTurretAngleSource angle = new FusedTurretAngleSource(hardwareMap, "frontRightDriveMotor", "pollenLauncherServoVoltage");
        angle.getFine().clearHome();
        angle.getCoarse().clearHome();
        homeCleared = true;
        beginMove();
    }

    @Override
    public void loop() {
        read();
        if (gamepad1.bWasPressed()) { setPower(0); go(State.STOPPED); }
        if (gamepad1.aWasPressed() && (state == State.DONE || state == State.STOPPED || state == State.FAULT)) beginMove();
        boolean moving = state == State.SEEK || state == State.MEASURE || state == State.PULSE;
        if (moving && moveTimer.seconds() > seekTimeoutSec) fail("did not reach the target in time");

        switch (state) {
            case WARMUP:
                setPower(0);
                if (warmedUp()) {
                    if (feedbackSign != 0) go(State.SEEK);
                    else { probeStartDeg = servoDeg; go(State.PROBE); }
                }
                break;
            case PROBE: {
                // Nudge away from the nearer end of the range so the nudge itself cannot cross the seam.
                double dir = probeStartDeg < 180 ? 1 : -1;
                double moved = servoDeg - probeStartDeg;
                if (Math.abs(moved) >= probeDeg && Math.abs(moved) < 90) {
                    feedbackSign = (int) Math.signum(moved * dir);
                    setPower(0);
                    Log.i(TAG, "feedback " + (feedbackSign > 0 ? "rises" : "falls") + " with positive servo power");
                    go(State.SEEK);
                } else if (stateTimer.seconds() > probeTimeoutSec) {
                    fail("the servo feedback did not change (servo not turning, or feedback wire)");
                } else {
                    setPower(dir * probePower);
                }
                break;
            }
            case SEEK: {
                double error = targetServoDeg() - servoDeg;   // not wrapped: stay on this side of the seam
                if (Math.abs(error) <= fineBandDeg) {
                    setPower(0);
                    startMeasure();
                } else {
                    double p = Math.max(minPower, Math.min(maxPower, kP * Math.abs(error)));
                    setPower(feedbackSign * Math.signum(error) * p);
                }
                break;
            }
            case MEASURE: {
                setPower(0);
                double t = stateTimer.seconds();
                if (t >= measureSec - averageSec) { sumDeg += servoDeg; sumCount++; }
                if (t >= measureSec && sumCount > 0) {
                    double nowDeg = sumDeg / sumCount;
                    if (!Double.isNaN(degBeforePulse) && actualPulseSec > 0) {
                        double measured = Math.abs(nowDeg - degBeforePulse) / actualPulseSec;
                        speedDegPerSec = Math.max(20, Math.min(1000, 0.5 * speedDegPerSec + 0.5 * measured));
                    }
                    degBeforePulse = nowDeg;
                    double error = targetServoDeg() - nowDeg;
                    if (Math.abs(error) <= toleranceDeg) {
                        go(State.DONE);
                    } else if (Math.abs(error) > 2 * fineBandDeg) {
                        degBeforePulse = Double.NaN;
                        go(State.SEEK);   // knocked well away: drive back
                    } else {
                        pulseDir = feedbackSign * Math.signum(error);
                        pulseSec = Math.min(pulseMaxSec, nudgeFraction * Math.abs(error) / speedDegPerSec);
                        pulses++;
                        go(State.PULSE);
                    }
                }
                break;
            }
            case PULSE:
                // Always at least one loop of power; the real length is what the speed estimate is judged against.
                if (power != 0 && stateTimer.seconds() >= pulseSec) { actualPulseSec = stateTimer.seconds(); setPower(0); startMeasure(); }
                else setPower(pulseDir * minPower);
                break;
            default:   // DONE, STOPPED, FAULT: servo off
                setPower(0);
                break;
        }

        telemetry.addLine("TURRET SERVO CLOCKING");
        switch (state) {
            case WARMUP:  telemetry.addLine("Waiting for the servo feedback to settle..."); break;
            case PROBE:   telemetry.addLine("Finding the feedback direction..."); break;
            case SEEK:    telemetry.addLine("Turning the servo to the target..."); break;
            case MEASURE:
            case PULSE:   telemetry.addLine("Closing in (nudge " + pulses + ")..."); break;
            case DONE:    telemetry.addLine("AT THE CLOCK POSITION. Mesh the gears now without turning either one."); break;
            case STOPPED: telemetry.addLine("Stopped. gp1 A moves to the target again."); break;
            case FAULT:   telemetry.addLine("FAULT: " + fault); break;
        }
        showReadings();
        telemetry.addData("Servo power", "%.2f", power);
        telemetry.addLine(homeCleared ? "Saved turret home cleared." : "");
        telemetry.addLine("gp1 A: move to the target again | B: stop the servo");

        if (logTimer.seconds() >= 0.25) {
            logTimer.reset();
            Log.i(TAG, String.format("state=%s v=%.4f servoDeg=%.1f target=%.1f power=%.2f impliedZero=%.1f",
                    state, voltage, servoDeg, targetServoDeg(), power, impliedServoDegAtZero()));
        }
    }

    private void showReadings() {
        if (signal == null) { telemetry.addLine("Feedback pollenLauncherServoVoltage is NOT in the configuration"); return; }
        double target = targetServoDeg();
        telemetry.addData("Servo angle / target", "%.1f / %.1f deg", servoDeg, target);
        telemetry.addData("Feedback", "%.3f V%s", voltage, warmedUp() ? "" : "  (settling)");
        telemetry.addData("Off by", "%.1f servo deg = %.2f turret deg", servoDeg - target,
                (servoDeg - target) / AxonTurretAngleSource.gearRatio);
        telemetry.addData("servoDegAtZero now / in code", "%.1f / %.1f", impliedServoDegAtZero(), AxonTurretAngleSource.servoDegAtZero);
    }

    @Override
    public void stop() {
        if (servo != null) servo.setPower(0);
    }
}
