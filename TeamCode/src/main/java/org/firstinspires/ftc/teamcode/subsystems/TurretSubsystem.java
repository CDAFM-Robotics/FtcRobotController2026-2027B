package org.firstinspires.ftc.teamcode.subsystems;

import android.annotation.SuppressLint;

import com.bylazar.configurables.annotations.Configurable;
import com.cdarobotics.cdalib.subsystems.Subsystem;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.controllers.TurretController;
import org.firstinspires.ftc.teamcode.devices.TurretAngleSource;

/**
 * Bot 1.5 Pollen turret: an Axon servo in CONTINUOUS mode turns the turret through a 40T -> 80T gear. The servo only
 * takes a power, so position comes from a {@link TurretAngleSource} and this class closes the loop.
 *
 * Angle convention: 0 = mechanical zero, the middle of the cord's travel, + = counterclockwise seen from above.
 * Angles are continuous (no wrap). The wires allow one full turn: minAngleDeg..maxAngleDeg = -180..180 around home,
 * so the two ends point the same way (the "seam", directly opposite mechanical zero).
 *
 * Aiming ({@link #setAimDeg}): of the angles that point the requested way (deg + k*360), take the one nearest the
 * current target, allowing up to aimHysteresisDeg past either limit, then clamp to the travel. Following a moving
 * target never jumps; when it crosses the seam the turret holds at the limit (aim off by up to aimHysteresisDeg)
 * until the target is aimHysteresisDeg past it, then UNWINDS the full turn back to the other side (isOnTarget() is
 * false meanwhile, which holds up firing). The hysteresis stops a target sitting on the seam from swinging it back
 * and forth.
 *
 * Home: the angle comes from the {@link TurretAngleSource}, which knows it at startup via an absolute start
 * (AxonTurretAngleSource.servoDegAtZero, with the turret in startWindowCenterDeg +/- 90) or a home carried over from
 * Autonomous. {@link #setHomeHere} calls the current spot home, for calibration.
 *
 * Once homed: a two-stage PID ({@link TurretController}) drives the servo - the PRIMARY gains while the error is
 * large, the SECONDARY gains inside secondarySwitchDeg - capped at maxPower; the servo is never driven further past
 * a travel limit. There is no kS term (it made the turret shake). Every Panels value below is live.
 */
@Configurable
public class TurretSubsystem extends Subsystem {

    // Closed loop: two-stage PID on the PREDICTED error (see TurretController). Power per degree (kP), per
    // degree-second (kI), per degree/second (kD). PRIMARY = predicted error larger than secondarySwitchDeg: get there
    // fast. SECONDARY = inside it: finish precisely. No kS: the capped integral pushes through the servo's dead zone.
    // Values from Turret PID Tuner, Nov 28 2026.
    public static double primaryKP = 0.006;
    public static double primaryKI = 0.5;
    public static double primaryKD = 0.0;
    public static double secondaryKP = 0.006;
    public static double secondaryKI = 0.5;
    public static double secondaryKD = 0.0;
    public static double secondarySwitchDeg = 15;  // secondary gains below this predicted error, primary again above 1.5x
    public static double integralMaxPower = 0.20;  // cap on the integral's share of the power
    public static double integralFloorPower = 0.085; // integral builds fast up to this (just under the servo's dead zone) ...
    public static double integralSlowRate = 0.15;    // ... then at this many power units per second until the turret moves
    public static double derivativeFilter = 0.3;  // 0 = none, toward 1 = heavier smoothing of the measured rates
    public static double leadSec = 0.10;           // look-ahead: the servo's reaction delay
    public static double coastBandDeg = 0.5;       // predicted error inside this: power off, roll in
    public static double settleRateDegPerSec = 15; // on target only once slower than this
    public static double maxPower = 0.8;
    public static double toleranceDeg = 0.75;    // inside this (and slow) the servo holds idleHoldPower and isOnTarget() is true
    public static double idleHoldPower = 0.001;  // tiny power held when on target; far too small to move the turret
    public static double unwindingDeg = 90;      // error above this is reported as UNWINDING
    public static double aimHysteresisDeg = 10;  // how far past the seam the target goes before the turret unwinds

    // Travel (turret degrees): one full turn of wire. Set from Turret Calibration, a little inside where the wires get
    // tight; the directions between the limit and the seam are then reached by holding at the limit (small aim error).
    public static double minAngleDeg = -180;
    public static double maxAngleDeg = 180;

    // Home reference
    public static double homeAngleDeg = 0;            // reference zero; setHomeHere() calls the current turret spot this
    public static double startWindowCenterDeg = 0;   // the turret must power up within +/- 90 of this (mechanical zero) for the Axon absolute start to pick the right half

    // Flip if positive power turns the turret clockwise (seen from above).
    // Nov 27: set true after auto-aim turned the wrong way (left when it should go right). The whole turret sense was
    // mirrored, so the two sensor signs were flipped with it (ThroughBoreTurretAngleSource.reversed and
    // AxonTurretAngleSource.reversed). All three must flip together: flipping the servo alone makes the loop run away.
    public static boolean servoReversed = true;

    public enum State { NOT_HOMED, READY, MANUAL }

    private final CRServo servo;
    private final TurretAngleSource angle;

    private State state = State.NOT_HOMED;
    private double targetDeg = 0;
    private double manualPower = 0;
    private double power = 0;

    private final TurretController controller = new TurretController(0);
    private long lastLoopNs = 0;
    private boolean settled = false;   // inside toleranceDeg; released again past 1.5 x toleranceDeg

    // Shake guard: if the closed loop reverses hard (past shakePower each way) shakeReversals times within
    // shakeWindowSec, something is wrong (bad gains, bad sensor). Cut the power for shakeCooldownSec instead of
    // shaking the launcher and its cord.
    public static double shakePower = 0.25;
    public static int shakeReversals = 4;
    public static double shakeWindowSec = 0.6;
    public static double shakeCooldownSec = 1.0;
    private final long[] reversalNs = new long[8];
    private int reversalCount = 0;
    private int lastHardSign = 0;
    private long shakeUntilNs = 0;
    private int shakeTrips = 0;

    /** Times the shake guard has cut the power since the OpMode started. */
    public int getShakeTrips() { return shakeTrips; }
    public boolean isShakeGuardActive() { return System.nanoTime() < shakeUntilNs; }

    /** Returns the power to use: p, or 0 while the guard is holding the loop off. */
    private double shakeGuard(double p) {
        long now = System.nanoTime();
        if (now < shakeUntilNs) return 0;
        int sign = p > shakePower ? 1 : (p < -shakePower ? -1 : 0);
        if (sign != 0) {
            if (lastHardSign != 0 && sign != lastHardSign) {
                reversalNs[reversalCount % reversalNs.length] = now;
                reversalCount++;
                int recent = 0;
                for (int i = 0; i < Math.min(reversalCount, reversalNs.length); i++) {
                    if ((now - reversalNs[i]) / 1e9 <= shakeWindowSec) recent++;
                }
                if (recent >= shakeReversals) {
                    shakeUntilNs = now + (long) (shakeCooldownSec * 1e9);
                    shakeTrips++;
                    reversalCount = 0;
                    lastHardSign = 0;
                    controller.reset();
                    return 0;
                }
            }
            lastHardSign = sign;
        }
        return p;
    }

    /**
     * @param servoName the Axon (configured as a Continuous Rotation Servo)
     * @param angle     where the turret angle comes from
     */
    public TurretSubsystem(HardwareMap hardwareMap, String servoName, TurretAngleSource angle) {
        servo = hardwareMap.get(CRServo.class, servoName);
        servo.setDirection(DcMotorSimple.Direction.REVERSE);
        this.angle = angle;
    }

    // ---- Commands ----

    /** Hold this exact turret angle (clamped to the travel). Ignored until homed. */
    public void setTargetDeg(double deg) {
        targetDeg = clamp(deg, minAngleDeg, maxAngleDeg);
        if (angle.isHomed() && (state == State.MANUAL || state == State.NOT_HOMED)) state = State.READY;
    }

    /**
     * Point the turret this way (any angle; deg and deg + k*360 are the same direction). Picks the equivalent angle
     * nearest the current target within the travel widened by aimHysteresisDeg, then clamps, so it holds at a limit
     * across the seam and unwinds only once the target is clearly past it (see class comment).
     */
    public void setAimDeg(double deg) {
        if (Double.isNaN(deg)) return;
        double lo = minAngleDeg - aimHysteresisDeg, hi = maxAngleDeg + aimHysteresisDeg;
        double best = Double.NaN;
        for (int k = -3; k <= 3; k++) {
            double c = deg + 360.0 * k;
            if (c < lo || c > hi) continue;
            if (Double.isNaN(best) || Math.abs(c - targetDeg) < Math.abs(best - targetDeg)) best = c;
        }
        // Travel well under 360 and the direction falls in the gap: get as close as the travel allows.
        if (Double.isNaN(best)) best = deg;
        setTargetDeg(best);   // clamps to minAngleDeg..maxAngleDeg
    }

    /** Open-loop power for calibration, + = counterclockwise. Still stops at the travel limits once homed. */
    public void setManualPower(double p) {
        manualPower = clamp(p, -1, 1);
        state = State.MANUAL;
    }

    /** For calibration: call the current spot homeAngleDeg. */
    public void setHomeHere() {
        angle.setHome(homeAngleDeg);
        targetDeg = clamp(homeAngleDeg, minAngleDeg, maxAngleDeg);
        if (state != State.MANUAL) state = State.READY;
    }

    // ---- Status ----

    public State getState() { return state; }
    public boolean isHomed() { return angle.isHomed(); }
    public double getAngleDeg() { return angle.isHomed() ? angle.getAngleDeg() : Double.NaN; }
    public double getTargetDeg() { return targetDeg; }
    public double getErrorDeg() { return targetDeg - getAngleDeg(); }
    public double getPower() { return power; }
    /** True while the secondary (precise) PID gains are in use. */
    public boolean isSecondaryStage() { return controller.isSecondary(); }

    /** Homed, holding a target, and within toleranceDeg of it. */
    public boolean isOnTarget() {
        return state == State.READY && angle.isHomed() && Math.abs(getErrorDeg()) <= toleranceDeg;
    }

    /** Swinging the long way round to the other equivalent angle. */
    public boolean isUnwinding() {
        return state == State.READY && angle.isHomed() && Math.abs(getErrorDeg()) > unwindingDeg;
    }

    // ---- Loop ----

    @Override
    public void init() {
        targetDeg = clamp(homeAngleDeg, minAngleDeg, maxAngleDeg);
        setServo(0);
    }

    // When true the turret is driven during INIT as well (after it has homed), so it is already on its target when
    // Start is pressed. Default false: the servo stays unpowered until Start, as before.
    private boolean moveInInit = false;

    /** true = follow the target during INIT too (once homed), instead of waiting for Start. The OpMode MUST then clear
     *  the hubs' bulk cache in its own init_loop(): ModularOpMode does not during INIT, and with a frozen encoder
     *  reading the turret never sees itself arrive and keeps turning, past its travel limits. */
    public void setMoveInInit(boolean moveInInit) { this.moveInInit = moveInInit; }

    @Override
    public void init_loop() {
        if (moveInInit) {
            update();   // servo stays at 0 until the angle source has homed
            return;
        }
        angle.update();
        setServo(0);
    }

    @Override
    public void start() { }

    @Override
    public void update() {
        angle.update();
        if (state == State.NOT_HOMED && angle.isHomed()) state = State.READY;   // absolute start / earlier OpMode

        double p = 0;
        switch (state) {
            case READY: {
                long now = System.nanoTime();
                double dt = lastLoopNs == 0 ? 0 : (now - lastLoopNs) / 1e9;
                lastLoopNs = now;
                double e = getErrorDeg();
                // Settle with hysteresis so the output does not chatter on the edge of the tolerance; only once slow,
                // so a turret passing through the target at speed is not let go.
                if (settled) { if (Math.abs(e) > 1.5 * toleranceDeg) settled = false; }
                else if (Math.abs(e) <= toleranceDeg && Math.abs(controller.getRate()) < settleRateDegPerSec) settled = true;
                controller.setGains(primaryKP, primaryKI, primaryKD, secondaryKP, secondaryKI, secondaryKD,
                        secondarySwitchDeg, integralMaxPower, derivativeFilter);
                controller.setPrediction(leadSec, coastBandDeg);
                controller.setIntegralShape(integralFloorPower, integralSlowRate);
                controller.setTarget(targetDeg);
                double out = controller.update(angle.getAngleDeg(), dt);   // always run: keeps the rate estimates fresh
                if (settled) {
                    controller.clearIntegral();
                    p = idleHoldPower;   // tiny holding power while settled keeps the Axon feedback fresh (bot 2 2025-26)
                } else {
                    p = shakeGuard(clamp(out, -maxPower, maxPower));
                }
                break;
            }
            case MANUAL:
                p = manualPower;
                controller.reset(); lastLoopNs = 0; settled = false;
                break;
            default:   // NOT_HOMED
                controller.reset(); lastLoopNs = 0; settled = false;
                break;
        }

        // Never drive further past a travel limit.
        if (angle.isHomed()) {
            double a = angle.getAngleDeg();
            if ((a >= maxAngleDeg && p > 0) || (a <= minAngleDeg && p < 0)) p = 0;
        }
        setServo(p);
    }

    @Override
    public void stop() {
        setServo(0);
        angle.persist();   // remember the angle across an app restart (code install)
    }

    private void setServo(double p) {
        power = p;
        if (servo != null) servo.setPower(servoReversed ? -p : p);
    }

    private static double clamp(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }

    @SuppressLint("DefaultLocale")
    public void addTelemetry(Telemetry telemetry) {
        if (servo == null) { telemetry.addLine("TURRET: servo not in configuration"); return; }
        if (!angle.isConnected()) { telemetry.addLine("TURRET: angle sensor not in configuration"); return; }
        String where;
        if (!angle.isHomed()) where = "not homed";
        else where = String.format("%.1f deg -> %.1f%s", angle.getAngleDeg(), targetDeg,
                isOnTarget() ? " ON TARGET" : (isUnwinding() ? " UNWINDING" : ""));
        telemetry.addData("Turret", "%s  [%s]", where, state);
        if (angle.isHomeDoubtful()) telemetry.addLine("TURRET MOVED WHILE THE APP WAS RESTARTING: it may be half a turn off. If so, run Turret Home Reset");
        if (shakeTrips > 0) telemetry.addData("Turret shake guard", "%d trip(s)%s", shakeTrips, isShakeGuardActive() ? "  HOLDING OFF" : "");
    }
}
