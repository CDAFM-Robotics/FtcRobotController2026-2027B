package org.firstinspires.ftc.teamcode.subsystems;

import android.annotation.SuppressLint;

import com.bylazar.configurables.annotations.Configurable;
import com.cdarobotics.cdalib.subsystems.Subsystem;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;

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
    // Values from Turret PID Tuner, Dec 10 2026 (heavier flywheel, rubber band on the umbilical). Before that, from
    // Nov 28: kP 0.006 / 0.006, kI 0.5 / 0.5, integralMaxPower 0.20, integralSlowRate 0.15, and none of the Dec 10 terms.
    public static double primaryKP = 0.012;
    public static double primaryKI = 1.5;
    public static double primaryKD = 0.0;
    public static double secondaryKP = 0.008;
    public static double secondaryKI = 1.5;
    public static double secondaryKD = 0.0;
    public static double secondarySwitchDeg = 15;  // secondary gains below this predicted error, primary again above 1.5x
    public static double integralMaxPower = 0.25;  // cap on the integral's share of the power
    public static double integralFloorPower = 0.085; // integral builds fast up to this (just under the servo's dead zone) ...
    public static double integralReverseFloorPower = 0.045; // the floor when pushing back against the last move (that takes only about 0.07)
    public static double integralBandFloorPower = 0.015;    // the floor, both ways, where the rubber band is tight (see springBandZonePower)
    public static double servoDeadPower = 0.06;   // the servo ignores commands smaller than about 0.07; a push always starts at least this far out, counting the band balance power
    public static double integralSlowRate = 0.30;    // ... then at this many power units per second until the turret moves
    public static double derivativeFilter = 0.3;  // 0 = none, toward 1 = heavier smoothing of the measured rates
    public static double leadSec = 0.10;           // look-ahead: the servo's reaction delay
    public static double stopDecelDegPerSec2 = 2600; // how fast the turret sheds speed once the power is cut; adds v^2/(2*this) to the look-ahead. 0 = off
    public static double accelLeadSec = 0.08;         // while the turret is speeding up, plan with rate + this * acceleration. 0 = off
    public static double noReverseRateDegPerSec = 60; // faster than this, never power against the motion (cut instead). 0 = off
    // Following a moving aim (shoot-while-moving); see TurretController. While the target itself moves faster than
    // trackMinRateDegPerSec the loop drives the turret at the target's speed instead of stopping and re-starting.
    // 0 = never (the loop as it was before this was added).
    public static double trackMinRateDegPerSec = 10;
    // Measured Dec 10 with the tuner's sweep mode, flywheel on: a turret already turning keeps 40 deg/s at about 0.105
    // power and 80 deg/s at about 0.145, i.e. speed = 1000 x (power - 0.065). (Less than it takes to START it
    // moving, which is about 0.12.)
    public static double trackDeadPower = 0.065;
    public static double trackSpeedPerPower = 1000;
    // Aim this far ahead of the moving target. 0: with the speed fed forward there is no steady lag to make up, and a
    // lead of 0.12 s simply ran the turret that far ahead (10 deg at 80 deg/s).
    public static double trackLeadSec = 0;
    // Power per degree of error while tracking. 0.010 gave a typical error of 1.2-1.5 deg at 40 and 80 deg/s; 0.016
    // and 0.024 swung back and forth (the servo's delay), 0.005 trailed by about 2.7 deg.
    public static double trackKP = 0.010;
    public static double coastBandDeg = 0.5;       // predicted error inside this: power off, roll in
    public static double settleRateDegPerSec = 15; // on target only once slower than this
    public static double maxPower = 0.8;
    public static double toleranceDeg = 0.75;    // inside this (and slow) the servo holds idleHoldPower and isOnTarget() is true
    public static double idleHoldPower = 0.001;  // tiny power held when on target; far too small to move the turret
    public static double unwindingDeg = 90;      // error above this is reported as UNWINDING
    public static double aimHysteresisDeg = 30;  // how far past the seam, on either side, the target goes before the turret unwinds (Dec 11: was 10)

    // Rubber band on the wire umbilical (added Dec 10 2026). It pulls the harness toward the robot body and so pulls
    // the turret back toward its slack spot, harder the farther the turret is turned. springPowers[i] is the servo
    // power (+ = counterclockwise) that balances that pull at springAnglesDeg[i]; in between, a straight line; beyond
    // the ends, the end value. It is added to the closed loop's output (TurretController.setFeedforward), so the loop
    // itself works as if the band were not there. Measured with Turret PID Tuner, mode=breakaway: at each angle the
    // power is ramped up slowly each way until the turret moves, and the balance power is midway between the two.
    // springCompensation = false switches the whole thing off (the loop then runs exactly as before Dec 10).
    public static boolean springCompensation = true;
    // Dec 10 2026, band attach point re-secured, measured with the flywheel at 1460 ticks/s (mode=hold). Clockwise of
    // about -110 deg the band turns an unpowered turret back by itself (24 deg in 0.8 s from -150, 38 from -170). The
    // flywheel's vibration matters: with it off, anything from -0.08 to -0.10 holds there; with it on, -0.10 creeps the
    // turret clockwise at -115 to -130, so the values are the ones that hold with it on. From -100 to +180 the band
    // only shifts the starting power a little (mode=breakaway, flywheel off).
    // Counterclockwise end (added later on Dec 10): with the flywheel on, an unpowered turret creeps back clockwise
    // (1 deg/s at 140, 3 at 155, 6 at 170) and the smallest power the servo answers to, 0.07, pushes it forward
    // (5, 2.5 and 2 deg/s). The balance is in between, inside the servo's dead zone, so no steady power holds there
    // and the loop hunted across the target at 1-2 Hz. The values there are that in-between balance; they are
    // delivered by pulsing (see springPulsePower).
    // Third pass, Dec 10: Whole Bot Test hunted at -127.4 (a main shot spot). The table gave -0.079 there, which is
    // right on the edge of the servo's dead zone: the log shows the turret sliding back at 25 deg/s under that "hold",
    // the loop pulling it back, and the same again every half second. The dead zone ends somewhere between 0.078 and
    // 0.08, so no steady value under springPulsePower (now 0.085) is trusted: the values at -130 and -115 are the
    // averages that balance 0.085 pulses against the slide with no power (about 88 % and 45 % of the loops).
    public static double[] springAnglesDeg = {   -180,   -170,  -150,   -130,   -115, -100, 120,   140,   155,   170,   180 };
    public static double[] springPowers    = { -0.097, -0.095, -0.09, -0.075, -0.038,    0,   0, 0.007, 0.026, 0.048, 0.055 };
    // The servo does nothing for a command smaller than about 0.07-0.08. A balance power smaller than this value is
    // therefore sent as this power for a matching share of the loops and 0 for the rest (half of it = every second
    // loop), which averages out to the value asked for. 0 = send small values as they are (they then do nothing).
    public static double springPulsePower = 0.085;
    // Share of the balance power kept on the servo while settled on target (0 = none: the servo's gears hold the
    // turret against the band by themselves; 1 = all of it). 1: clockwise of about -110 deg the band turns an unpowered
    // turret back by itself (up to 68 deg/s at -160).
    public static double springHoldScale = 1;
    // Where the balance power is larger than this, the band is tight enough to turn the turret by itself. There the
    // turret starts to move within about 0.035 of the balance power either way (the band does the pushing one way,
    // and the servo is already past its dead zone the other way), so the integral's fast part stops at
    // integralBandFloorPower instead of the usual floors.
    public static double springBandZonePower = 0.05;

    /** Servo power (+ = counterclockwise) that balances the rubber band at this turret angle; 0 when switched off. */
    public static double springPowerAt(double angleDeg) {
        double[] a = springAnglesDeg, p = springPowers;
        if (!springCompensation || a == null || p == null || a.length == 0 || a.length != p.length) return 0;
        if (Double.isNaN(angleDeg)) return 0;
        if (angleDeg <= a[0]) return p[0];
        for (int i = 1; i < a.length; i++) {
            if (angleDeg <= a[i]) {
                double span = a[i] - a[i - 1];
                if (span <= 0) return p[i];
                return p[i - 1] + (p[i] - p[i - 1]) * (angleDeg - a[i - 1]) / span;
            }
        }
        return p[p.length - 1];
    }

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
    private double springPower = 0;    // the rubber-band balance power in this loop's output
    private double springPulseAcc = 0; // share of a pulse owed so far (see springPulsePower)

    /** A balance power inside the servo's dead zone, turned into full-size pulses with the same average. */
    private double pulsed(double ff) {
        double a = Math.abs(ff);
        if (springPulsePower <= 0 || a >= springPulsePower || a < 1e-4) { springPulseAcc = 0; return ff; }
        springPulseAcc += a / springPulsePower;
        if (springPulseAcc >= 1) { springPulseAcc -= 1; return Math.signum(ff) * springPulsePower; }
        return 0;
    }

    // One line per loop in the robot log (tag TurretLoop): target, angle, power, band power, settled, on target.
    // 0 = off. Added Dec 10 after a volley where the turret would not settle and nothing had recorded it.
    public static int logEveryNLoops = 0;   // Dec 11: log off for loop speed; put back to bring the log back (was 1)
    private long loopCount = 0;
    private final StringBuilder logLine = new StringBuilder(120);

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

    /**
     * Switch the servo's signal off or on. An Axon that has shut itself off after an overload (it then ignores every
     * command) comes back when its signal is dropped for about half a second and restored, the same as the intake
     * extenders (IntakeSubsystem.restartExtender). Returns false if this servo port cannot do it.
     */
    public boolean setServoSignal(boolean on) {
        if (!(servo instanceof PwmControl)) return false;
        if (on) ((PwmControl) servo).setPwmEnable(); else ((PwmControl) servo).setPwmDisable();
        return true;
    }

    // ---- Status ----

    public State getState() { return state; }
    public boolean isHomed() { return angle.isHomed(); }
    public double getAngleDeg() { return angle.isHomed() ? angle.getAngleDeg() : Double.NaN; }
    public double getTargetDeg() { return targetDeg; }
    public double getErrorDeg() { return targetDeg - getAngleDeg(); }
    public double getPower() { return power; }
    /** The rubber-band balance power included in getPower() this loop. */
    public double getSpringPower() { return springPower; }
    /** True while the secondary (precise) PID gains are in use. */
    /** True while the loop is following a moving target (see trackMinRateDegPerSec). */
    public boolean isTracking() { return controller.isTracking(); }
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
        springPower = 0;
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
                boolean bandTight = Math.abs(springPowerAt(angle.getAngleDeg())) > springBandZonePower;
                controller.setIntegralShape(bandTight ? integralBandFloorPower : integralFloorPower,
                        bandTight ? integralBandFloorPower : integralReverseFloorPower, integralSlowRate, servoDeadPower);
                controller.setBraking(stopDecelDegPerSec2, accelLeadSec, noReverseRateDegPerSec);
                controller.setTracking(trackMinRateDegPerSec, trackDeadPower, trackSpeedPerPower, trackLeadSec, trackKP);
                controller.setTarget(targetDeg);
                double ff = pulsed(springPowerAt(angle.getAngleDeg()));
                controller.setFeedforward(ff);
                double out = controller.update(angle.getAngleDeg(), dt);   // always run: keeps the rate estimates fresh
                if (controller.isTracking()) settled = false;   // a moving target is never "arrived at"
                if (settled) {
                    controller.clearIntegral();
                    springPower = springHoldScale * ff;
                    p = idleHoldPower + springPower;   // tiny holding power while settled keeps the Axon feedback fresh (bot 2 2025-26)
                } else {
                    // The shake guard judges the loop's own part; the balance power is steady and not its business.
                    double loopPart = shakeGuard(clamp(out - ff, -maxPower, maxPower));
                    springPower = ff;
                    p = clamp(loopPart + ff, -maxPower, maxPower);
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

        // Never drive further past a travel limit: there, at most the power that balances the rubber band (which by
        // itself does not move the turret), so the band does not pull it back off the limit.
        if (angle.isHomed()) {
            double a = angle.getAngleDeg();
            if (a >= maxAngleDeg && p > 0) p = Math.min(p, Math.max(0, springPower));
            if (a <= minAngleDeg && p < 0) p = Math.max(p, Math.min(0, springPower));
        }
        setServo(p);

        loopCount++;
        if (logEveryNLoops > 0 && loopCount % logEveryNLoops == 0 && angle.isHomed()) {
            StringBuilder sb = logLine;
            sb.setLength(0);
            sb.append("t_ms=").append(System.nanoTime() / 1_000_000L)
              .append(" state=").append(state)
              .append(" target=").append(Math.round(targetDeg * 100) / 100.0)
              .append(" angle=").append(Math.round(angle.getAngleDeg() * 100) / 100.0)
              .append(" power=").append(Math.round(power * 1000) / 1000.0)
              .append(" band=").append(Math.round(springPower * 1000) / 1000.0)
              .append(" settled=").append(settled ? 1 : 0)
              .append(" tracking=").append(controller.isTracking() ? 1 : 0)
              .append(" on_target=").append(isOnTarget() ? 1 : 0);
            android.util.Log.d("TurretLoop", sb.toString());
        }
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
