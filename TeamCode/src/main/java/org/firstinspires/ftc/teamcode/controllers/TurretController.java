package org.firstinspires.ftc.teamcode.controllers;

import com.cdarobotics.cdalib.controllers.Controller;

/**
 * Two-stage PID for the turret, built on CDALib's {@link Controller}: a PRIMARY gain set while the error is large
 * (get there fast) and a SECONDARY set once it is inside switchDeg (finish precisely). No static-friction (kS) term.
 *
 * What the turret servo is like (measured Nov 28 2026 with Turret PID Tuner): it ignores powers below about 0.1,
 * reaches full speed (about 300 deg/s) by 0.4, and - the hard part - reacts about 0.1 s late and then takes
 * another 0.1 s to change speed. A plain PID tuned fast enough to be useful overshoots and oscillates on that delay.
 *
 * So everything here works on the PREDICTED error: where the error will be leadSec from now if the turret keeps
 * moving as it is (error + leadSec * error rate). That is the classic derivative term (kD = kP * leadSec) written
 * as a look-ahead, and it also decides when to cut the power and coast in, and when to drop the integral.
 *
 *  - P: on the predicted error.
 *  - I: on the predicted error, in two rates (fast up to iFloorPower, then iSlowRate per second - see update()),
 *    capped at iMaxPower of output, cleared when the real error changes sign (the target
 *    was crossed) and when the output is cut. It is what pushes through the servo's dead zone near the target;
 *    because it ramps instead of stepping, it does not chatter the way kS does. (It is not cleared on a sign change
 *    of the PREDICTED error: gear backlash makes the reading hop about 0.7 deg when the servo takes up the slack,
 *    and that hop alone flips the prediction.)
 *  - D: extra damping on top of the look-ahead, on the measured rate. Usually 0.
 *  - Coast: when the predicted error is inside coastBandDeg the output is 0, so the turret rolls to a stop on target.
 *  - Never reverses against the real error: braking is done by cutting the power, not by pushing back.
 *
 * The error rate comes from the measured angle and the target, low-pass filtered. A target jump of more than
 * targetStepDeg in one loop is treated as a new step, not as target motion, so it does not kick the output.
 * Stage switch has hysteresis: secondary below switchDeg, back to primary above 1.5 x switchDeg.
 * Gains are plain fields set through the setters every loop, so Panels edits are live.
 *
 * Stopping distance (Dec 10 2026, after the flywheel got heavier): once the power is cut the turret does not stop in
 * leadSec; it also needs v^2 / (2 * stopDecel) to shed its speed (measured: 11 deg from 125 deg/s, about 34 from 300,
 * about 45 from 340, which fits a 0.07 s delay plus 3300 deg/s^2). With stopDecel set, that distance is added to the
 * look-ahead, so the power is cut early enough from any speed. 0 = off (look-ahead by leadSec alone, as before).
 *
 * Still speeding up (Dec 10 2026): the servo takes about 0.13 s to pick up speed, so when the power is cut during a
 * hard acceleration the turret goes on gaining speed for a moment and coasts much farther than its speed at the cut
 * suggests (a 90 deg step from rest overshot by 15 deg). While the turret is speeding up, the look-ahead therefore
 * uses the speed it is heading for: rate + accelLeadSec * acceleration. 0 = off.
 *
 * Two integral floors (Dec 10 2026): the power that starts the turret moving depends on which way it last moved.
 * To carry on the same way takes about 0.12; to turn back takes only about 0.07, because the wire harness is still
 * sprung against the last move. With one floor at 0.085 every correction back after a small overshoot started above
 * that 0.07 and threw the turret 4-5 deg the other way. So the fast part of the integral stops at floorPower when
 * pushing the way the turret last moved, and at reverseFloorPower when pushing back.
 *
 * Servo dead zone and the feedforward: the servo does nothing at all for a command smaller than about 0.07 either
 * way. Where the feedforward is large (the band zone, about -0.10) a push the other way first has to carry the total
 * command across to the far edge of that dead zone, or the servo just switches off and the turret sits there. So
 * the floor for a push is never less than what puts the total command at servoDeadPower in the push direction.
 *
 * Tracking a moving target (Dec 10 2026, for shoot-while-moving): everything above is built to ARRIVE at a target
 * that stands still. Chasing an aim that sweeps at 30-90 deg/s (a robot driving past the CELL) it cut the power,
 * coasted and pushed again, and trailed by the servo's delay: 5-15 deg behind, never on target. So while the target
 * itself is moving faster than trackMinRate the output is instead
 *     the power that turns the turret at the target's own speed (trackDeadPower + speed / trackSpeedPerPower)
 *   + trackKP x (the predicted error + target speed x trackLeadSec)
 * with no integral, no coast band and no cut. (trackLeadSec is 0: with the speed fed forward the turret keeps
 * pace without a steady lag, and a lead just ran it that far ahead of the target.) Measured with the flywheel on:
 * typical error 1.2-1.5 deg at 40 and 80 deg/s, against 3 and 12.7 deg before. The output is never allowed to turn against the target's direction (it drops to the feedforward
 * alone). When the target stops, the rules above take over again and settle it.
 *
 * No power against fast motion (Dec 10 2026): while the turret is turning faster than noReverseRate, an output that
 * opposes the motion is replaced by a power cut. The rule above only covers the approach; after the turret had
 * crossed the target at speed, P on the predicted error commanded a hard reverse (-0.33 at 230 deg/s). A reversal
 * like that (+0.3 to -0.3 at 245 deg/s, in an open-loop test) made the Axon shut itself off until a power cycle.
 *
 * Feedforward (Dec 10 2026): {@link #setFeedforward} gives a power that is ADDED to whatever the rules above produce,
 * including the cases where they produce 0 (coast, cut instead of reversing). It is the power that balances a steady
 * outside force at the current angle (the rubber band on the wire umbilical), so "no power" then means "no net
 * force" and the rest of the controller behaves as it did without the band. It is 0 unless set.
 */
public class TurretController extends Controller {

    private double pKP, pKI, pKD;      // primary
    private double sKP, sKI, sKD;      // secondary
    private double switchDeg = 10;
    private double iMaxPower = 0.1;
    private double dFilter = 0.3;      // 0 = no filtering, toward 1 = heavier
    private double leadSec = 0.11;
    private double coastBandDeg = 0.5;
    private double targetStepDeg = 4;
    private double maxPlausibleDegPerSec = 700;   // the turret tops out near 350 deg/s
    private double iFloorPower = 0.085;
    private double iReverseFloorPower = 0.085;   // floor when pushing against the last move; see the class comment
    private double servoDeadPower = 0;           // total command the fast part always reaches, in the push direction; 0 = not used
    private double trackMinRate = 0;             // deg/s the target must move to switch to tracking; 0 = never track
    private double trackDeadPower = 0.065, trackSpeedPerPower = 1000, trackLeadSec = 0, trackKP = 0.010;
    private double targetRate = 0;               // filtered d(target)/dt, deg/s
    private boolean tracking = false;
    private int lastMoveDir = 0;                 // +1 / -1: the way the turret last really moved
    private double iSlowRate = 0.15;
    private double iMaxRateDegPerSec = 40;   // the integral only builds while the turret is slower than this
    private double stopDecel = 0;            // deg/s^2 the turret sheds speed at once the power is cut; 0 = not used
    private double accelLeadSec = 0;         // s; while speeding up, look ahead with rate + this * acceleration; 0 = not used
    private double errorAccel = 0;           // filtered d(errorRate)/dt, deg/s^2
    private double noReverseRate = 0;        // deg/s; faster than this, never power against the motion; 0 = not used

    private boolean hasPrev = false;
    private double prevCurrent = 0, prevTarget = 0;
    private double rate = 0;           // filtered d(angle)/dt, deg/s
    private double errorRate = 0;      // filtered d(error)/dt, deg/s
    private double integral = 0;       // power
    private double prevError = 0;
    private boolean secondary = false;
    private double feedforward = 0;    // power, added to every output

    public TurretController(double target) {
        super(target);
    }

    public TurretController setGains(double pKP, double pKI, double pKD, double sKP, double sKI, double sKD,
                                     double switchDeg, double iMaxPower, double dFilter) {
        this.pKP = pKP; this.pKI = pKI; this.pKD = pKD;
        this.sKP = sKP; this.sKI = sKI; this.sKD = sKD;
        this.switchDeg = switchDeg;
        this.iMaxPower = iMaxPower;
        this.dFilter = Math.max(0, Math.min(0.95, dFilter));
        return this;
    }

    public TurretController setPrediction(double leadSec, double coastBandDeg) {
        this.leadSec = leadSec;
        this.coastBandDeg = coastBandDeg;
        return this;
    }

    /** @param stopDecel deg/s^2 (0 = off); @param accelLeadSec s (0 = off); @param noReverseRate deg/s (0 = off). See the class comment. */
    public TurretController setBraking(double stopDecel, double accelLeadSec, double noReverseRate) {
        this.stopDecel = stopDecel;
        this.accelLeadSec = accelLeadSec;
        this.noReverseRate = noReverseRate;
        return this;
    }

    /**
     * Tracking of a moving target; see the class comment.
     * @param minRate deg/s of target motion that switches tracking on (off again below half of it); 0 = never
     * @param deadPower power at which the turret just starts to turn; @param speedPerPower deg/s gained per unit of power above that
     * @param leadSec how far ahead of the target to aim, s; @param kP power per degree of error while tracking
     */
    public TurretController setTracking(double minRate, double deadPower, double speedPerPower, double leadSec, double kP) {
        this.trackMinRate = minRate;
        this.trackDeadPower = deadPower;
        this.trackSpeedPerPower = Math.max(1, speedPerPower);
        this.trackLeadSec = leadSec;
        this.trackKP = kP;
        return this;
    }

    /** True while the output is following a moving target rather than arriving at a still one. */
    public boolean isTracking() { return tracking; }
    /** Filtered speed of the target itself, deg/s. */
    public double getTargetRate() { return targetRate; }

    /** @param floorPower integral builds fast up to this when pushing the way the turret last moved;
     *  @param reverseFloorPower the same when pushing back the other way; @param slowRate power per second beyond it. */
    public TurretController setIntegralShape(double floorPower, double reverseFloorPower, double slowRate, double servoDeadPower) {
        this.servoDeadPower = servoDeadPower;
        this.iFloorPower = floorPower;
        this.iReverseFloorPower = reverseFloorPower;
        this.iSlowRate = slowRate;
        return this;
    }

    /** Power added to every output this loop (balances a steady outside force at the current angle). */
    public TurretController setFeedforward(double power) {
        this.feedforward = power;
        return this;
    }

    /** Forget the integral and the rate history (call while the loop is not driving the turret). */
    public void reset() {
        hasPrev = false;
        rate = 0;
        errorRate = 0;
        errorAccel = 0;
        integral = 0;
        secondary = false;
        targetRate = 0;
        tracking = false;
    }

    /** Drop the integral only (the turret has settled; keep tracking the rates). */
    public void clearIntegral() { integral = 0; }

    /** True while the secondary (precise) gain set is in use. */
    public boolean isSecondary() { return secondary; }

    public double getIntegral() { return integral; }
    /** Filtered turret speed, deg/s. */
    public double getRate() { return rate; }

    @Override
    public double update(double current, double dt) {
        double error = target - current;

        if (hasPrev && dt > 1e-4) {
            double dCurrent = current - prevCurrent;
            double dTarget = target - prevTarget;
            if (Math.abs(dTarget) > targetStepDeg) { dTarget = 0; targetRate = 0; }   // a jump is a new step, not target motion
            targetRate = 0.6 * targetRate + 0.4 * dTarget / dt;
            // A reading that implies an impossible speed is a sensor glitch, not motion: keep the previous rates.
            // (The look-ahead multiplies the rate, so one bad sample would otherwise swing the output hard.)
            if (Math.abs(dCurrent) <= maxPlausibleDegPerSec * dt) {
                double before = errorRate;
                rate = dFilter * rate + (1 - dFilter) * dCurrent / dt;
                errorRate = dFilter * errorRate + (1 - dFilter) * (dTarget - dCurrent) / dt;
                errorAccel = 0.5 * errorAccel + 0.5 * (errorRate - before) / dt;
            }
        } else {
            rate = 0;
            errorRate = 0;
            errorAccel = 0;
            targetRate = 0;
        }
        if (trackMinRate <= 0) tracking = false;
        else if (tracking) { if (Math.abs(targetRate) < 0.5 * trackMinRate) tracking = false; }
        else if (Math.abs(targetRate) >= trackMinRate) tracking = true;
        prevCurrent = current;
        prevTarget = target;
        if (Math.abs(rate) > 8) lastMoveDir = rate > 0 ? 1 : -1;   // 8 deg/s: clear of sensor noise and backlash hops

        // The closing speed to plan with: the measured one, or while it is still growing, the one it is heading for.
        double closing = errorRate;
        if (accelLeadSec > 0 && errorAccel * errorRate > 0) closing += accelLeadSec * errorAccel;
        double predicted = error + leadSec * closing;
        if (stopDecel > 0) predicted += closing * Math.abs(closing) / (2 * stopDecel);

        if (tracking) {
            // Follow the moving target: its own speed as feedforward, plus a gentle pull on the error, aimed a
            // little ahead. errorRate is near 0 once the turret is keeping pace, so this "predicted" is error + damping.
            double dir = Math.signum(targetRate);
            double pace = dir * (trackDeadPower + Math.abs(targetRate) / trackSpeedPerPower);
            double out = pace + trackKP * (error + leadSec * errorRate + targetRate * trackLeadSec);
            if (out * dir < 0) out = 0;   // ahead of the target: wait for it, never turn back against it
            integral = 0;
            prevError = error;
            hasPrev = true;
            secondary = false;
            return out + feedforward;
        }
        if (!hasPrev) prevError = error;
        hasPrev = true;

        double abs = Math.abs(predicted);
        if (secondary) { if (abs > 1.5 * switchDeg) secondary = false; }
        else           { if (abs <= switchDeg) secondary = true; }

        double kP = secondary ? sKP : pKP;
        double kI = secondary ? sKI : pKI;
        double kD = secondary ? sKD : pKD;

        // Integral, kept directly in power units. Two rates: up to iFloorPower (just under the servo's dead zone) it
        // builds at kI * predicted error, which takes a few loops; past the floor it creeps up at iSlowRate per
        // second until the turret actually starts to move. The servo answers about 0.1 s late, so a fast ramp
        // through the dead zone arrives at well over the minimum power and throws the turret past the target.
        if (kI > 0 && dt > 1e-4 && Math.abs(rate) > iMaxRateDegPerSec) {
            // Travelling: the integral is only for getting a stalled or crawling turret moving. Building it during
            // a long swing made the turret arrive with extra power and overshoot by 5-7 deg.
            integral = 0;
        } else if (kI > 0 && dt > 1e-4) {
            if (error * prevError < 0) integral = 0;   // crossed the target: drop the built-up push
            double step = kI * predicted * dt;
            boolean building = integral * predicted >= 0;                    // growing, not unwinding
            double floor = (lastMoveDir != 0 && predicted * lastMoveDir < 0) ? iReverseFloorPower : iFloorPower;
            if (servoDeadPower > 0) floor = Math.max(floor, servoDeadPower - Math.signum(predicted) * feedforward);
            floor = Math.min(floor, iMaxPower);
            if (building && Math.abs(integral) >= floor) {
                step = Math.signum(predicted) * Math.min(Math.abs(step), iSlowRate * dt);
            } else if (building && Math.abs(integral + step) > floor) {
                step = Math.signum(predicted) * (floor - Math.abs(integral));   // land on the floor, don't jump it
            }
            integral += step;
            integral = Math.max(-iMaxPower, Math.min(iMaxPower, integral));
        } else {
            integral = 0;
        }
        prevError = error;

        if (abs <= coastBandDeg) {      // on course to stop on target: no power, let it roll in
            integral = 0;
            return feedforward;
        }
        double out = kP * predicted + integral + kD * errorRate;
        // Never push AWAY from the target. When the look-ahead says the turret will overshoot, the right move is to
        // cut the power and let the servo brake itself (it stops within about 0.1 s unpowered), not to reverse:
        // with the servo's delay a reversing command arrives late and turns into a violent back-and-forth
        // (Nov 28: this is what shook the turret after a full-speed 240 deg swing).
        if (out * error < 0) {
            integral = 0;
            return feedforward;
        }
        // Nor against the motion while it is fast (see the class comment): cut and let it slow down first.
        if (noReverseRate > 0 && out * rate < 0 && Math.abs(rate) > noReverseRate) {
            integral = 0;
            return feedforward;
        }
        return out + feedforward;
    }
}
