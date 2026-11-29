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
    private double iSlowRate = 0.15;
    private double iMaxRateDegPerSec = 40;   // the integral only builds while the turret is slower than this

    private boolean hasPrev = false;
    private double prevCurrent = 0, prevTarget = 0;
    private double rate = 0;           // filtered d(angle)/dt, deg/s
    private double errorRate = 0;      // filtered d(error)/dt, deg/s
    private double integral = 0;       // power
    private double prevError = 0;
    private boolean secondary = false;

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

    /** @param floorPower integral builds fast up to this; @param slowRate power per second beyond it. */
    public TurretController setIntegralShape(double floorPower, double slowRate) {
        this.iFloorPower = floorPower;
        this.iSlowRate = slowRate;
        return this;
    }

    /** Forget the integral and the rate history (call while the loop is not driving the turret). */
    public void reset() {
        hasPrev = false;
        rate = 0;
        errorRate = 0;
        integral = 0;
        secondary = false;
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
            if (Math.abs(dTarget) > targetStepDeg) dTarget = 0;   // a jump is a new step, not target motion
            // A reading that implies an impossible speed is a sensor glitch, not motion: keep the previous rates.
            // (The look-ahead multiplies the rate, so one bad sample would otherwise swing the output hard.)
            if (Math.abs(dCurrent) <= maxPlausibleDegPerSec * dt) {
                rate = dFilter * rate + (1 - dFilter) * dCurrent / dt;
                errorRate = dFilter * errorRate + (1 - dFilter) * (dTarget - dCurrent) / dt;
            }
        } else {
            rate = 0;
            errorRate = 0;
        }
        prevCurrent = current;
        prevTarget = target;

        double predicted = error + leadSec * errorRate;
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
            if (building && Math.abs(integral) >= iFloorPower) {
                step = Math.signum(predicted) * Math.min(Math.abs(step), iSlowRate * dt);
            } else if (building && Math.abs(integral + step) > iFloorPower) {
                step = Math.signum(predicted) * (iFloorPower - Math.abs(integral));   // land on the floor, don't jump it
            }
            integral += step;
            integral = Math.max(-iMaxPower, Math.min(iMaxPower, integral));
        } else {
            integral = 0;
        }
        prevError = error;

        if (abs <= coastBandDeg) {      // on course to stop on target: no power, let it roll in
            integral = 0;
            return 0;
        }
        double out = kP * predicted + integral + kD * errorRate;
        // Never push AWAY from the target. When the look-ahead says the turret will overshoot, the right move is to
        // cut the power and let the servo brake itself (it stops within about 0.1 s unpowered), not to reverse:
        // with the servo's delay a reversing command arrives late and turns into a violent back-and-forth
        // (Nov 28: this is what shook the turret after a full-speed 240 deg swing).
        if (out * error < 0) {
            integral = 0;
            return 0;
        }
        return out;
    }
}
