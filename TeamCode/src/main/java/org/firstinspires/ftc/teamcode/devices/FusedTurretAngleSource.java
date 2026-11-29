package org.firstinspires.ftc.teamcode.devices;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Coarse/fine ("vernier") turret angle. The Through Bore encoder gives the coarse, unambiguous position - and so
 * which half-turn ("sector") the launcher is in - while the Axon servo's analog feedback gives the precise angle
 * within that sector. The Axon is absolute within one servo turn (= 360/gearRatio turret deg = one sector), so its
 * reading repeats every sector; the coarse encoder picks the sector and the Axon fills in the fine angle.
 *
 * The two cover each other's weaknesses: the Axon's absolute-within-sector reading corrects any drift in the
 * encoder's relative count every loop (as long as the drift stays under half a sector), and the encoder removes the
 * Axon's sector ambiguity. The Axon seam glitch does not leak in - {@link AxonTurretAngleSource#getFineTurretDeg}
 * holds the last trusted reading across the seam - and if the fine angle still lands too far from the coarse angle
 * this loop it is dropped in favour of coarse (see {@link #maxFineCoarseDiscrepancyDeg}).
 *
 * Calibration: both must be zeroed at the SAME physical home (Pollen at mechanical zero (cord untwisted)). {@link #setHome}
 * (Turret Calibration / gp2 X) homes the coarse encoder; {@link AxonTurretAngleSource#servoDegAtZero} anchors the
 * fine angle. Until servoDegAtZero is set, this falls back to coarse-only, which is a safe way to bring it up.
 */
@Configurable
public class FusedTurretAngleSource implements TurretAngleSource {

    // If the sector-snapped fine angle lands this far from the coarse encoder angle, distrust the fine this loop and
    // use coarse instead. Must exceed real fine-vs-coarse disagreement (backlash + coarse error) yet stay under half
    // a sector (90 deg at 2:1) so a genuine fine reading is never thrown away.
    public static double maxFineCoarseDiscrepancyDeg = 30;

    // Fixed offset added to the reported angle to put the sensor zero at the turret's true mechanical zero. Point the
    // turret at true zero (Pollen at mechanical zero (cord untwisted)) and tune this in Panels until the reported angle reads 0
    // (if it reads -30 there, set this to +30). Only needed when zero is NOT established by homing at true zero; if you
    // press setHomeHere() exactly at true zero instead, leave this at 0 (the two would otherwise stack).
    public static double zeroOffsetDeg = 0;   // set from Turret Fusion Test's "zeroOffsetDeg for 0 here" at true zero

    // How the two are combined (changed Nov 28 2026). The reported angle is the ENCODER angle plus a slowly learned
    // correction toward the Axon. The Axon reading used to be reported directly, but its analog feedback lags by tens
    // of milliseconds, so at speed it trailed the encoder by 10-30 deg, and the output hopped between the two every
    // loop as the gap crossed maxFineCoarseDiscrepancyDeg. The turret loop read those hops as 1000 deg/s of motion
    // and shook violently. The encoder is digital, immediate and 0.02 deg fine, so it carries all the motion; the
    // Axon only trims the absolute reference, and only while the turret is nearly still.
    public static double correctionStillDegPerLoop = 0.15;  // learn only while the encoder moves less than this per loop
    public static double correctionAlpha = 0.01;            // fraction of the remaining gap taken per loop

    private double correctionDeg = 0;
    private double lastCoarseDeg = Double.NaN;

    private final ThroughBoreTurretAngleSource coarse;
    private final AxonTurretAngleSource fine;
    private boolean restoreChecked = false;
    private boolean homeCheckFailed = false;

    public FusedTurretAngleSource(HardwareMap hardwareMap, String encoderMotorName, String axonSignalName) {
        coarse = new ThroughBoreTurretAngleSource(hardwareMap, encoderMotorName);
        fine = new AxonTurretAngleSource(hardwareMap, axonSignalName);
    }

    @Override
    public boolean isConnected() { return coarse.isConnected(); }

    @Override
    public void update() {
        coarse.update();
        fine.update();
        // A home read back from the file (app restart) is checked once against the Axon, which is absolute within a
        // half-turn. If the two disagree the saved home is KEPT and a warning is raised (isHomeCheckFailed): the file
        // is only used when the hub has not been power cycled, so the encoder count behind it is still valid, while
        // the Axon cannot tell which half-turn the turret is in. (Until Nov 28 a failed check fell back to the Axon
        // absolute start. After an install with the turret parked near -120 deg that picked the wrong half, and the
        // turret then ran 180 deg off and over-rotated its cord.)
        if (!restoreChecked && coarse.isRestoredFromFile()) {
            double f = fine.getFineTurretDeg();
            if (!Double.isNaN(f)) {
                restoreChecked = true;
                double sector = 360.0 / AxonTurretAngleSource.gearRatio;
                double diff = coarse.getAngleDeg() - f;
                diff -= sector * Math.round(diff / sector);
                if (Math.abs(diff) > maxFineCoarseDiscrepancyDeg) homeCheckFailed = true;
            }
        }
        // Mode A (no manual home): once servoDegAtZero is calibrated, the Axon absolute-starts on its own (homed()),
        // giving the turret angle directly - provided the turret powered up within startWindowCenterDeg +/- 90 (the
        // Axon repeats every 180 deg of turret at 2:1). Seed the relative coarse encoder from it, once, so the turret
        // is ready with no X press. A later setHome() (gp X) still overrides this with a precise home.
        if (!coarse.isHomed() && fine.isHomed()) {
            coarse.setHome(fine.getAngleDeg());
        }
        // Mode B (manual home): servoDegAtZero not calibrated - the Axon can't absolute-start, so you press X to home
        // the coarse encoder, and this anchors the fine zero to it.
        if (coarse.isHomed() && Double.isNaN(AxonTurretAngleSource.servoDegAtZero)) {
            fine.calibrateFineZero(coarse.getAngleDeg());
        }
        // Learn the encoder -> Axon correction, only while nearly still and only when the two roughly agree.
        if (coarse.isHomed()) {
            double c = coarse.getAngleDeg();
            double f = fine.getFineTurretDeg();
            boolean still = !Double.isNaN(lastCoarseDeg) && Math.abs(c - lastCoarseDeg) < correctionStillDegPerLoop;
            lastCoarseDeg = c;
            if (still && !Double.isNaN(f)) {
                double sector = 360.0 / AxonTurretAngleSource.gearRatio;
                double gap = f + sector * Math.round((c - f) / sector) - c;   // Axon (snapped to this sector) minus encoder
                if (Math.abs(gap) <= maxFineCoarseDiscrepancyDeg) correctionDeg += correctionAlpha * (gap - correctionDeg);
            }
        } else {
            lastCoarseDeg = Double.NaN;
            correctionDeg = 0;
        }
    }

    @Override
    public boolean isHomed() { return coarse.isHomed(); }

    @Override
    public double getAngleDeg() {
        return coarse.getAngleDeg() + correctionDeg + zeroOffsetDeg;   // encoder carries the motion; see correctionDeg
    }

    @Override
    public void setHome(double turretDeg) {
        homeCheckFailed = false;
        correctionDeg = 0;
        coarse.setHome(turretDeg);
        fine.calibrateFineZero(turretDeg);   // anchor the Axon fine angle to this home automatically (needs warm-up)
    }

    @Override
    public void clearHome() { coarse.clearHome(); }

    /** The saved home disagreed with the Axon at start-up. Check the turret; Turret Home Reset clears the home. */
    public boolean isHomeCheckFailed() { return homeCheckFailed; }

    @Override
    public boolean isHomeDoubtful() { return homeCheckFailed; }

    // --- Parts, for calibration / telemetry ---
    public ThroughBoreTurretAngleSource getCoarse() { return coarse; }
    public AxonTurretAngleSource getFine() { return fine; }
    public double getCoarseAngleDeg() { return coarse.getAngleDeg(); }
    public double getFineTurretDeg()  { return fine.getFineTurretDeg(); }
}
