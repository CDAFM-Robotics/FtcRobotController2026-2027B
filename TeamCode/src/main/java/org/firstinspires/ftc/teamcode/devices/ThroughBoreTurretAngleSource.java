package org.firstinspires.ftc.teamcode.devices;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Turret angle from a REV Through Bore Encoder read through a motor port's encoder input (the quadrature cable only;
 * the absolute PWM output is not used). The encoder is geared off the launcher gear base at the same 2:1 as the drive
 * servo, so it turns twice per turret turn - {@link #gearRatio} converts encoder revolutions to turret degrees.
 *
 * Quadrature counts come continuous and unbounded straight from the SDK, so unlike the Axon analog feedback there is
 * no voltage wrap, no seam glitch and no unwrap bookkeeping. The count is RELATIVE: at power-up it is 0 wherever the
 * turret happened to stop, so a home must come from an earlier OpMode (carried over while the Control Hub stays
 * powered - the SDK keeps the count) or from {@link #setHome} / Turret Calibration's "zero here". There is no absolute
 * start (the 2:1 gearing would make even the encoder's absolute output ambiguous every 180 deg of turret anyway).
 *
 * The encoder shares a drive motor's port (e.g. "frontRightDriveMotor"). That motor must stay in RUN_WITHOUT_ENCODER
 * so its velocity loop is never driven by these turret counts; this class sets that mode defensively in the
 * constructor. Switching run mode does not reset the count (only STOP_AND_RESET_ENCODER would).
 *
 * Accuracy: the encoder is geared off the launcher base rather than mounted on the turret axis, so it is not fully
 * backlash-free - but being digital it has none of the Axon's analog noise or seam glitch, and the 2:1 gearing gives
 * ~16384 counts per turret turn (about 0.022 deg).
 */
@Configurable
public class ThroughBoreTurretAngleSource implements TurretAngleSource {

    // REV Through Bore Encoder: 8192 counts per encoder revolution (quadrature, 4x of 2048 cycles).
    public static double countsPerRev = 8192.0;
    // Encoder revolutions per turret revolution (geared off the launcher base, same 2:1 as the servo).
    public static double gearRatio = 2.0;
    // Flip if the turret angle goes DOWN while the turret turns counterclockwise (seen from above).
    // Nov 27: true, flipped together with TurretSubsystem.servoReversed and AxonTurretAngleSource.reversed.
    public static boolean reversed = true;

    // Carried across OpModes while the hub stays powered (the SDK keeps the encoder count, so these stay valid).
    private static boolean storedHomed = false;
    private static double  storedHomeCounts = 0;
    private static double  storedHomeTurretDeg = 0;

    // Last known turret ANGLE, saved to a file so a Robot Controller app restart (every code install) does not lose
    // which half-turn the turret is in. The statics above are wiped by a restart, and so is the encoder count: the
    // hub starts counting from 0 again (seen Nov 29: a home saved as "count -294 = 0.4 deg" came back wrong after
    // every install, so the first version of this file, which saved the count, could not work). The angle itself is
    // still true after a restart as long as the turret has not been turned in between, so that is what is saved:
    // on every home, once a second while it changes, and when the OpMode stops. It is offered back as a HINT
    // (getSavedAngleHint): FusedTurretAngleSource takes the Axon's reading, which is exact but repeats every half
    // turn, and picks the half nearest the hint. The file records the Android boot id and is ignored after a power
    // cycle, when the turret may have been moved by hand; then the turret must start within 90 deg of zero.
    private static final String HOME_FILE = "/sdcard/FIRST/turret_angle.txt";
    private static final String BOOT_ID_FILE = "/proc/sys/kernel/random/boot_id";

    private final DcMotorEx encoder;
    private double savedAngleHint = Double.NaN;   // from the file, this OpMode's start-up only
    private double lastSavedAngle = Double.NaN;
    private long lastSaveNs = 0;
    public static double saveMinChangeDeg = 1.0;   // re-save when the angle has moved this much ...
    public static double saveMinPeriodSec = 1.0;   // ... but at most this often

    private int currentCounts = 0;
    private boolean homed = false;
    private double homeCounts = 0;
    private double homeTurretDeg = 0;
    private boolean carriedOver = false;
    private boolean initialized = false;

    public ThroughBoreTurretAngleSource(HardwareMap hardwareMap, String motorName) {
        encoder = hardwareMap.tryGet(DcMotorEx.class, motorName);
        // Keep the shared drive motor off its (now turret) encoder so its velocity loop is not driven by these counts.
        if (encoder != null) encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override
    public boolean isConnected() { return encoder != null; }

    /** Raw continuous encoder count this loop. For calibration. */
    public double getCounts() { return currentCounts; }

    /** True when the home came from an earlier OpMode rather than being set in this one. */
    public boolean isCarriedOver() { return carriedOver; }

    @Override
    public void update() {
        if (encoder == null) return;
        currentCounts = encoder.getCurrentPosition();
        if (!initialized) {
            initialized = true;
            if (storedHomed) {
                homeCounts = storedHomeCounts;
                homeTurretDeg = storedHomeTurretDeg;
                homed = true;
                carriedOver = true;
            } else {
                readSavedAngle();
            }
        }
        // Keep the saved angle fresh (cheap: only when it changed, at most once per saveMinPeriodSec).
        if (homed) {
            double a = getAngleDeg();
            long now = System.nanoTime();
            if ((Double.isNaN(lastSavedAngle) || Math.abs(a - lastSavedAngle) >= saveMinChangeDeg)
                    && (now - lastSaveNs) / 1e9 >= saveMinPeriodSec) {
                saveAngle(a);
            }
        }
    }

    /**
     * The turret angle saved before the last app restart, or NaN if there is none (first run, power cycle, home
     * cleared). Valid to within however far the turret was turned while the app was down; use it only to choose the
     * half-turn.
     */
    public double getSavedAngleHint() { return savedAngleHint; }

    /** Write the current angle to the file now (call when the OpMode stops). */
    public void persist() {
        if (homed) saveAngle(getAngleDeg());
    }

    private static String readBootId() {
        try (java.io.BufferedReader br = new java.io.BufferedReader(new java.io.FileReader(BOOT_ID_FILE))) {
            String id = br.readLine();
            return id == null ? "" : id.trim();
        } catch (java.io.IOException e) {
            return "";
        }
    }

    private void readSavedAngle() {
        String bootId = readBootId();
        if (bootId.isEmpty()) return;
        try (java.io.BufferedReader br = new java.io.BufferedReader(new java.io.FileReader(HOME_FILE))) {
            String savedBootId = br.readLine();
            String angleLine = br.readLine();
            if (savedBootId == null || angleLine == null) return;
            if (!bootId.equals(savedBootId.trim())) return;   // power cycled since: the turret may have been moved
            double angle = Double.parseDouble(angleLine.trim());
            if (Math.abs(angle) <= 400) savedAngleHint = angle;   // anything larger is not a turret angle
        } catch (java.io.IOException | NumberFormatException ignored) { }
    }

    private void saveAngle(double angleDeg) {
        lastSavedAngle = angleDeg;
        lastSaveNs = System.nanoTime();
        String bootId = readBootId();
        if (bootId.isEmpty()) return;
        try (java.io.FileWriter fw = new java.io.FileWriter(HOME_FILE)) {
            fw.write(bootId + "\n" + angleDeg + "\n");
        } catch (java.io.IOException ignored) { }
    }

    @Override
    public boolean isHomed() { return homed; }

    @Override
    public double getAngleDeg() {
        double sign = reversed ? -1 : 1;
        return homeTurretDeg + sign * (currentCounts - homeCounts) / countsPerRev * 360.0 / gearRatio;
    }

    @Override
    public void setHome(double turretDeg) {
        homeCounts = currentCounts;
        homeTurretDeg = turretDeg;
        homed = true;
        carriedOver = false;
        storedHomed = true;
        storedHomeCounts = homeCounts;
        storedHomeTurretDeg = homeTurretDeg;
        saveAngle(turretDeg);
    }

    @Override
    public void clearHome() {
        homed = false;
        carriedOver = false;
        storedHomed = false;
        savedAngleHint = Double.NaN;
        lastSavedAngle = Double.NaN;
        new java.io.File(HOME_FILE).delete();
    }
}
