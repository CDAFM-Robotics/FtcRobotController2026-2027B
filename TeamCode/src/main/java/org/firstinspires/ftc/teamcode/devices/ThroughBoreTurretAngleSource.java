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

    // Home saved to a file so it survives a Robot Controller app restart (every code install restarts the app and
    // wipes the statics above). The hub keeps the encoder count as long as it stays powered, so the saved home stays
    // valid until the next power cycle; the file records the Android boot id and is ignored after a reboot. Without
    // this, a restart with the turret more than 90 deg from zero made the Axon absolute start pick the wrong
    // half-turn: the angle was 180 deg off and the travel limits no longer protected the cord (Nov 27).
    private static final String HOME_FILE = "/sdcard/FIRST/turret_home.txt";
    private static final String BOOT_ID_FILE = "/proc/sys/kernel/random/boot_id";

    private final DcMotorEx encoder;
    private boolean restoredFromFile = false;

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
                restoreHomeFromFile();
            }
        }
    }

    /** True when this OpMode's home was read back from the file (app restarted, hub still powered). */
    public boolean isRestoredFromFile() { return restoredFromFile; }

    private static String readBootId() {
        try (java.io.BufferedReader br = new java.io.BufferedReader(new java.io.FileReader(BOOT_ID_FILE))) {
            String id = br.readLine();
            return id == null ? "" : id.trim();
        } catch (java.io.IOException e) {
            return "";
        }
    }

    private void restoreHomeFromFile() {
        String bootId = readBootId();
        if (bootId.isEmpty()) return;
        try (java.io.BufferedReader br = new java.io.BufferedReader(new java.io.FileReader(HOME_FILE))) {
            String savedBootId = br.readLine();
            String countsLine = br.readLine();
            String degLine = br.readLine();
            if (savedBootId == null || countsLine == null || degLine == null) return;
            if (!bootId.equals(savedBootId.trim())) return;   // hub was power cycled: the count restarted from 0
            homeCounts = Double.parseDouble(countsLine.trim());
            homeTurretDeg = Double.parseDouble(degLine.trim());
            homed = true;
            carriedOver = true;
            restoredFromFile = true;
            storedHomed = true;
            storedHomeCounts = homeCounts;
            storedHomeTurretDeg = homeTurretDeg;
        } catch (java.io.IOException | NumberFormatException ignored) { }
    }

    private void saveHomeToFile() {
        String bootId = readBootId();
        if (bootId.isEmpty()) return;
        try (java.io.FileWriter fw = new java.io.FileWriter(HOME_FILE)) {
            fw.write(bootId + "\n" + homeCounts + "\n" + homeTurretDeg + "\n");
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
        restoredFromFile = false;
        saveHomeToFile();
    }

    @Override
    public void clearHome() {
        homed = false;
        carriedOver = false;
        storedHomed = false;
        restoredFromFile = false;
        new java.io.File(HOME_FILE).delete();
    }
}
