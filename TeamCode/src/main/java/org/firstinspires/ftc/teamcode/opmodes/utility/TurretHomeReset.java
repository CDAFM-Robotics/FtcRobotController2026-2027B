package org.firstinspires.ftc.teamcode.opmodes.utility;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.teamcode.devices.FusedTurretAngleSource;

/**
 * Forgets the turret's home, for when a program was started with the turret in the wrong orientation and the angle
 * is now half a turn off.
 *
 * The home is remembered in three places: the Through Bore source's static fields, the Axon source's static fields
 * (both carry it from one OpMode to the next) and /sdcard/FIRST/turret_angle.txt (carries it across a Robot Controller
 * app restart). Pressing START here clears all three (the file holds the last known angle). The next OpMode that uses the turret then does a fresh absolute
 * start from the Axon reading, which is only right if the turret is within a quarter turn of mechanical zero.
 *
 * How to use:
 *   1. INIT this OpMode. Nothing is cleared yet and the turret servo is not powered.
 *   2. Turn the turret by hand to mechanical zero (cord untwisted), or at least within a quarter turn of it.
 *   3. Press START: the home is cleared. Stop the OpMode.
 *   4. Start the TeleOp without moving the turret. It homes itself from that position.
 */
@Utility(name = "Turret Home Reset", description = "Forgets the turret's saved home after a start in the wrong orientation")
public class TurretHomeReset extends OpMode {

    private static final String HOME_FILE = "/sdcard/FIRST/turret_angle.txt";

    private FusedTurretAngleSource angle;
    private boolean fileExistedAtInit = false;
    private boolean cleared = false;

    @Override
    public void init() {
        org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem.fullLightOff(hardwareMap);   // nothing else here drives the light
        // Same names as Whole Bot Test / Competition TeleOp. Never updated here, so it cannot re-home on its own.
        angle = new FusedTurretAngleSource(hardwareMap, "frontRightDriveMotor", "pollenLauncherServoVoltage");
        fileExistedAtInit = new java.io.File(HOME_FILE).exists();
    }

    @Override
    public void init_loop() {
        telemetry.addLine("TURRET HOME RESET");
        telemetry.addLine("1. Turn the turret by hand to mechanical zero (cord untwisted).");
        telemetry.addLine("2. Press START to forget the saved home.");
        telemetry.addData("Saved home file", fileExistedAtInit ? "present" : "none");
        telemetry.addLine("Nothing has been cleared yet.");
    }

    @Override
    public void start() {
        angle.getFine().clearHome();     // Axon source's carried-over home
        angle.getCoarse().clearHome();   // Through Bore source's carried-over home, and deletes the file
        cleared = true;
    }

    @Override
    public void loop() {
        boolean fileGone = !new java.io.File(HOME_FILE).exists();
        telemetry.addLine(cleared && fileGone ? "Turret home CLEARED." : "Turret home NOT fully cleared - file still present.");
        telemetry.addLine("Stop this OpMode, then start the TeleOp without moving the turret.");
        telemetry.addLine("The turret must be within a quarter turn of mechanical zero when the TeleOp starts.");
    }
}
