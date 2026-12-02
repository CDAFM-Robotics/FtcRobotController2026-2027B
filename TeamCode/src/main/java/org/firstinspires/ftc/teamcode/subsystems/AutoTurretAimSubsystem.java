package org.firstinspires.ftc.teamcode.subsystems;

import com.cdarobotics.cdalib.subsystems.Subsystem;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.devices.FusedTurretAngleSource;

/**
 * Autonomous turret aim: keeps the Pollen turret pointed at our CELL for the whole run, the same way Competition TeleOp
 * does (no trim, no no-aim zone: it follows the CELL on the robot's half of the field everywhere).
 *
 * The turret does not move during INIT; it starts following on Start, once it is homed (the Axon feedback needs ~2.5 s
 * after INIT, and the turret must have powered up within +/-90 deg of mechanical zero). Until it is homed it stays off.
 *
 * Uses the same hardware names as Competition TeleOp. Register it after the follower has its start pose.
 */
public class AutoTurretAimSubsystem extends Subsystem {

    // Dec 1: after a power cycle the turret ended up facing straight back (-180) in Red Garden while it believed it was
    // at -109. Every run now records what the turret believed to this file (about 10 rows a second, INIT included) and
    // shows the same on the Driver Station, so a wrong home can be told from a wrong pose.
    private static final String DEBUG_FILE = "/sdcard/FIRST/auto_turret_debug.csv";

    private final AutoAimSubsystem autoAim;
    private final TurretSubsystem turret;
    private final FusedTurretAngleSource angle;
    private final PoseSource pose;
    private final Telemetry telemetry;
    private final ElapsedTime clock = new ElapsedTime();
    private java.io.PrintWriter debug;
    private int loops = 0;

    /** @param pose the autonomous pose and alliance (a FollowerPoseSource) */
    public AutoTurretAimSubsystem(HardwareMap hardwareMap, Telemetry telemetry, PoseSource pose) {
        this.pose = pose;
        this.telemetry = telemetry;
        autoAim = new AutoAimSubsystem(pose);
        angle = new FusedTurretAngleSource(hardwareMap, "frontRightDriveMotor", "pollenLauncherServoVoltage");
        turret = new TurretSubsystem(hardwareMap, "pollenLauncherServo", angle);
    }

    private void record(String phase) {
        addTelemetry(telemetry);
        if (debug == null || loops++ % 5 != 0) return;
        debug.printf("%.2f,%s,%b,%b,%.1f,%.1f,%.1f,%.1f,%.1f,%.3f,%.1f,%.1f,%.1f%n",
                clock.seconds(), phase, turret.isHomed(), angle.getCoarse().isCarriedOver(),
                turret.getAngleDeg(), turret.getTargetDeg(), autoAim.getTurretTargetDeg(),
                angle.getCoarseAngleDeg(), angle.getFineTurretDeg(), turret.getPower(),
                pose.getX(), pose.getY(), Math.toDegrees(pose.getHeading()));
        debug.flush();
    }

    /** Homed, aiming and settled on the CELL. */
    public boolean isOnTarget() { return turret.isHomed() && autoAim.isAvailable() && turret.isOnTarget(); }

    @Override
    public void init() {
        turret.init();
        try {
            debug = new java.io.PrintWriter(new java.io.FileWriter(DEBUG_FILE));
            debug.println("t,phase,homed,homeCarriedOver,turretDeg,targetDeg,aimDeg,encoderDeg,axonDeg,power,x,y,headingDeg");
        } catch (java.io.IOException e) {
            debug = null;
        }
    }

    @Override
    public void init_loop() {
        turret.init_loop();   // reads the angle, servo off
        record("INIT");
    }

    @Override
    public void start() { turret.start(); }

    @Override
    public void update() {
        if (turret.isHomed() && autoAim.isAvailable()) {
            turret.setAimDeg(autoAim.getTurretTargetDeg());   // unwinds across the seam when it must
        }
        turret.update();
        record("RUN");
    }

    @Override
    public void stop() {
        turret.stop();
        if (debug != null) debug.close();
    }

    public void addTelemetry(Telemetry telemetry) {
        autoAim.addTelemetry(telemetry);
        turret.addTelemetry(telemetry);
    }
}
