package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.cdarobotics.cdalib.opmodes.ModularOpMode;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.devices.FusedTurretAngleSource;
import org.firstinspires.ftc.teamcode.pedropathing.Constants;
import org.firstinspires.ftc.teamcode.pedropathing.Paths;
import org.firstinspires.ftc.teamcode.subsystems.AutoAimSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.FollowerPoseSource;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.util.PoseStorage.Alliance;

// Turret-only autonomous, for checking the aim: nothing drives, spins or shoots. Place the robot on the Red Garden
// start (36, 9, facing the red wall) with the turret straight forward. On Start the turret points at the red CELL and
// keeps following it if the robot is pushed around by hand. The pose comes from the Follower's Pinpoint, as in the real
// autos; no path is ever followed, so the wheels are never driven.
// The turret is built and driven the same way as in Competition TeleOp.
// No @Photon: PhotonCore swaps in motors without their configured type, reversing every goBILDA 5202 (drive included).
@Autonomous(name = "Turret Aim Only (Red Garden start)", group = "1Test")
public class TurretAimOnlyAutonomous extends ModularOpMode {

    private Follower follower;
    private AutoAimSubsystem autoAimSubsystem;
    private TurretSubsystem turretSubsystem;

    @Override
    protected void preload() {
        follower = Constants.createFollower(hardwareMap);
        follower.setPose(Paths.RedGardenPaths.START);   // re-applied in start() after the Pinpoint IMU recalibration

        autoAimSubsystem = new AutoAimSubsystem(new FollowerPoseSource(follower, Alliance.RED));
        registerSubsystem(autoAimSubsystem);
        turretSubsystem = new TurretSubsystem(hardwareMap, "pollenLauncherServo",
                new FusedTurretAngleSource(hardwareMap, "frontRightDriveMotor", "pollenLauncherServoVoltage"));
        registerSubsystem(turretSubsystem);
    }

    /** Turret commands for this loop, copied from Competition TeleOp (no gamepad trim / re-home). */
    private void updateTurret() {
        if (turretSubsystem.isHomed() && autoAimSubsystem.isAvailable()) {
            turretSubsystem.setAimDeg(autoAimSubsystem.getTurretTargetDeg());   // unwinds when it must
        } else if (turretSubsystem.isHomed()) {
            turretSubsystem.setTargetDeg(TurretSubsystem.homeAngleDeg);
        }
    }

    private void addTurretTelemetry() {
        telemetry.addData("Pose x / y / heading", "%.1f in / %.1f in / %.1f deg",
                follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
        autoAimSubsystem.addTelemetry(telemetry);
        turretSubsystem.addTelemetry(telemetry);
    }

    @Override
    public void init_loop() {
        super.init_loop();
        addTurretTelemetry();
        follower.update();
    }

    @Override
    public void start() {
        follower.setPose(Paths.RedGardenPaths.START);
        super.start();
    }

    @Override
    public void loop() {
        updateTurret();
        super.loop();
        addTurretTelemetry();
        follower.update();
    }
}
