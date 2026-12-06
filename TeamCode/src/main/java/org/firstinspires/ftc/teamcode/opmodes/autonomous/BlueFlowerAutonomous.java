package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import static com.pedropathing.api.Paths.line;

import com.cdarobotics.cdalib.opmodes.ModularOpMode;
import com.cdarobotics.cdalib.tasks.FollowPathTask;
import com.cdarobotics.cdalib.tasks.SequentialTask;
import com.cdarobotics.cdalib.tasks.SleepTask;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.devices.FusedTurretAngleSource;
import org.firstinspires.ftc.teamcode.pedropathing.Constants;
import org.firstinspires.ftc.teamcode.pedropathing.Paths;
import org.firstinspires.ftc.teamcode.subsystems.AutoAimSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.FollowerPoseSource;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LauncherSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.tasks.Tasks;
import org.firstinspires.ftc.teamcode.util.PoseStorage;
import org.firstinspires.ftc.teamcode.util.PoseStorage.Alliance;

// Blue Flower (far) auto, 180-deg rotation of Red Flower: wait for a tip, shoot the preload, then park in the zone.
// No @Photon: PhotonCore swaps in motors without their configured type, reversing every goBILDA 5202 (drive included).
@Autonomous(name = "Blue Flower", group = "0Competition")
public class BlueFlowerAutonomous extends ModularOpMode {

    private Follower follower;
    private IntakeSubsystem intakeSubsystem;
    private TransferSubsystem transferSubsystem;
    private LauncherSubsystem launcherSubsystem;
    private Tasks tasks;
    private AutoAimSubsystem autoAimSubsystem;
    private TurretSubsystem turretSubsystem;

    @Override
    protected void preload() {
        follower = Constants.createFollower(hardwareMap);
        follower.setPose(Paths.POSE_SHOOT_BLUE_FAR);   // re-applied in start() after the Pinpoint IMU recalibration

        intakeSubsystem = new IntakeSubsystem(hardwareMap, telemetry, "intakeMotor", "leftExtenderServo", "rightExtenderServo", "wedgeServo");
        transferSubsystem = new TransferSubsystem(hardwareMap, "transferMotor", "pollenGateServo");
        launcherSubsystem = new LauncherSubsystem(hardwareMap, telemetry, "pollenLauncherMotor");

        // Auto-aim reads the Follower pose and feeds the launcher a distance-based velocity; +90 over the table because
        // shots were landing short.
        AutoAimSubsystem autoAim = new AutoAimSubsystem(new FollowerPoseSource(follower, Alliance.BLUE));
        final double launchVelocityBoost = 90;
        tasks = new Tasks(follower, intakeSubsystem, transferSubsystem, launcherSubsystem, bindingManager,
                () -> autoAim.getPollenBaseVelocity() + launchVelocityBoost);

        registerSubsystem(autoAim);
        registerSubsystem(intakeSubsystem);
        registerSubsystem(transferSubsystem);
        registerSubsystem(launcherSubsystem);
        // Turret: the same two subsystems, built and registered the same way as in Competition TeleOp, and driven by
        // the same updateTurret() below. The only difference is where the pose comes from (the Follower).
        autoAimSubsystem = new AutoAimSubsystem(new FollowerPoseSource(follower, Alliance.BLUE));
        registerSubsystem(autoAimSubsystem);
        turretSubsystem = new TurretSubsystem(hardwareMap, "pollenLauncherServo",
                new FusedTurretAngleSource(hardwareMap, "frontRightDriveMotor", "pollenLauncherServoVoltage"));
        registerSubsystem(turretSubsystem);
        tasks.setTurretOnTarget(turretSubsystem::isOnTarget);   // shots wait for the turret

        taskMaster.addTask(
            new SequentialTask(
                new SleepTask(12000),                           // wait ~12 s for a tip
                tasks.autoGetLaunchAllTask(),                   // shoot the four preloaded balls
                new FollowPathTask(follower, line(Paths.POSE_SHOOT_BLUE_FAR, Paths.POSE_PARK_BLUE_FAR)
                        .linear(Paths.POSE_SHOOT_BLUE_FAR, Paths.POSE_PARK_BLUE_FAR))
            )
        );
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
        follower.setPose(Paths.POSE_SHOOT_BLUE_FAR);
        super.start();
    }

    @Override
    public void loop() {
        updateTurret();
        super.loop();
        addTurretTelemetry();
        follower.update();
        PoseStorage.saveFromAutonomous(follower.pose(), Alliance.BLUE);   // TeleOp picks this up at INIT
    }
}
