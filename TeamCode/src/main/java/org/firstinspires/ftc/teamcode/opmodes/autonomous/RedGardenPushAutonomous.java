package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import static com.pedropathing.api.Paths.curve;

import com.cdarobotics.cdalib.opmodes.ModularOpMode;
import com.cdarobotics.cdalib.tasks.FollowPathTask;
import com.cdarobotics.cdalib.tasks.SequentialTask;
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

// Red Garden push auto: identical to Red Garden (shoot the preload from the Garden shoot pose), but the final trajectory
// drives up the left column and shoves the adjacent robot into the loading zone instead of parking.
// No @Photon: PhotonCore swaps in motors without their configured type, reversing every goBILDA 5202 (drive included).
@Autonomous(name = "Red Garden Push", group = "0Competition")
public class RedGardenPushAutonomous extends ModularOpMode {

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
        follower.setPose(Paths.POSE_SHOOT_RED_GARDEN);   // re-applied in start() after the Pinpoint IMU recalibration

        intakeSubsystem = new IntakeSubsystem(hardwareMap, telemetry, "intakeMotor", "leftExtenderServo", "rightExtenderServo", "wedgeServo");
        transferSubsystem = new TransferSubsystem(hardwareMap, "transferMotor", "pollenGateServo");
        launcherSubsystem = new LauncherSubsystem(hardwareMap, telemetry, "pollenLauncherMotor");

        // Auto-aim reads the Follower pose and feeds the launcher a distance-based velocity; +90 over the table because
        // shots were landing short.
        AutoAimSubsystem autoAim = new AutoAimSubsystem(new FollowerPoseSource(follower, Alliance.RED));
        final double launchVelocityBoost = 90;
        tasks = new Tasks(follower, intakeSubsystem, transferSubsystem, launcherSubsystem, bindingManager,
                () -> autoAim.getPollenBaseVelocity() + launchVelocityBoost);

        registerSubsystem(autoAim);
        registerSubsystem(intakeSubsystem);
        registerSubsystem(transferSubsystem);
        registerSubsystem(launcherSubsystem);
        // Turret: the same two subsystems, built and registered the same way as in Competition TeleOp, and driven by
        // the same updateTurret() below. The only difference is where the pose comes from (the Follower).
        autoAimSubsystem = new AutoAimSubsystem(new FollowerPoseSource(follower, Alliance.RED));
        registerSubsystem(autoAimSubsystem);
        turretSubsystem = new TurretSubsystem(hardwareMap, "pollenLauncherServo",
                new FusedTurretAngleSource(hardwareMap, "frontRightDriveMotor", "pollenLauncherServoVoltage"));
        registerSubsystem(turretSubsystem);
        tasks.setTurretOnTarget(turretSubsystem::isOnTarget);   // shots wait for the turret

        taskMaster.addTask(
            new SequentialTask(
                tasks.autoGetLaunchAllTask(),                    // shoot the four preloaded balls
                // Final trajectory (the only deviation from Red Garden): curve up the left column (control at the
                // loading-zone approach) and shove the adjacent robot +y into the loading zone, ending facing the wall.
                new FollowPathTask(follower, curve(Paths.POSE_SHOOT_RED_GARDEN, Paths.POSE_PUSH_START_RED_GARDEN,
                        Paths.POSE_PUSH_END_RED_GARDEN).linear(Paths.POSE_SHOOT_RED_GARDEN, Paths.POSE_PUSH_END_RED_GARDEN))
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
        follower.setPose(Paths.POSE_SHOOT_RED_GARDEN);
        super.start();
    }

    @Override
    public void loop() {
        updateTurret();
        super.loop();
        addTurretTelemetry();
        follower.update();
        PoseStorage.saveFromAutonomous(follower.pose(), Alliance.RED);   // TeleOp picks this up at INIT
    }
}
