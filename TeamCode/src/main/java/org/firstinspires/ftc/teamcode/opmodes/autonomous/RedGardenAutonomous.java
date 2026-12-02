package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.cdarobotics.cdalib.opmodes.ModularOpMode;
import com.cdarobotics.cdalib.tasks.FollowPathTask;
import com.cdarobotics.cdalib.tasks.ParallelTask;
import com.cdarobotics.cdalib.tasks.SequentialTask;
import com.cdarobotics.cdalib.tasks.SleepTask;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedropathing.Constants;
import org.firstinspires.ftc.teamcode.pedropathing.Paths;
import org.firstinspires.ftc.teamcode.pedropathing.Paths.GardenCyclePaths;
import org.firstinspires.ftc.teamcode.subsystems.AutoTurretAimSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.FollowerPoseSource;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LauncherSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.tasks.Tasks;
import org.firstinspires.ftc.teamcode.util.PoseStorage;
import org.firstinspires.ftc.teamcode.util.PoseStorage.Alliance;

// Red Garden cycle auto (Dec 1: replaces the shoot-the-preload-then-park program). Starts one tile from the Garden corner
// facing the red wall, then: drive into the wall and sweep the ball out of the corner, cross to the far side, cycle the
// far flower, cross back, cycle the near flower, park. The intake extends and runs on each leg into a flower and stops
// once the robot is back. This program does not shoot.
// No @Photon: PhotonCore swaps in motors without their configured type, reversing every goBILDA 5202 (drive included).
@Autonomous(name = "Red Garden", group = "0Competition")
public class RedGardenAutonomous extends ModularOpMode {

    private Follower follower;
    private IntakeSubsystem intakeSubsystem;
    private TransferSubsystem transferSubsystem;
    private LauncherSubsystem launcherSubsystem;
    private Tasks tasks;
    private final GardenCyclePaths paths = Paths.RED_GARDEN_CYCLE;
    // Speed of the first pickup segment (start -> wall), as a fraction of the robot's max speed.
    private static final double GARDEN_APPROACH_SPEED = 0.25;

    @Override
    protected void preload() {
        follower = Constants.createFollower(hardwareMap);
        follower.setPose(paths.start);   // re-applied in start() after the Pinpoint IMU recalibration

        intakeSubsystem = new IntakeSubsystem(hardwareMap, telemetry, "intakeMotor", "leftExtenderServo", "rightExtenderServo", "wedgeServo");
        transferSubsystem = new TransferSubsystem(hardwareMap, "transferMotor", "pollenGateServo");
        launcherSubsystem = new LauncherSubsystem(hardwareMap, telemetry, "pollenLauncherMotor");

        // Tasks needs the launcher and transfer to set up their bindings; NaN = launcher keeps its fixed default speed.
        tasks = new Tasks(follower, intakeSubsystem, transferSubsystem, launcherSubsystem, bindingManager,
                () -> Double.NaN);

        registerSubsystem(intakeSubsystem);
        registerSubsystem(transferSubsystem);
        registerSubsystem(launcherSubsystem);
        // Turret follows our CELL for the whole run (from Start, once homed).
        AutoTurretAimSubsystem turretAim = new AutoTurretAimSubsystem(hardwareMap, telemetry, new FollowerPoseSource(follower, Alliance.RED));
        registerSubsystem(turretAim);
        tasks.setTurretOnTarget(turretAim::isOnTarget);   // shots wait for the turret

        taskMaster.addTask(
            new SequentialTask(

                tasks.autoGetLaunchAllTask(),

                new ParallelTask(
                    new SequentialTask(
                        tasks.autoGetStartIntakeTask(),
                        new FollowPathTask(follower, paths.startToWall(), GARDEN_APPROACH_SPEED),   // slow run-in to the wall
                        new FollowPathTask(follower, paths.wallToSweep(), GARDEN_APPROACH_SPEED),                          // twist, full speed
                        new SleepTask(500),                                                         // let the intake pull the ball in
                        tasks.autoGetStopIntakeTask(),
                        new FollowPathTask(follower, paths.sweepToFar())
                    ),
                    new SequentialTask(
                        new SleepTask(2000),
                        tasks.autoSpinUpLauncherTask(1500)
                    )
                ),

                tasks.autoGetLaunchAllTask()

                /*

                new ParallelTask(
                    tasks.autoGetStartIntakeTask(),
                    new FollowPathTask(follower, paths.pickupFarFlower())
                ),
                new SleepTask(500),
                new ParallelTask(
                    tasks.autoGetStopIntakeTask(),
                    new FollowPathTask(follower, paths.farFlowerToFar())
                ),

                tasks.autoGetLaunchAllTask(),

                new FollowPathTask(follower, paths.farToNear()),

                tasks.autoGetExtendIntakeTask(),                           // near flower
                tasks.autoGetStartIntakeTask(),
                new FollowPathTask(follower, paths.pickupNearFlower()),
                new FollowPathTask(follower, paths.nearFlowerToNear()),
                tasks.autoGetStopIntakeTask(),
                tasks.autoGetRetractIntakeTask(),

                new FollowPathTask(follower, paths.nearToPark())

                 */
            )
        );
    }

    @Override
    public void init_loop() {
        super.init_loop();
        follower.update();
    }

    @Override
    public void start() {
        follower.setPose(paths.start);
        super.start();
    }

    @Override
    public void loop() {
        super.loop();
        follower.update();
        PoseStorage.saveFromAutonomous(follower.pose(), Alliance.RED);   // TeleOp picks this up at INIT
    }
}
