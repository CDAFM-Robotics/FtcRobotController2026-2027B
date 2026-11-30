package org.firstinspires.ftc.teamcode.opmodes.testing;

import com.cdarobotics.cdalib.opmodes.ModularOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.HiveTracker;
import org.firstinspires.ftc.teamcode.subsystems.HiveVisionSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.HiveVisionSubsystem.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.HiveVisionSubsystem.HiveSide;
import org.firstinspires.ftc.teamcode.subsystems.HiveVisionSubsystem.Mode;

/**
 * Camera-only test and field-measurement tool for {@link HiveVisionSubsystem}. No turret or drive: aim the camera at
 * the Hive by hand (or with Turret Calibration beforehand) and press A to tell it the camera is "on target".
 *
 * INIT:    gp1 X = Blue alliance, B = Red alliance (the Hive side is already read during INIT).
 * Always:  gp1 dpad up = FAST, dpad right = SLOW, dpad down = OFF.
 *          gp1 A = camera on target at the cell chosen with LB (audience) / RB (scoring) - toggles.
 *          gp1 Y = forget everything learned (start a new measurement).
 *
 * Field measurements (see the plan doc):
 *  - From each spot, aimed at a cell: "Last frame" lists our tags; with that side DOWN it must say "no Hive tags".
 *  - Partial view: cover tags by hand and watch the tag count and cluster entries.
 *  - Tilt: tip the Hive and watch State go MOVING -> SETTLED; adjust settleRateDegPerSec / settleSec in Panels.
 *  - Loop time: compare OFF / SLOW / FAST.
 */
@TeleOp(name = "Hive Vision Test", group = "Testing")
public class HiveVisionTest extends ModularOpMode {

    private HiveVisionSubsystem hive;
    private boolean onTarget = false;
    private HiveTracker.Cell lookCell = null;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopMsAvg = 0;

    @Override
    protected void preload() {
        hive = new HiveVisionSubsystem(hardwareMap, Alliance.RED);
        hive.setMode(Mode.FAST);
        registerSubsystem(hive);
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) hive.setAlliance(Alliance.BLUE);
        if (gamepad1.bWasPressed()) hive.setAlliance(Alliance.RED);
        controls();
        super.init_loop();
        show("INIT - X Blue / B Red");
    }

    @Override
    public void loop() {
        controls();
        super.loop();
        show("RUNNING");
    }

    private void controls() {
        if (gamepad1.dpadUpWasPressed()) hive.setMode(Mode.FAST);
        if (gamepad1.dpadRightWasPressed()) hive.setMode(Mode.SLOW);
        if (gamepad1.dpadDownWasPressed()) hive.setMode(Mode.OFF);
        if (gamepad1.leftBumperWasPressed()) lookCell = HiveTracker.Cell.AUDIENCE;
        if (gamepad1.rightBumperWasPressed()) lookCell = HiveTracker.Cell.SCORING;
        if (gamepad1.aWasPressed()) onTarget = !onTarget;
        if (gamepad1.yWasPressed()) hive.resetTracker();
        hive.setLookingAtHive(onTarget && lookCell != null, lookSide());
    }

    private HiveSide lookSide() {
        if (lookCell == null) return null;
        boolean red = hive.getAlliance() == Alliance.RED;
        if (lookCell == HiveTracker.Cell.AUDIENCE) return red ? HiveSide.RED_AUDIENCE : HiveSide.BLUE_AUDIENCE;
        return red ? HiveSide.RED_SCORING : HiveSide.BLUE_SCORING;
    }

    private void show(String phase) {
        double ms = loopTimer.milliseconds();
        loopTimer.reset();
        loopMsAvg = loopMsAvg == 0 ? ms : loopMsAvg * 0.95 + ms * 0.05;
        telemetry.addData(phase, "alliance %s", hive.getAlliance());
        telemetry.addData("Loop", "%.1f ms (avg %.1f)", ms, loopMsAvg);
        telemetry.addData("Camera on target (A)", "%s   cell (LB/RB): %s", onTarget ? "YES" : "no", lookCell);
        hive.addTelemetry(telemetry, true);
        telemetry.addLine("dpad up FAST | right SLOW | down OFF | Y reset");
        telemetry.update();
    }
}
