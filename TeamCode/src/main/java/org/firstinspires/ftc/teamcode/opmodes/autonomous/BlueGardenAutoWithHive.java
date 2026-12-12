package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.PoseStorage.Alliance;

// Blue Garden with Hive (Dec 11): the "Red Garden with Hive" program itself, run for Blue. There is no Blue copy of the sequence, timings or
// paths any more, so every change to "Red Garden with Hive" is a change to this program too. The field is the same when turned
// 180 deg about its centre, so the robot is placed at the Blue spot that matches the Red start (the same spot seen
// from the Blue side) and drives the Red paths; RedGardenAutoWithHive turns the pose back for the auto-aim and for TeleOp.
// Not run on the robot yet.
@Autonomous(name = "Blue Garden with Hive", group = "0Competition")
public class BlueGardenAutoWithHive extends RedGardenAutoWithHive {
    @Override
    protected Alliance alliance() { return Alliance.BLUE; }
}
