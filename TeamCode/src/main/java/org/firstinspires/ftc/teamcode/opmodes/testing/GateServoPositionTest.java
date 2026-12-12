package org.firstinspires.ftc.teamcode.opmodes.testing;

import android.util.Log;

import com.bylazar.configurables.annotations.Configurable;
import com.cdarobotics.cdalib.devices.actuators.ServoDevice;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;

/**
 * Pollen gate servo only: nothing else on the robot is created or moved (no belt, no intake, no flywheel, no drive).
 * For checking the gate after a repair, and for finding new open / closed positions after a horn replacement.
 *
 * Nothing moves during INIT. On START the gate goes to the OPEN position.
 *
 * Either gamepad
 *   Cross / A        toggle OPEN <-> CLOSED
 *   dpad up / down   trim the position of the state the gate is in now, by fineStep (0.005) per press
 *   dpad right/left  the same, by coarseStep (0.02) per press
 *   Square / X       clear the trim of the state the gate is in now (back to the constant in the code)
 *   Triangle / Y     restart the servo after it has shut itself off (it stalled against something): the signal goes
 *                    off for restartOffSec, then comes back at the current position. Same method as the extender
 *                    restart on gp1 Triangle in Whole Bot Test (IntakeSubsystem.restartExtender()).
 *
 * OPEN and CLOSED keep separate trims, so toggling goes between the two trimmed positions. The telemetry shows the
 * value to put into TransferSubsystem.POLLEN_GATE_POSITION_OPEN / _CLOSED to make the trim permanent. The trims are
 * lost when the OpMode stops; every change is also written to the log under the tag GateServoTest.
 */
@Configurable
@Disabled   // Dec 11 2026: hidden for competition; remove this line to use it
@TeleOp(name = "Gate Servo Position Test", group = "Testing")
public class GateServoPositionTest extends OpMode {

    public static double fineStep = 0.005;
    public static double coarseStep = 0.02;
    public static double restartOffSec = 0.5;

    private static final String TAG = "GateServoTest";

    private ServoDevice gate;
    private boolean open = true;
    private double openTrim = 0.0;
    private double closedTrim = 0.0;

    private boolean lastToggle, lastUp, lastDown, lastRight, lastLeft, lastClear, lastRestart;

    private boolean restarting = false;
    private final ElapsedTime restartTimer = new ElapsedTime();

    @Override
    public void init() {
        org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem.fullLightOff(hardwareMap);   // nothing else here drives the light
        gate = new ServoDevice(hardwareMap, "pollenGateServo");
        telemetry.addLine("Gate servo only. Nothing moves until START.");
        telemetry.addLine("On START the gate goes to OPEN.");
    }

    @Override
    public void start() {
        open = true;
        apply("start");
    }

    @Override
    public void loop() {
        boolean toggle = gamepad1.a || gamepad2.a;
        boolean up = gamepad1.dpad_up || gamepad2.dpad_up;
        boolean down = gamepad1.dpad_down || gamepad2.dpad_down;
        boolean right = gamepad1.dpad_right || gamepad2.dpad_right;
        boolean left = gamepad1.dpad_left || gamepad2.dpad_left;
        boolean clear = gamepad1.x || gamepad2.x;
        boolean restart = gamepad1.y || gamepad2.y;

        if (toggle && !lastToggle) {
            open = !open;
            apply("toggle");
        }
        if (up && !lastUp) trim(fineStep);
        if (down && !lastDown) trim(-fineStep);
        if (right && !lastRight) trim(coarseStep);
        if (left && !lastLeft) trim(-coarseStep);
        if (clear && !lastClear) {
            if (open) openTrim = 0.0; else closedTrim = 0.0;
            apply("trim cleared");
        }

        lastToggle = toggle;
        lastUp = up;
        lastDown = down;
        lastRight = right;
        lastLeft = left;
        lastClear = clear;

        if (restart && !lastRestart && !restarting) {
            restarting = true;
            restartTimer.reset();
            setPwm(false);
            Log.d(TAG, "restart: signal off");
        }
        lastRestart = restart;

        if (restarting) {
            // Signal is off: send nothing (a position command would switch it straight back on). When the off time
            // is up, switch it on and send the position directly, since the ServoDevice only sends on a change.
            if (restartTimer.seconds() >= restartOffSec) {
                setPwm(true);
                gate.getServo().setPosition(position(open));
                restarting = false;
                Log.d(TAG, String.format("restart: signal on, position=%.3f", position(open)));
            }
        } else {
            gate.update();
        }

        telemetry.addData("Gate state", (open ? "OPEN" : "CLOSED") + (restarting ? "   RESTARTING (signal off)" : ""));
        telemetry.addData("Servo position now", "%.3f", position(open));
        telemetry.addLine();
        telemetry.addData("OPEN", "%.3f  (code %.3f, trim %+.3f)",
                position(true), TransferSubsystem.POLLEN_GATE_POSITION_OPEN, openTrim);
        telemetry.addData("CLOSED", "%.3f  (code %.3f, trim %+.3f)",
                position(false), TransferSubsystem.POLLEN_GATE_POSITION_CLOSED, closedTrim);
        telemetry.addLine();
        telemetry.addLine("A: toggle   dpad up/down: fine trim   dpad right/left: coarse trim   X: clear trim   Y: restart servo");
        telemetry.update();
    }

    /** The trimmed position of one state, kept inside the servo's 0..1 range. */
    private double position(boolean openState) {
        double p = openState
                ? TransferSubsystem.POLLEN_GATE_POSITION_OPEN + openTrim
                : TransferSubsystem.POLLEN_GATE_POSITION_CLOSED + closedTrim;
        return Math.max(0.0, Math.min(1.0, p));
    }

    private void trim(double step) {
        if (open) {
            openTrim = position(true) + step - TransferSubsystem.POLLEN_GATE_POSITION_OPEN;
            openTrim = Math.max(-TransferSubsystem.POLLEN_GATE_POSITION_OPEN,
                    Math.min(1.0 - TransferSubsystem.POLLEN_GATE_POSITION_OPEN, openTrim));
        } else {
            closedTrim = position(false) + step - TransferSubsystem.POLLEN_GATE_POSITION_CLOSED;
            closedTrim = Math.max(-TransferSubsystem.POLLEN_GATE_POSITION_CLOSED,
                    Math.min(1.0 - TransferSubsystem.POLLEN_GATE_POSITION_CLOSED, closedTrim));
        }
        apply("trim");
    }

    private void setPwm(boolean on) {
        Servo servo = gate.getServo();
        if (servo instanceof PwmControl) {
            if (on) ((PwmControl) servo).setPwmEnable();
            else ((PwmControl) servo).setPwmDisable();
        }
    }

    private void apply(String why) {
        gate.setPosition(position(open));
        if (!restarting) gate.update();   // while restarting, the new position is sent when the signal comes back
        Log.d(TAG, String.format("%s: state=%s position=%.3f open=%.3f closed=%.3f",
                why, open ? "OPEN" : "CLOSED", position(open), position(true), position(false)));
    }
}
