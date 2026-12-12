package org.firstinspires.ftc.teamcode.subsystems;

import android.util.Log;

import com.cdarobotics.cdalib.bindings.BindingManager;
import com.cdarobotics.cdalib.devices.actuators.CRServoDevice;
import com.cdarobotics.cdalib.devices.actuators.ServoDevice;
import com.cdarobotics.cdalib.devices.sensors.RevColorSensorV3Device;
import com.cdarobotics.cdalib.subsystems.Subsystem;
import com.qualcomm.hardware.broadcom.BroadcomColorSensor;
import com.qualcomm.hardware.lynx.LynxI2cDeviceSynch;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import org.firstinspires.ftc.teamcode.devices.FlywheelMotorDevice;
import org.firstinspires.ftc.teamcode.util.LoopProfiler;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

@Configurable
public class TransferSubsystem extends Subsystem {

    // The SDK leaves I2C devices at 100 kHz unless the driver asks for more; the Pinpoint driver asks for 400 kHz,
    // the REV Color Sensor V3 driver does not, although the APDS-9151 supports it. Applied at construction.
    public static boolean colorSensorFast400k = true;

    private static final double TRANSFER_POWER_STEP = 0.1;

    public static final double POLLEN_GATE_POSITION_OPEN = 0.75;
    public static final double POLLEN_GATE_POSITION_CLOSED = 0.5;

    // Feed power. All three are Panels fields and are read every loop, so an edit in Panels takes effect at once.
    // The 5-argument setBindings can also step transferMotorPower by 0.1 from buttons; no OpMode uses it now
    // (WholeBotTest dropped its gp2 dpad left/right stepping on Nov 13: the servos were seen running while the motor was not, and a lowered transferMotorPower is the suspected cause).
    // Nov 6-7 experiment: balls that touch in the transfer strike the flywheel 40-140 ms apart, faster than the wheel
    // recovers, so the plan is to slow the feed to space them out. Tested so far (valid runs only): motor 0.4 with
    // servos 0.4, and motor 0.4 with servos 1.0, both moved one ball per trigger. Motor powers above 0.4 were never
    // actually applied (a Panels copy bug, fixed with this field), and the servos were never tested below 1.0 with
    // the motor at 1.0. Defaults are full power until the sweep is done.
    public static double transferMotorPower = 1.0;   // transfer belt motor while the feed binding is held, gate closed
    // Feed power while the gate is open (shooting), for OpModes that give no setFeedPower: the autos and Competition
    // TeleOp. 0.7 = 1680 ticks/s under the belt velocity loop, the speed Whole Bot Test shoots at and the loop was
    // tuned at (Dec 5: these OpModes used transferMotorPower, 1.0 = 2400 ticks/s, before).
    public static double launchFeedPower = 0.65;   // Dec 5: 0.7 -> 0.75 -> 0.65 (1560 ticks/s with the gate open)
    public static double transferServoPower = 1.0;   // the two CR feed servos
    public static double autoNudgePower = 1.0;       // power when a ball is detected and nothing else is running
                                                     // (0.5 stalled the belt motor against a ball, Nov 14)
    // Reverse step (one ball space): motor only, backwards, until the encoder has moved reverseStepTicks.
    public static double reverseNudgePower = 1.0;    // motor power (run backwards) for the reverse step; servos stay off
    public static int reverseStepTicks = 150;        // encoder ticks = one ball space (tune: see "last reverse step" telemetry)
    public static double reverseStepTimeoutSec = 0.5; // safety stop if the encoder doesn't reach the count (jam, unplugged)

    // Belt velocity loop (Dec 4 2026). The belt used to run on raw power, so its speed fell with load and battery:
    // at 0.7 it did about 1700 ticks/s free and 1000-1500 with a ball stuck between the transfer and the shooter.
    // WHILE THE GATE IS OPEN, a forward belt "power" (transferMotorPower, the OpMode's feed power) is now a FRACTION of
    // beltMaxVelocity and the loop holds that speed: 0.7 -> 1680 ticks/s. With the gate closed the belt stays on raw
    // power, as does the reverse step: a ball held against the closed gate stops the belt (400-700 ticks/s seen), and
    // a speed loop answers that with full power for the whole spin-up.
    // Same loop as the flywheel (FlywheelMotorDevice): power = (kS + kV*target + kP*err + kI*integral) * 12 / Vbat.
    // First values (kS 0.08, kV 1/2900, kP 0.003, kI 0.002, loop on whenever the belt ran) hunted at 3 Hz between 0 and
    // full power, +/-300 ticks/s: the speed reading is about 60 ms late and the belt gains about 7000 ticks/s per
    // second at full power, so kP above roughly 0.0035 cannot be stable; 0.003 was on the edge. kP is now 0.0008.
    // kS and kV: nine shots on Dec 4 (15:58) held about 1560 ticks/s on 0.62 power (at 12 V) once the ball had gone,
    // which is what kS 0.08 + kV 1/2900 gives. (That run used kV 1/5000, a wrong guess taken from the hunting run's
    // average power, and sat 100 ticks/s under target while the integral caught up.)
    // In those nine shots the ball reached the wheel 158-187 ms after the gate opened, every time; on raw power it took
    // about 0.5 s, or stuck in the dead space until the gate closed (4 of 10). The loop goes to full power for the
    // first 0.15 s after the gate opens because the belt is then at about 900 ticks/s against the ball.
    // beltVelocityControl = false goes back to raw power. The TransferVelocity log records loop and raw-power runs.
    public static boolean beltVelocityControl = true;
    public static double beltMaxVelocity = 2400;      // ticks/s that a belt "power" of 1.0 asks for
    public static double beltKS = 0.08;
    public static double beltKV = 1.0 / 2900.0;
    public static double beltKP = 0.0008;
    public static double beltKI = 0.002;
    public static double beltKIMax = 0.4;             // cap on the integral's share of the power
    public static boolean logBeltVelocity = false;   // Dec 11: log off for loop speed; put back to bring the log back (was true).    // one TransferVelocity line per loop while the belt runs

    private final FlywheelMotorDevice transferMotor;

    private final ServoDevice pollenGateServo;
    // Both sensors go through CDALib's RevColorSensorV3Device: one 14-byte I2C read per sensor per loop in update(),
    // after which distance and colour are cached. The stock NormalizedColorSensor/DistanceSensor path cost one I2C
    // transaction per getDistance()/getNormalizedColors() call, and this subsystem was issuing up to eleven per loop.
    private final RevColorSensorV3Device colorSensor1;
    private final RevColorSensorV3Device colorSensor2;
    // topTransferSensor: REV Color Sensor V3 at the top of the motor zone (Expansion Hub 2 I2C bus 1). Optional.
    private final RevColorSensorV3Device topSensor;
    // Ball at the top when closer than this. Measured Nov 14 with TopTransferSensorTest: Pollen parked at the top
    // 1.83-1.86 cm; empty and a ball in the second motor-zone slot 4.99-5.29 cm. Midpoint about 3.42 cm.
    public static double topBallDistanceCm = 3.42;
    private boolean sensorsRead = false;   // cached values are meaningless before the first update()

    // --- Intake ball counter (bot 1.5, added Dec 2) ---
    // intakeColorSensor: REV Color Sensor V3 at the intake end of the transfer (Control Hub I2C bus 2). Optional.
    // Each ball that arrives at it while the intake is on (the OpMode says so through setBallCountEnabled) adds one
    // to the count; opening the gate (a volley) sets it to zero. Nothing is counted while the intake is off or
    // reversing, and reversing does not lower the count.
    // A ball is "at the sensor" when closer than intakeBallNearCm and gone when further than intakeBallFarCm; the gap
    // between the two stops a ball sitting at the edge from being counted twice.
    // Measured Dec 2 (4 balls fed one at a time, belt 1.0): clear reads 8.6-10.2 cm; a passing ball dips to
    // 3.9-6.1 cm for 60-140 ms (3-7 loops), with edge readings up to 8.5 cm. With 7.0 / 8.2 the count went 1, 2, 3, 4
    // and back to 0 at the volley. Balls fed touching each other have not been tested and may count as one.
    public static double intakeBallNearCm = 7.0;
    public static double intakeBallFarCm = 8.2;
    public static int maxBallsInTransfer = 4;
    private final RevColorSensorV3Device intakeSensor;
    private boolean intakeBallPresent = false;
    private int ballCount = 0;
    private double intakeBallMinCm = Double.NaN;   // closest reading while the current ball is at the sensor
    private int intakeBallStartPos = 0;            // belt position when the current ball arrived
    private BooleanSupplier ballCountEnabled = () -> false;   // "the intake is running forward"

    // --- "Full" light (added Dec 6) ---
    // goBILDA PWM LED headlight on Control Hub servo port 5, configured as a Servo named "pollenFullLight". It is
    // driven like a servo: the position is the brightness (0 = off, 1 = full). It is ON while the ball counter above
    // says the robot holds maxBallsInTransfer Pollen (4), and off otherwise - so it goes out when the gate opens for
    // a volley, because that is what resets the count. Optional: without the config entry nothing happens.
    // It only knows what the counter knows, so it needs intakeColorSensor and an OpMode that calls
    // setBallCountEnabled (Whole Bot Test does).
    // Dec 8: dimmed from 1.0 to about 25 % brightness. The light does not start at 0: it stays dark up to about
    // 0.28 (1100 us) and is at full from about 0.72 (1900 us), so 25 % is 0.39 and 50 % is 0.5. Those two ends are
    // from memory of the goBILDA data sheet, not measured: check with Full Light Test and adjust here or in Panels.
    // Dec 8, later: 0.39 still looked bright on the robot (the eye sees a quarter of the power as far more than a
    // quarter as bright), so 0.32, roughly 10 %. If the light stays dark at this value, go back up towards 0.35.
    public static double fullLightOnBrightness = 0.32;
    public static double fullLightOffBrightness = 0.0;
    private final ServoDevice fullLight;   // null if not configured

    // null = automatic (follow the ball count); TRUE / FALSE = forced on / off, for testing the light itself.
    private Boolean fullLightOverride = null;

    /** Force the light on (TRUE) or off (FALSE), or pass null to let it follow the ball count again. */
    public void setFullLightOverride(Boolean on) { fullLightOverride = on; }

    public boolean isFullLightConfigured() { return fullLight != null; }
    /** What the light is being told to do this loop (true even when no light is configured, so tests can show it). */
    public boolean isFullLightOn() {
        return fullLightOverride != null ? fullLightOverride : ballCount >= maxBallsInTransfer;
    }

    /** @param intakeOn true while the intake runs forward; balls are only counted then. */
    public void setBallCountEnabled(BooleanSupplier intakeOn) {
        this.ballCountEnabled = intakeOn;
    }
    private static final double GAME_ELEMENT_DISTANCE_CM  = 5.0;
    private static final double GAME_ELEMENT_DISTANCE2_CM = 6.0;

    private BindingManager bindingManager;
    // When true, the ball-detect auto-nudge is suppressed (the explicit transferMotor/transferServo bindings still
    // run). The shooting OpMode sets this to "launcher enabled and wheel not yet back at speed" so stacked balls wait
    // for the flywheel instead of being nudged into it at 0.5 power.
    private BooleanSupplier feedHold = () -> false;
    private boolean lastHold = false;

    // Optional: belt power while the transferMotor binding is on. Without it the Panels value transferMotorPower is
    // used. Lets an OpMode run the belt slower for intaking than for launching.
    private DoubleSupplier feedPower = null;

    /** @param feedPower belt power (0..1) used while the transferMotor binding is on; null = transferMotorPower. */
    public void setFeedPower(DoubleSupplier feedPower) {
        this.feedPower = feedPower;
    }

    public void setFeedHold(BooleanSupplier feedHold) {
        this.feedHold = feedHold;
    }

    // Extra nudge request from the OpMode (e.g. a manual nudge toggle). Treated like a detected ball: runs the motor at
    // autoNudgePower when the transferMotor binding is off, and is suppressed by feedHold like the auto-nudge.
    private BooleanSupplier nudgeRequest = () -> false;

    public void setNudgeRequest(BooleanSupplier nudgeRequest) {
        this.nudgeRequest = nudgeRequest;
    }

    // Reverse step: ONLY the motor runs backwards at reverseNudgePower, servos off, until the encoder has moved
    // reverseStepTicks (or reverseStepTimeoutSec passes). Overrides the auto-nudge; a launch feed cancels it.
    private boolean reversing = false;
    private int reverseStartPos = 0;
    private int lastReverseTicks = 0;
    private boolean lastReverseTimedOut = false;
    private final com.qualcomm.robotcore.util.ElapsedTime reverseTimer = new com.qualcomm.robotcore.util.ElapsedTime();


    public TransferSubsystem(HardwareMap hardwareMap, String transferMotorName, String pollenGateServoName){
        transferMotor = new FlywheelMotorDevice(hardwareMap, transferMotorName);
        // The loop above drives raw power, so the hub's own velocity PID must not sit underneath it.
        transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // FLOAT (Dec 4 2026; was BRAKE since Nov 6 so that a queued ball stopped when the feed stopped). With FLOAT the
        // belt coasts on after the feed stops, so the reverse step and a stopped feed both travel a little further.
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        transferMotor.setFeedbackMagnitude(true);   // belt speed, whichever way this encoder counts
        // REVERSE (Dec 7 2026): the motor leads are being re-wired to the correct polarity, which flips the motor.
        // Positive power is still "feed toward the launcher". The encoder sign flips too; every use takes magnitudes.
        transferMotor.setDirection(DcMotorSimple.Direction.REVERSE);


        pollenGateServo = new ServoDevice(hardwareMap, pollenGateServoName);

        com.qualcomm.robotcore.hardware.Servo light = hardwareMap.tryGet(com.qualcomm.robotcore.hardware.Servo.class, "pollenFullLight");
        fullLight = (light == null) ? null : new ServoDevice(light);


        RevColorSensorV3 cs1 = hardwareMap.tryGet(RevColorSensorV3.class, "colorSensor1");
        colorSensor1 = (cs1 == null) ? null : new RevColorSensorV3Device(cs1).setGain(10);

        RevColorSensorV3 cs2 = hardwareMap.tryGet(RevColorSensorV3.class, "colorSensor2");
        colorSensor2 = (cs2 == null) ? null : new RevColorSensorV3Device(cs2);

        RevColorSensorV3 top = hardwareMap.tryGet(RevColorSensorV3.class, "topTransferSensor");
        topSensor = (top == null) ? null : new RevColorSensorV3Device(top);

        RevColorSensorV3 in = hardwareMap.tryGet(RevColorSensorV3.class, "intakeColorSensor");
        intakeSensor = (in == null) ? null : new RevColorSensorV3Device(in);
        if (in != null) {
            // The SDK sets the sensor to take one distance measurement every 100 ms, and a passing ball is in front
            // of it for only 60-140 ms. Measure every 6.25 ms instead, at the same 11-bit resolution, so every loop
            // gets a fresh value.
            in.write8(BroadcomColorSensor.Register.PS_MEAS_RATE,
                    (BroadcomColorSensor.PSResolution.R11BIT.bVal << 3) | BroadcomColorSensor.PSMeasurementRate.R6_25ms.bVal);
        }

        if (colorSensorFast400k) {
            setBusSpeed400k(in);
            setBusSpeed400k(cs1);
            setBusSpeed400k(cs2);
            setBusSpeed400k(top);
        }
    }

    /** Start one reverse step (one ball space). Ignored if one is already running. */
    public void startReverseStep() {
        if (reversing) return;
        reversing = true;
        reverseStartPos = transferMotor.getCurrentPosition();
        reverseTimer.reset();
    }

    public boolean isReversing() { return reversing; }
    /** Ticks the last finished reverse step actually moved, and whether it stopped on the timeout. */
    public int getLastReverseTicks() { return lastReverseTicks; }
    public boolean didLastReverseTimeOut() { return lastReverseTimedOut; }
    public int getMotorPosition() { return transferMotor.getCurrentPosition(); }

    /** @return true if the auto-nudge was being held back on the last update(). */
    public boolean isFeedHeld() { return lastHold; }



    private static void setBusSpeed400k(RevColorSensorV3 sensor) {
        if (sensor == null) return;
        I2cDeviceSynchSimple client = sensor.getDeviceClient();
        if (client instanceof LynxI2cDeviceSynch) {
            ((LynxI2cDeviceSynch) client).setBusSpeed(LynxI2cDeviceSynch.BusSpeed.FAST_400K);
        }
    }

    /** Balls counted into the transfer since the gate last opened (0..maxBallsInTransfer). */
    public int getBallCount() { return ballCount; }
    public void resetBallCount() { ballCount = 0; }
    public boolean isIntakeSensorConfigured() { return intakeSensor != null; }
    public boolean isBallAtIntakeSensor() { return intakeBallPresent; }
    /** Cached distance from intakeColorSensor in cm, or NaN if absent or not yet read. */
    public double getIntakeSensorDistance() {
        if (intakeSensor == null || !sensorsRead) return Double.NaN;
        return intakeSensor.getDistanceCm();
    }

    /** Run once per loop from update(). Logs every arrival and departure under "BallCount". */
    private void updateBallCount(double motorCmd, boolean gateOpen) {
        if (intakeSensor == null) return;
        double d = intakeSensor.getDistanceCm();
        int pos = transferMotor.getCurrentPosition();
        if (gateOpen && ballCount != 0) {
            Log.d("BallCount", String.format("gate open: count %d -> 0", ballCount));
            ballCount = 0;
        }
        if (!intakeBallPresent && d < intakeBallNearCm) {
            intakeBallPresent = true;
            intakeBallMinCm = d;
            intakeBallStartPos = pos;
            boolean intakeOn = ballCountEnabled.getAsBoolean();
            boolean counted = intakeOn && !gateOpen && ballCount < maxBallsInTransfer;
            if (counted) ballCount++;
            Log.d("BallCount", String.format("ball arrived: %.2f cm, intake %s, belt %.2f, gate %s -> %s, count %d",
                    d, intakeOn ? "on" : "off", motorCmd, gateOpen ? "open" : "closed",
                    counted ? "counted" : "NOT counted", ballCount));
        } else if (intakeBallPresent) {
            if (d < intakeBallMinCm) intakeBallMinCm = d;
            if (d > intakeBallFarCm) {
                intakeBallPresent = false;
                Log.d("BallCount", String.format("ball left: closest %.2f cm, now %.2f cm, belt moved %d ticks, count %d",
                        intakeBallMinCm, d, Math.abs(pos - intakeBallStartPos), ballCount));
            }
        }
    }

    /** Cached from this loop's update(); free to call as often as you like. */
    public boolean hasGameElement() {
        if (!sensorsRead) return false;
        boolean sensor1 = colorSensor1 != null && colorSensor1.getDistanceCm() < GAME_ELEMENT_DISTANCE_CM;
        boolean sensor2 = colorSensor2 != null && colorSensor2.getDistanceCm() < GAME_ELEMENT_DISTANCE2_CM;
        return sensor1 || sensor2;
    }

    /** Cached from this loop's update(): colorSensor1 alone sees a ball (closer than GAME_ELEMENT_DISTANCE_CM). */
    public boolean hasBallAtSensor1() {
        return sensorsRead && colorSensor1 != null && colorSensor1.getDistanceCm() < GAME_ELEMENT_DISTANCE_CM;
    }

    /**
     * Reads topTransferSensor now (one I2C read per call; it is not read in update()) and returns true if a ball is
     * at the top of the transfer (closer than topBallDistanceCm). False if the sensor is not configured.
     */
    public boolean hasBallAtTop() {
        if (topSensor == null) return false;
        topSensor.update();
        return topSensor.getDistanceCm() < topBallDistanceCm;
    }

    /** Cached distance from colorSensor1 in cm, or NaN if absent or not yet read. */
    public double getDistance() {
        if (colorSensor1 == null || !sensorsRead) return Double.NaN;
        return colorSensor1.getDistanceCm();
    }

    /** Cached distance from colorSensor2 in cm, or NaN if absent or not yet read. */
    public double getDistance2() {
        if (colorSensor2 == null || !sensorsRead) return Double.NaN;
        return colorSensor2.getDistanceCm();
    }

    /** Cached normalized colour from colorSensor1, or null if absent. */
    public NormalizedRGBA getColorReading() {
        if (colorSensor1 == null) return null;
        return colorSensor1.getColors();
    }

    public void setBindings(BindingManager bindingManager, BooleanSupplier transferMotor, BooleanSupplier pollenGate) {
        bindingManager.addBinding("transferMotor", transferMotor);
        bindingManager.addBinding("pollenGate", pollenGate);
        bindingManager.addBinding("increaseTransferPower", () -> false);
        bindingManager.addBinding("decreaseTransferPower", () -> false);
        this.bindingManager = bindingManager;
    }

    public void setBindings(BindingManager bindingManager, BooleanSupplier transferMotor, BooleanSupplier pollenGate, BooleanSupplier increaseTransferPower, BooleanSupplier decreaseTransferPower) {
        bindingManager.addBinding("transferMotor", transferMotor);
        bindingManager.addBinding("pollenGate", pollenGate);
        bindingManager.addBinding("increaseTransferPower", increaseTransferPower);
        bindingManager.addBinding("decreaseTransferPower", decreaseTransferPower);
        this.bindingManager = bindingManager;
    }

    public double getTransferMotorPower() { return transferMotorPower; }

    // What update() actually commanded this loop, for telemetry and the TransferState log.
    public enum Mode { OFF, FULL, NUDGE, HELD, REVERSE }
    private Mode lastMode = Mode.OFF;
    private double lastMotorCmd = 0, lastServoCmd = 0;
    private Mode loggedMode = null;
    private double loggedMotor = Double.NaN, loggedServo = Double.NaN;

    /** FULL: transferMotor binding on (full feed power). NUDGE: ball detected / nudge request. HELD: feedHold is
     *  suppressing a nudge. REVERSE: motor backwards for the reverse nudge. OFF: nothing. */
    public Mode getMode() { return lastMode; }
    public double getMotorCommand() { return lastMotorCmd; }
    /** Belt speed target (ticks/s; 0 when stopped or on raw power) and measured belt speed. */
    public double getBeltTargetVelocity() { return transferMotor.getTargetVelocity(); }
    public double getBeltVelocity() { return Math.abs(transferMotor.getCurrentVelocity()); }
    /** Power actually sent to the belt motor this loop (-1..1). */
    public double getBeltPower() { return transferMotor.getLastOutput(); }
    public double getServoCommand() { return lastServoCmd; }

    /**
     * Switches the "full" light off. For OpModes that do not build a TransferSubsystem (the turret tuner, the wiring
     * checks, ...): nothing else writes to that servo port in them, and the light was seen ON all through such an
     * OpMode (Dec 10). Call it once from init(). Does nothing if the light is not in the configuration.
     */
    public static void fullLightOff(HardwareMap hardwareMap) {
        com.qualcomm.robotcore.hardware.Servo light = hardwareMap.tryGet(com.qualcomm.robotcore.hardware.Servo.class, "pollenFullLight");
        if (light != null) light.setPosition(fullLightOffBrightness);
    }

    @Override
    public void init() {
        if (fullLight != null) {
            fullLight.setPosition(fullLightOffBrightness);
            fullLight.getServo().setPosition(fullLightOffBrightness);   // send it now: ServoDevice only sends on a change
        }
    }

    @Override
    public void init_loop() {

    }

    @Override
    public void start() {

    }

    private boolean prevIncreaseTransferPower = false;
    private boolean prevDecreaseTransferPower = false;

    @Override
    public void update() {
        // One I2C read per sensor per loop; every getter below (and the OpMode's binding lambdas and telemetry)
        // reads the cached result.
        if (colorSensor1 != null) colorSensor1.update();
        if (colorSensor2 != null) colorSensor2.update();
        if (intakeSensor != null) intakeSensor.update();
        sensorsRead = true;

        boolean increaseNow = bindingManager.checkBinding("increaseTransferPower");
        boolean decreaseNow = bindingManager.checkBinding("decreaseTransferPower");


        if (increaseNow && !prevIncreaseTransferPower)
            transferMotorPower = Math.min(1.0, transferMotorPower + TRANSFER_POWER_STEP);
        if (decreaseNow && !prevDecreaseTransferPower)
            transferMotorPower = Math.max(0.0, transferMotorPower - TRANSFER_POWER_STEP);
        prevIncreaseTransferPower = increaseNow;
        prevDecreaseTransferPower = decreaseNow;

        boolean manualRun = bindingManager.checkBinding("transferMotor");
        boolean hold = feedHold.getAsBoolean();
        lastHold = hold;
        boolean elementDetected = (hasGameElement() || nudgeRequest.getAsBoolean()) && !hold;   // nudge only when not held

        if (reversing) {
            int moved = Math.abs(transferMotor.getCurrentPosition() - reverseStartPos);
            boolean timedOut = reverseTimer.seconds() >= reverseStepTimeoutSec;
            if (moved >= reverseStepTicks || timedOut || manualRun) {
                reversing = false;
                lastReverseTicks = moved;
                lastReverseTimedOut = timedOut && moved < reverseStepTicks;
            }
        }

        if (bindingManager.checkBinding("pollenGate")) {
            pollenGateServo.setPosition(POLLEN_GATE_POSITION_OPEN);
        }
        else {
            pollenGateServo.setPosition(POLLEN_GATE_POSITION_CLOSED);
        }


        boolean reverse = reversing;

        double runPower = feedPower != null ? feedPower.getAsDouble()
                : (bindingManager.checkBinding("pollenGate") ? launchFeedPower : transferMotorPower);
        double motorCmd = manualRun ? runPower : (reverse ? -reverseNudgePower : (elementDetected ? autoNudgePower : 0));

        // Forward with the gate open: hold motorCmd * beltMaxVelocity. Gate closed, backwards (reverse step), stopped,
        // or the loop switched off: raw power.
        if (beltVelocityControl && motorCmd > 0 && bindingManager.checkBinding("pollenGate")) {
            transferMotor.setGains(beltKS, beltKV, beltKP, beltKI, beltKIMax);
            transferMotor.setOpenLoopPower(0);
            transferMotor.setVelocity(motorCmd * beltMaxVelocity);
        } else {
            transferMotor.setVelocity(0);
            transferMotor.setOpenLoopPower(motorCmd);
        }

        updateBallCount(motorCmd, bindingManager.checkBinding("pollenGate"));

        // Full light: on while the count is at the maximum. ServoDevice only writes to the hub when the value changes.
        if (fullLight != null) {
            fullLight.setPosition(isFullLightOn() ? fullLightOnBrightness : fullLightOffBrightness);
            fullLight.update();
        }

        boolean ballSeen = hasGameElement() || nudgeRequest.getAsBoolean();
        lastMode = manualRun ? Mode.FULL : (reverse ? Mode.REVERSE
                : (elementDetected ? Mode.NUDGE : ((hold && ballSeen) ? Mode.HELD : Mode.OFF)));
        lastMotorCmd = motorCmd;
        if (lastMode != loggedMode || motorCmd != loggedMotor) {
            Log.d("TransferState", String.format("t_ms=%d mode=%s motor=%.2f ball=%d hold=%d gate=%d",
                    System.nanoTime() / 1_000_000L, lastMode, motorCmd, hasGameElement() ? 1 : 0, hold ? 1 : 0, bindingManager.checkBinding("pollenGate") ? 0 : 1));
            loggedMode = lastMode;
            loggedMotor = motorCmd;
        }

        transferMotor.update();
        if (logBeltVelocity && motorCmd != 0) {
            Log.d("TransferVelocity", "t_ms=" + (System.nanoTime() / 1_000_000L)
                    + " belt_target=" + (int) transferMotor.getTargetVelocity()
                    + " belt_actual=" + (int) Math.abs(transferMotor.getCurrentVelocity())
                    + " belt_power=" + Math.round(transferMotor.getLastOutput() * 1000) / 1000.0
                    + " vbat=" + Math.round(transferMotor.getBatteryVoltage() * 100) / 100.0);
        }

        pollenGateServo.update();

        LoopProfiler.mark("transfer");
    }

    @Override
    public void stop() {
        if (fullLight != null) fullLight.getServo().setPosition(fullLightOffBrightness);
    }
}
