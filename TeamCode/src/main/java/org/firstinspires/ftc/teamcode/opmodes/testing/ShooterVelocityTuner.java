package org.firstinspires.ftc.teamcode.opmodes.testing;

import com.bylazar.configurables.annotations.Configurable;
import com.cdarobotics.cdalib.opmodes.ModularOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.AutoAimSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalizerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveTrainSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.util.LoopProfiler;

/**
 * Shooter Velocity Tuner: a copy of Whole Bot Test (as of Nov 29 2026) for measuring the 2D shot map. Driving,
 * intake, transfer, turret aiming and the shoot gate are the same; the difference is the flywheel speed, which is set
 * by hand here instead of coming from the map, and can be saved together with the position it scored from.
 *
 * gamepad1 - drive and intake: exactly as Whole Bot Test.
 *   sticks drive | hold Share: reset position | B / X before Start: alliance | RT / RB / LB intake |
 *   Circle: Flower pickup on/off | LT reverse | Triangle: restart extender
 *
 * gamepad2 - shooter
 *   right bumper    spin the flywheel up
 *   right trigger   shoot: the gate opens once the flywheel reaches its target speed and stays open until released
 *   dpad up / down  target velocity + / - fineStep (10 ticks/s)
 *   dpad right/left target velocity + / - coarseStep (50 ticks/s)
 *   Cross / A       SAVE this spot: appends the position and the current target velocity to the file
 *   Square / X      undo: removes the last saved line
 *   Triangle / Y    set the target velocity to what the current map / table gives for this spot
 *
 * File: /sdcard/FIRST/shot_map.csv, one line per saved shot (kept across runs; delete it to start over):
 *   dx, dy = launcher position relative to the CELL (toward our alliance wall / straight out of the opening), the two
 *   inputs of AutoAimSubsystem.SHOT_MAP_POINTS; velocity = the target that was set; plus the raw pose for reference.
 * How to use: drive to a spot, adjust the velocity until shots score, press Cross, move on. A save needs the pose
 * (alliance picked and a position reset done) and is refused inside the no-aim zone.
 */
@Configurable
@Disabled   // Dec 11 2026: hidden for competition; remove this line to use it
@TeleOp(name = "Shooter Velocity Tuner", group = "Testing")
public class ShooterVelocityTuner extends ModularOpMode {

    public static double intakeMotorSpeed = 1.0;
    public static double triggerThreshold = 0.1;   // a trigger counts as pressed above this
    public static double intakeTransferPower = 1.0;   // transfer belt power while only the intake is running
    public static double launchTransferPower = 0.65;  // transfer belt power while the flywheel is spinning up or shooting. Dec 6: 0.65, the feed the autos and Competition TeleOp shoot with (TransferSubsystem.launchFeedPower), so the table is measured at match conditions; it was 0.80 (as Whole Bot Test) earlier that day and 0.7 for the Dec 1 map

    // Flywheel target, set by hand (ticks/s).
    public static double startVelocity = 1400;
    public static double coarseStep = 50;
    public static double fineStep = 10;
    public static double minVelocity = 0;
    public static double maxVelocity = 2400;
    private double targetVelocity = startVelocity;

    private static final String SHOT_FILE = "/sdcard/FIRST/shot_map.csv";
    private static final String SHOT_HEADER = "dx,dy,velocity,actualVelocity,distance,alliance,cell,x,y,headingDeg,turretOnTarget,mapVelocityBefore,beltPower,battery,time";
    private int savedThisRun = 0;
    private int savedInFile = -1;   // shots in the file, counted from the file itself; -1 = not counted yet
    private String saveMessage = "nothing saved yet this run";

    /** Shots already in the file (lines after the header). The file is kept across runs, deploys and power cycles. */
    private int countShotsInFile() {
        int n = 0;
        try (java.io.BufferedReader br = new java.io.BufferedReader(new java.io.FileReader(SHOT_FILE))) {
            String l;
            while ((l = br.readLine()) != null) if (!l.trim().isEmpty()) n++;
        } catch (java.io.IOException e) {
            return 0;
        }
        return Math.max(0, n - 1);
    }

    private LocalizerSubsystem localizerSubsystem;
    private ShooterSubsystem shooterSubsystem;
    private IntakeSubsystem intakeSubsystem;
    private TransferSubsystem transferSubsystem;
    private MecanumDriveTrainSubsystem mecanumDriveTrainSubsystem;

    @Override
    protected void preload() {
        // First, so every subsystem after it sees this loop's pose.
        localizerSubsystem = new LocalizerSubsystem(hardwareMap, "pinpoint");
        localizerSubsystem.setBindings(bindingManager,
                () -> gamepad1.back,     // Share / Back, held: position reset (Garden corner)
                () -> false,             // heading-only reset: not on this OpMode
                () -> gamepad1.b,        // before Start: Red
                () -> gamepad1.x,        // before Start: Blue
                gamepad1);
        registerSubsystem(localizerSubsystem);

        // Flywheel + aim + turret. The flywheel spins for gp2 RB, and for gp2 RT so a shot never waits on RB.
        shooterSubsystem = new ShooterSubsystem(hardwareMap, telemetry, localizerSubsystem, "pollenLauncherMotor",
                "pollenLauncherServo", "frontRightDriveMotor", "pollenLauncherServoVoltage");
        shooterSubsystem.setBindings(bindingManager, () -> gamepad2.right_bumper || shooting());
        shooterSubsystem.setManualVelocity(targetVelocity);   // this OpMode sets the speed by hand, not from the map
        registerSubsystem(shooterSubsystem);

        intakeSubsystem = new IntakeSubsystem(
                hardwareMap, telemetry, "intakeMotor", "leftExtenderServo", "rightExtenderServo", "wedgeServo");
        intakeSubsystem.setBindings(bindingManager,
                () -> intakeReversing() ? -intakeMotorSpeed : (intakeRunning() ? intakeMotorSpeed : 0.0),
                this::extenderOut,
                this::flowerBar,
                this::extenderInit);   // nothing held: retracted (IntakeSubsystem's default)
        registerSubsystem(intakeSubsystem);

        transferSubsystem = new TransferSubsystem(hardwareMap, "transferMotor", "pollenGateServo");
        transferSubsystem.setBindings(bindingManager,
                // Belt motor: while the intake runs, and for the whole time the flywheel is asked to spin (gp2 RB or
                // RT) - so it is already feeding balls up to the closed gate during spin-up, and keeps running once
                // the gate opens.
                () -> shooterSubsystem.isSpinning() || intakeRunning(),
                this::gateOpen);                       // Pollen gate
        // The belt runs only on the rule above: no automatic nudge when a sensor sees a ball.
        transferSubsystem.setFeedHold(() -> true);
        // Belt power: launchTransferPower while the flywheel is spinning up or shooting, intakeTransferPower while only intaking.
        // The launcher wins when both are happening.
        transferSubsystem.setFeedPower(() -> shooterSubsystem.isSpinning() ? launchTransferPower : intakeTransferPower);
        registerSubsystem(transferSubsystem);

        mecanumDriveTrainSubsystem = new MecanumDriveTrainSubsystem(
                hardwareMap, "frontLeftDriveMotor", "backLeftDriveMotor", "frontRightDriveMotor", "backRightDriveMotor");
        mecanumDriveTrainSubsystem.setBindings(bindingManager,
                () -> -gamepad1.left_stick_y,
                () -> gamepad1.left_stick_x,
                () -> gamepad1.right_stick_x,
                () -> 1,
                localizerSubsystem::getDriveHeading);   // always field-centric, alliance-adjusted
        registerSubsystem(mecanumDriveTrainSubsystem);
    }

    // gp1 Circle / B toggles this. Off at Start.
    private boolean flowerMode = false;
    private boolean prevCircle = false;
    private boolean prevTriangle = false;

    /** Flower pickup is toggled on: bar down, intake forward, extender retracted. */
    private boolean flowerBar() {
        return flowerMode;
    }

    /** gp1 RB, the Flower bar (Circle) or reverse (LT) held: extender at its retracted position. */
    private boolean extenderRetracted() {
        return gamepad1.right_bumper || flowerBar() || intakeReversing();
    }

    /** gp1 RT held, and nothing asking for retracted or extended: extender at INIT (furthest in). */
    private boolean extenderInit() {
        return gamepad1.right_trigger > triggerThreshold && !extenderRetracted() && !gamepad1.left_bumper;
    }

    /** gp1 LB held, and nothing asking for retracted: extender out. */
    private boolean extenderOut() {
        return gamepad1.left_bumper && !extenderRetracted();
    }

    /** gp1 LT held: intake in reverse. Beats the forward controls. */
    private boolean intakeReversing() {
        return gamepad1.left_trigger > triggerThreshold;
    }

    /** The intake motor runs forward while any gp1 intake control is pressed (and reverse is not). */
    private boolean intakeRunning() {
        return !intakeReversing() && (gamepad1.right_trigger > triggerThreshold || gamepad1.right_bumper
                || flowerBar() || gamepad1.left_bumper);
    }

    /** gp2 RT: shoot. */
    private boolean shooting() {
        return gamepad2.right_trigger > triggerThreshold;
    }

    // Gate latch. The gate opens the first time the flywheel reaches its target speed while gp2 RT is held, and then
    // STAYS open until RT is released. (Until Nov 29 it followed "at speed" every loop: each ball slows the wheel for
    // a moment, so the gate shut after every shot and looked like it was closing at random.)
    // gateRecloseDropTicks > 0 brings back a safety re-close: the gate shuts again if the wheel falls that many
    // ticks/s below its target, and re-opens when it is back at speed. 0 = never re-close while RT is held.
    public static double gateRecloseDropTicks = 0;
    // Dec 6: same settle time as Whole Bot Test, so shots are measured the way they are shot in a match: the wheel
    // must have been at speed this long, without a break, before the gate opens. 0 = no wait.
    public static double gateSettleSec = 0.3;
    private boolean gateLatched = false;
    private long atSpeedSinceNs = 0;   // when the wheel last entered the ready band; 0 = not at speed

    /** Run once per loop, before the subsystems update. */
    private void updateGateLatch() {
        long now = System.nanoTime();
        if (!shooterSubsystem.isAtSpeed()) atSpeedSinceNs = 0;
        else if (atSpeedSinceNs == 0) atSpeedSinceNs = now;
        boolean settled = atSpeedSinceNs != 0 && (now - atSpeedSinceNs) >= (long) (gateSettleSec * 1e9);

        if (!shooting()) {
            gateLatched = false;
        } else if (settled) {
            gateLatched = true;
        } else if (gateRecloseDropTicks > 0
                && shooterSubsystem.getCurrentVelocity() < shooterSubsystem.getTargetVelocity() - gateRecloseDropTicks) {
            gateLatched = false;
        }
    }

    /** The gate opens once the flywheel has reached its target speed, and stays open while gp2 RT is held. */
    private boolean gateOpen() {
        return gateLatched;
    }

    /** gp2 velocity adjustment, save, undo and load-from-map. */
    private void updateTuning() {
        // Dec 1: up/down is the fine step (10) and right/left the coarse one (50); it was the other way round.
        if (gamepad2.dpadUpWasPressed())    targetVelocity += fineStep;
        if (gamepad2.dpadDownWasPressed())  targetVelocity -= fineStep;
        if (gamepad2.dpadRightWasPressed()) targetVelocity += coarseStep;
        if (gamepad2.dpadLeftWasPressed())  targetVelocity -= coarseStep;
        if (gamepad2.yWasPressed()) {
            double map = shooterSubsystem.getMapVelocity();
            if (!Double.isNaN(map)) targetVelocity = Math.round(map / fineStep) * fineStep;
        }
        targetVelocity = Math.max(minVelocity, Math.min(maxVelocity, targetVelocity));
        shooterSubsystem.setManualVelocity(targetVelocity);

        if (gamepad2.aWasPressed()) saveShot();
        if (gamepad2.xWasPressed()) undoLastShot();
    }

    /** Append the current position and target velocity to the shot file. */
    private void saveShot() {
        AutoAimSubsystem aim = shooterSubsystem.getAutoAim();
        if (!aim.isAvailable()) {
            saveMessage = "NOT saved: pose unknown (pick the alliance, then hold gp1 Share in the Garden corner)";
            gamepad2.rumble(600);
            return;
        }
        if (aim.isInNoAimZone()) {
            saveMessage = "NOT saved: in the no-aim zone (centre two tile rows)";
            gamepad2.rumble(600);
            return;
        }
        java.io.File file = new java.io.File(SHOT_FILE);
        boolean isNew = !file.exists() || file.length() == 0;
        String line = String.format(java.util.Locale.US, "%.2f,%.2f,%.0f,%.0f,%.2f,%s,%s,%.2f,%.2f,%.1f,%b,%.0f,%.2f,%.2f,%s",
                aim.getShotDx(), aim.getShotDy(), targetVelocity, shooterSubsystem.getCurrentVelocity(),
                aim.getPollenDistance(), localizerSubsystem.getAlliance(), aim.getTargetCell(),
                localizerSubsystem.getX(), localizerSubsystem.getY(), Math.toDegrees(localizerSubsystem.getHeading()),
                shooterSubsystem.isTurretOnTarget(),
                // Dec 6: what the robot was using here before this retune (map x shotMapScale), the belt power,
                // the battery voltage and the time, so rows from different days and setups can be told apart.
                shooterSubsystem.getMapVelocity(), launchTransferPower, batteryVolts(),
                new java.text.SimpleDateFormat("yyyy-MM-dd HH:mm:ss", java.util.Locale.US).format(new java.util.Date()));
        try (java.io.FileWriter fw = new java.io.FileWriter(file, true)) {
            if (isNew) fw.write(SHOT_HEADER + "\n");
            fw.write(line + "\n");
            savedThisRun++;
            savedInFile = countShotsInFile();
            saveMessage = String.format(java.util.Locale.US, "SAVED shot %d in the file (%d this run): dx %.1f  dy %.1f  velocity %.0f",
                    savedInFile, savedThisRun, aim.getShotDx(), aim.getShotDy(), targetVelocity);
            gamepad2.rumble(150);
        } catch (java.io.IOException e) {
            saveMessage = "NOT saved: " + e.getMessage();
            gamepad2.rumble(600);
        }
    }

    private double batteryVolts() {
        double v = Double.NaN;
        for (com.qualcomm.robotcore.hardware.VoltageSensor vs : hardwareMap.voltageSensor) {
            double r = vs.getVoltage();
            if (r > 0 && (Double.isNaN(v) || r < v)) v = r;
        }
        return v;
    }

    /** Remove the last line of the shot file (never the header). */
    private void undoLastShot() {
        java.util.List<String> lines = new java.util.ArrayList<>();
        try (java.io.BufferedReader br = new java.io.BufferedReader(new java.io.FileReader(SHOT_FILE))) {
            String l;
            while ((l = br.readLine()) != null) if (!l.trim().isEmpty()) lines.add(l);
        } catch (java.io.IOException e) {
            saveMessage = "nothing to undo";
            return;
        }
        if (lines.size() <= 1) { saveMessage = "nothing to undo"; return; }
        String removed = lines.remove(lines.size() - 1);
        try (java.io.FileWriter fw = new java.io.FileWriter(SHOT_FILE, false)) {
            for (String l : lines) fw.write(l + "\n");
            if (savedThisRun > 0) savedThisRun--;
            savedInFile = lines.size() - 1;
            saveMessage = "UNDONE (" + savedInFile + " left in the file): " + removed;
            gamepad2.rumble(150);
        } catch (java.io.IOException e) {
            saveMessage = "undo failed: " + e.getMessage();
        }
    }

    @Override
    public void init_loop() {
        super.init_loop();
        prevCircle = gamepad1.b;   // B picks Red before Start; don't let that press toggle Flower pickup at Start
        localizerSubsystem.addTelemetry(telemetry);
    }

    @Override
    public void loop() {
        LoopProfiler.begin();
        updateGateLatch();

        // gp1 Circle / B: toggle Flower pickup on each press.
        boolean circleNow = gamepad1.b;
        if (circleNow && !prevCircle) flowerMode = !flowerMode;
        prevCircle = circleNow;

        // gp1 Triangle / Y: restart the extender servos (signal off for a moment, then on again).
        boolean triangleNow = gamepad1.y;
        if (triangleNow && !prevTriangle) intakeSubsystem.restartExtender();
        prevTriangle = triangleNow;

        updateTuning();

        telemetry.addData("TARGET VELOCITY", "%.0f ticks/s   (map says %.0f here)", targetVelocity, shooterSubsystem.getMapVelocity());
        if (savedInFile < 0) savedInFile = countShotsInFile();
        telemetry.addData("Shots in file", "%d total, %d saved this run", savedInFile, savedThisRun);
        telemetry.addLine(saveMessage);
        localizerSubsystem.addTelemetry(telemetry);
        shooterSubsystem.addTelemetry(telemetry);
        telemetry.addData("Gate", gateOpen() ? "OPEN"
                : (shooting() ? "waiting for flywheel" : "closed"));
        telemetry.addData("Intake", "%s   extender %s   Flower bar %s",
                intakeReversing() ? "REVERSE" : (intakeRunning() ? "RUNNING" : "off"),
                extenderOut() ? "OUT" : (extenderInit() ? "init" : "retracted"),
                intakeSubsystem.isWedgeDown() ? "DOWN" : (flowerMode ? "lowering" : "up"));
        if (intakeSubsystem.isExtenderRestarting()) telemetry.addLine("Extender servos restarting...");
        telemetry.addData("Transfer", transferSubsystem.getMode());
        telemetry.addLine("gp1: RT intake (init) | RB intake (retracted) | LB intake (extended) | Circle Flower pickup on/off | LT reverse | Triangle restart extender | hold Share: reset position");
        telemetry.addLine("gp2: RB spin up | RT shoot | dpad up/down +/-" + (int) fineStep + " | dpad right/left +/-" + (int) coarseStep + " | Cross SAVE | Square undo | Triangle load map value");

        LoopProfiler.mark("opmode");
        super.loop();
        LoopProfiler.end();
    }
}
