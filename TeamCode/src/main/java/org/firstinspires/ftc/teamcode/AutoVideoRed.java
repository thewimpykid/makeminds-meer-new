package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Copy of the auto in the 14906 Leviathan Robotics video (2 tips in auto): shoot the preloads from the start,
 * sweep the 4 balls along the audience wall, shoot them from the far side, empty the flower on the red wall
 * with the cow catcher, shoot those from the far side, then park. Same as the "AutoVideoRed" plan in the
 * Auto path planner. The points were measured off the video, so each one is good to about 5 in.
 *
 *   INIT   gate closed, Pinpoint set up (keep the robot still). The gate stays CLOSED the whole auto except
 *          while a shot is feeding: every loop re-sends it closed.
 *          cow catcher arms jump straight UP (full speed, HANDS OFF); locked until the direction check is saved
 *   PLAY   1. DRIVE START -> SHOOT1 (the far-side FAR1 spot mirrored to this side, so it shoots at an angle the
 *             same way), outtake spinning up. WAIT SHOOT_SETTLE_S, then SHOOT THE PRELOADS: spin the outtake up to
 *             SHOOT_RPM (P + F, same as GamepadAntiDrive), open the gate, intake/transfer at GATE_OPEN_PAUSE_POWER
 *             for GATE_OPEN_PAUSE_S, feed for PRELOAD_FEED_S, then stop outtake + intake, close the gate
 *          2. DRIVE SHOOT1 -> TURN, turning to face the balls while it is still well off the wall, then
 *             TURN -> PRE, ending lined up with the balls, intake on. Then SWEEP from PRE straight along the wall at SWEEP_SPEED_PCT %
 *             of top speed, intake on, aiming BALLS_SHIFT_IN past PICKUP so it keeps going until the corner
 *             stops it (that way it reaches the last ball). The sweep ends once the robot stops moving
 *             (less than STOPPED_IN in STOPPED_S), or after SWEEP_MAX_S.
 *          3. WAIT PICKUP_WAIT_S pressed into the corner, intake on
 *          4. DRIVE PICKUP -> FAR1 (curve, wide of the flower), intake on, outtake spinning up
 *          5. WAIT SHOOT_SETTLE_S, then SHOOT the wall balls (FAR1_FEED_S), then WAIT FAR1_EXTRA_WAIT_S
 *          6. COW CATCHER starts going DOWN (slow); DRIVE FAR1 -> FLOWER APPROACH (straight), intake on
 *          7. WAIT at the approach until the cow catcher is down
 *          8. PUSH into the flower for PUSH1_S, back off, WAIT BACKOFF_WAIT_S, PUSH again for PUSH2_S. Intake on.
 *             Both pushes aim CATCHER_SHIFT_IN deeper than PUSH1_X / PUSH2_X, so the cow catcher gets all the way in.
 *          9. COW CATCHER starts going UP (slow); back off; DRIVE -> FAR2, intake on, outtake spinning up
 *         10. WAIT until the cow catcher is up and SHOOT_SETTLE_S, then SHOOT the flower balls (FAR2_FEED_S)
 *         11. DRIVE FAR2 -> END, then hold the end
 *
 * Every path runs at full Pedro speed, with no time limit, except the sweep into the wall balls (slower, and it
 * ends when the robot stops moving or after SWEEP_MAX_S) and the two flower pushes (timed, PUSH1_S / PUSH2_S).
 * Those three aim past the wall or into the flower on purpose, so they can never reach their end point.
 *
 * Robot facts (servo/mechanism directions, gate angles, F, P) come from GamepadAntiDrive; cow catcher positions
 * and speed come from CowCatcher. Driving uses Pedro: drive motors, Pinpoint and the Foresight tuning all come
 * from pedro/Constants.
 */
@Autonomous(name = "AutoVideoRed", group = "Auto")
public class AutoVideoRed extends LinearOpMode {

    // ================= CONFIGURE HERE =================

    // ---- shooting ----
    static final double SHOOT_RPM = 2300;
    static final double RPM_TOLERANCE = 50;          // "at speed" = within this many RPM of SHOOT_RPM
    static final double SPIN_UP_TIMEOUT_S = 3.0;     // shoot anyway if not at speed by then
    static final double GATE_OPEN_PAUSE_S = 0.5;     // intake/transfer pause right after the gate opens
    static final double GATE_OPEN_PAUSE_POWER = 0.0; // intake/transfer power during that pause
    static final double FEED_POWER = 1.0;            // intake/transfer power while feeding
    static final double PRELOAD_FEED_S = 1.0;        // feeding time, preloads (from the start)
    static final double FAR1_FEED_S = 1.5;           // feeding time, the 4 wall balls (from FAR1)
    static final double FAR2_FEED_S = 1.5;           // feeding time, the flower balls (from FAR2)

    // ---- first pickup (the 4 balls at the audience wall) ----
    static final double SWEEP_SPEED_PCT = 30;        // % of top speed for the sweep into the balls (30 = about 22 in/s)
    static final double BALLS_SHIFT_IN = 6;          // the sweep aims this far past PICKUP_X, so the corner stops it
    static final double STOPPED_IN = 0.5;            // the sweep is done once the robot moves less than this...
    static final double STOPPED_S = 0.25;            // ...in this long (it is pressed into the corner)
    static final double SWEEP_MAX_S = 3.0;           // the sweep ends after this no matter what

    // ---- waits ----
    static final double PICKUP_WAIT_S = 0.5;         // stay pressed into the corner, intake on (the video robot: ~0.5 s)
    static final double SHOOT_SETTLE_S = 0.3;        // sit still at each far shooting spot before opening the gate
    static final double FAR1_EXTRA_WAIT_S = 0;       // extra sit at FAR1 after shooting (the video robot sits ~4 s more)
    static final double INTAKE_POWER = 1.0;          // intake/transfer power while picking up and driving

    // ---- flower (cow catcher) ----
    static final double PUSH1_S = 1.4;               // first push into the flower (the video robot: ~1.4 s)
    static final double BACKOFF_WAIT_S = 0.3;        // backed off between the two pushes
    static final double PUSH2_S = 1.0;               // second push into the flower (the video robot: ~1 s)
    static final double CATCHER_SHIFT_IN = 7;        // both pushes aim this much deeper than PUSH1_X / PUSH2_X
    static final boolean CATCHER_UP_BEFORE_SHOT = true; // wait at FAR2 until the cow catcher is up, so it can't block the shot

    // ---- points (Pedro field coordinates: inches, heading in degrees) ----
    static final double START_X = 56,  START_Y = 8,   START_HEADING = 90;   // the preloads are shot from here
    static final double SHOOT1_X = 48, SHOOT1_Y = 14, SHOOT1_HEADING = 75; // preload shot: FAR1 mirrored, aims at the audience cell
    static final double TURN_X = 40,   TURN_Y = 14;                         // turns to face the balls by here (off the wall)
    static final double PRE_X = 34;                                         // slow down here, facing the balls (y = PICKUP_Y)
    static final double PICKUP_X = 9,  PICKUP_Y = 8,  PICKUP_HEADING = 180; // front at the red wall, left side ~1.5 in off the audience wall
    static final double FAR1_MID_X = 32, FAR1_MID_Y = 44;                   // curve to FAR1: 6 in wide of the red-wall flower, 9 in off the centre structure
    static final double FAR1_X = 30,   FAR1_Y = 127,  FAR1_HEADING = 305;   // far shot for the wall balls: same spot as FAR2, 12 in clear of the far-wall flower
    static final double FLOWER_Y = 48, FLOWER_HEADING = 180;                // the flower on the red wall (y of its middle)
    static final double APPROACH_X = 26;                                    // stop here, catcher goes down, back off to here
    static final double PUSH1_X = 18;                                       // first push (robot centre)
    static final double PUSH2_X = 17;                                       // second push, 1 in deeper
    static final double FAR2_X = 30,   FAR2_Y = 127,  FAR2_HEADING = 305;   // far shooting spot for the flower balls
    static final double END_X = 9,     END_Y = 102,   END_HEADING = 180;    // where the auto finishes
    // FAR1 and FAR2 headings aim at the hive's far cell. PRE and PICKUP are the robot's CENTRE.
    // The 4 balls sit against the audience wall from the corner out to about x 13. If the sweep pushes them
    // along the wall instead of taking them in, lower PICKUP_Y 1 in at a time; if it scrapes the wall, raise it.
    // If the sweep stops short of the last ball, raise BALLS_SHIFT_IN 1 in at a time.
    // If the cow catcher doesn't get far enough into the flower, raise CATCHER_SHIFT_IN 1 in at a time.
    // On every path the heading turns smoothly from the first point's heading to the last point's heading.

    // ===================================================

    private DcMotor intake, transfer;
    private DcMotorEx shooterA;
    private DcMotor shooterB;
    private Servo gate;
    private Follower follower;
    private CowCatcher catcher;   // null when the servos are not in the robot configuration
    private boolean shooterFaulted = false;
    private boolean gateOpen = false;   // true only inside shoot(); every loop sends the gate to match
    private String step = "INIT";

    @Override
    public void runOpMode() {
        intake = motor(HardwareNames.INTAKE, GamepadAntiDrive.INTAKE_REVERSED);
        transfer = motor(HardwareNames.TRANSFER, GamepadAntiDrive.TRANSFER_REVERSED);
        shooterA = (DcMotorEx) motor(HardwareNames.SHOOTER_A, GamepadAntiDrive.SHOOTER_A_REVERSED);
        shooterB = motor(HardwareNames.SHOOTER_B, GamepadAntiDrive.SHOOTER_B_REVERSED);
        // BRAKE: at 0 power the flywheel stops instead of coasting, so a ball that gets past the gate isn't launched
        shooterA.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooterB.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooterA.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterA.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        gate = hardwareMap.get(Servo.class, HardwareNames.GATE_SERVO);
        if (gate instanceof PwmControl) {
            ((PwmControl) gate).setPwmRange(new PwmControl.PwmRange(GamepadAntiDrive.GATE_PWM_MIN_US, GamepadAntiDrive.GATE_PWM_MAX_US));
        }
        gate.setDirection(GamepadAntiDrive.GATE_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        closeGate();

        catcher = CowCatcher.find(hardwareMap);

        PoseFactory degrees = PoseFactory.degrees();
        Pose start = degrees.of(START_X, START_Y, START_HEADING);
        Pose shoot1 = degrees.of(SHOOT1_X, SHOOT1_Y, SHOOT1_HEADING);
        Pose turn = degrees.of(TURN_X, TURN_Y, PICKUP_HEADING);
        Pose pre = degrees.of(PRE_X, PICKUP_Y, PICKUP_HEADING);
        Pose pickup = degrees.of(PICKUP_X, PICKUP_Y, PICKUP_HEADING);
        Pose sweepAim = degrees.of(PICKUP_X - BALLS_SHIFT_IN, PICKUP_Y, PICKUP_HEADING);   // past the wall: the corner stops it
        Pose far1Mid = degrees.of(FAR1_MID_X, FAR1_MID_Y, 0);
        Pose far1 = degrees.of(FAR1_X, FAR1_Y, FAR1_HEADING);
        Pose approach = degrees.of(APPROACH_X, FLOWER_Y, FLOWER_HEADING);
        Pose push1Spot = degrees.of(PUSH1_X - CATCHER_SHIFT_IN, FLOWER_Y, FLOWER_HEADING);   // aims into the flower
        Pose push2Spot = degrees.of(PUSH2_X - CATCHER_SHIFT_IN, FLOWER_Y, FLOWER_HEADING);
        Pose far2 = degrees.of(FAR2_X, FAR2_Y, FAR2_HEADING);
        Pose finish = degrees.of(END_X, END_Y, END_HEADING);

        Path toShoot1 = Paths.line(start, shoot1).linear(start, shoot1);
        Path toTurn = Paths.line(shoot1, turn).linear(shoot1, turn);
        Path toPre = Paths.line(turn, pre).linear(turn, pre);
        Path sweep = Paths.line(pre, sweepAim).linear(pre, sweepAim)
                .with(Constants.foresightConfig.maxPathSpeed.at(SWEEP_SPEED_PCT / 100.0));   // slower on this path only
        Path toFar1 = Paths.curve(pickup, far1Mid, far1).linear(pickup, far1);
        Path toFlower = Paths.line(far1, approach).linear(far1, approach);
        Path push1 = Paths.line(approach, push1Spot).linear(approach, push1Spot);
        Path back1 = Paths.line(push1Spot, approach).linear(push1Spot, approach);
        Path push2 = Paths.line(approach, push2Spot).linear(approach, push2Spot);
        Path back2 = Paths.line(push2Spot, approach).linear(push2Spot, approach);
        Path toFar2 = Paths.line(approach, far2).linear(approach, far2);
        Path toEnd = Paths.line(far2, finish).linear(far2, finish);

        follower = Constants.create(hardwareMap);          // drive motors + Pinpoint + Foresight
        follower.setPose(start);

        CowCatcher.raiseUntilStart(this, catcher, "AutoVideoRed ready: gate closed. Press PLAY.");
        follower.setPose(start);

        // 1. to the angled shooting spot, outtake spinning up, settle, shoot the preloads
        drive("1 driving to the first shooting spot", toShoot1, 0, true);
        sitStill("1 settling", SHOOT_SETTLE_S, 0, true);
        shoot("1 preload shot", PRELOAD_FEED_S);

        // 2. turn to face the balls off the wall, line up at PRE, then sweep along the wall into the corner, intake on
        drive("2 turning to face the wall balls", toTurn, INTAKE_POWER, false);
        drive("2 driving to the wall balls", toPre, INTAKE_POWER, false);
        driveUntilStopped("2 sweeping up the wall balls", sweep, INTAKE_POWER, false, SWEEP_MAX_S);

        // 3. stay pressed into the corner (Pedro keeps aiming past the wall) so all 4 balls get in
        sitStill("3 picking up", PICKUP_WAIT_S, INTAKE_POWER, false);

        // 4. to the far shooting spot, intake on, outtake spinning up on the way
        drive("4 driving to FAR1", toFar1, INTAKE_POWER, true);

        // 5. settle, then shoot the wall balls
        sitStill("5 settling", SHOOT_SETTLE_S, INTAKE_POWER, true);
        setFeed(0);
        shoot("5 wall-ball shot", FAR1_FEED_S);
        sitStill("5 extra wait", FAR1_EXTRA_WAIT_S, 0, false);

        // 6. cow catcher down (slow) while driving to the flower
        if (catcher != null) catcher.moveDown();
        drive("6 driving to the flower, catcher going down", toFlower, INTAKE_POWER, false);

        // 7. wait for the cow catcher to finish going down
        waitForCatcher("7 waiting for the catcher to go down", INTAKE_POWER, false);

        // 8. push into the flower twice, intake on
        push("8 flower push 1", push1, PUSH1_S);
        drive("8 backing off", back1, INTAKE_POWER, false);
        sitStill("8 backed off", BACKOFF_WAIT_S, INTAKE_POWER, false);
        push("8 flower push 2", push2, PUSH2_S);

        // 9. cow catcher up (slow), back off, drive to the far shooting spot, outtake spinning up
        if (catcher != null) catcher.moveUp();
        drive("9 backing off, catcher going up", back2, INTAKE_POWER, false);
        drive("9 driving to FAR2", toFar2, INTAKE_POWER, true);

        // 10. wait for the cow catcher to be up, settle, then shoot the flower balls
        if (CATCHER_UP_BEFORE_SHOT) waitForCatcher("10 waiting for the catcher to go up", INTAKE_POWER, true);
        sitStill("10 settling", SHOOT_SETTLE_S, INTAKE_POWER, true);
        setFeed(0);
        shoot("10 flower-ball shot", FAR2_FEED_S);

        // 11. park and hold it until the auto ends
        drive("11 parking", toEnd, 0, false);
        step = "DONE, holding the end point";
        while (opModeIsActive()) {
            updateRobot();
            showPath();
        }
    }

    /** Every loop: path following, and the catcher ramp. */
    private void updateRobot() {
        follower.update();
        PoseStorage.save(follower.pose());
        if (gateOpen) openGate(); else closeGate();   // re-sent every loop: closed unless shooting
        if (catcher != null) catcher.update();
    }

    /**
     * Shooting sequence, used for every shot:
     * spin up -> open gate + pause intake -> feed for feedTimeS -> stop outtake + intake, close gate.
     */
    private void shoot(String name, double feedTimeS) {
        step = name + ": spin up";
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < SPIN_UP_TIMEOUT_S && !shooterFaulted) {
            updateRobot();
            double rpm = updateShooter(true);
            if (Math.abs(SHOOT_RPM - rpm) <= RPM_TOLERANCE) break;
            show();
        }

        step = name + ": gate open, intake paused";
        gateOpen = true;
        openGate();
        timer.reset();
        while (opModeIsActive() && timer.seconds() < GATE_OPEN_PAUSE_S) {
            updateRobot();
            updateShooter(true);
            setFeed(GATE_OPEN_PAUSE_POWER);
            show();
        }

        step = name + ": shooting";
        timer.reset();
        while (opModeIsActive() && timer.seconds() < feedTimeS) {
            updateRobot();
            updateShooter(true);
            setFeed(FEED_POWER);
            show();
        }

        step = name + ": stop outtake + intake";
        updateShooter(false);
        setFeed(0);
        gateOpen = false;
        closeGate();
    }

    /** Follows a path to its end (no time limit). Intake/transfer at intakePower; outtake on or off the whole way. */
    private void drive(String name, Path path, double intakePower, boolean outtakeOn) {
        step = name;
        follower.follow(path);
        while (opModeIsActive()) {
            updateRobot();
            updateShooter(outtakeOn);
            setFeed(intakePower);
            showPath();
            if (follower.atParametricEnd()) break;
        }
    }

    /**
     * Like drive(), but also ends once the robot stops moving (less than STOPPED_IN in STOPPED_S: it is pressed into
     * the corner), or after maxSeconds. Only for the sweep, which aims past the wall on purpose.
     */
    private void driveUntilStopped(String name, Path path, double intakePower, boolean outtakeOn, double maxSeconds) {
        step = name;
        follower.follow(path);
        ElapsedTime timer = new ElapsedTime(), window = new ElapsedTime();
        Pose last = null;   // where it was one window ago; none during the first window, while it gets going
        while (opModeIsActive() && timer.seconds() < maxSeconds) {
            updateRobot();
            updateShooter(outtakeOn);
            setFeed(intakePower);
            showPath();
            if (follower.atParametricEnd()) break;
            if (window.seconds() >= STOPPED_S) {
                Pose now = follower.pose();
                if (last != null && Math.hypot(now.x() - last.x(), now.y() - last.y()) < STOPPED_IN) break;
                last = now;
                window.reset();
            }
        }
    }

    /**
     * Drives into the flower for exactly `seconds`, intake on. Timed on purpose: the flower can stop the robot
     * before the push point, and then the path would never reach its end.
     */
    private void push(String name, Path path, double seconds) {
        step = name;
        follower.follow(path);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            updateRobot();
            updateShooter(false);
            setFeed(INTAKE_POWER);
            showPath();
        }
    }

    /** Sits still (Pedro holds the last point) for seconds, with the intake and outtake set as given. */
    private void sitStill(String name, double seconds, double intakePower, boolean outtakeOn) {
        step = name;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            updateRobot();
            updateShooter(outtakeOn);
            setFeed(intakePower);
            showPath();
        }
    }

    /** Sits still until the cow catcher has finished moving. Goes on right away if it isn't in the configuration. */
    private void waitForCatcher(String name, double intakePower, boolean outtakeOn) {
        step = name;
        while (opModeIsActive() && catcher != null && catcher.isMoving()) {
            updateRobot();
            updateShooter(outtakeOn);
            setFeed(intakePower);
            showPath();
        }
    }

    /** P + F speed control on shooterA's encoder; both shooter motors get the same power. Returns measured RPM. */
    private double updateShooter(boolean on) {
        double rpm = shooterA.getVelocity() * 60.0 / GamepadAntiDrive.SHOOTER_TICKS_PER_REV;
        double power = 0;
        if (on && !shooterFaulted) {
            power = GamepadAntiDrive.OUTTAKE_F * SHOOT_RPM + GamepadAntiDrive.OUTTAKE_P * (SHOOT_RPM - rpm);
            power = Math.max(0.0, Math.min(1.0, power));
            if (rpm < GamepadAntiDrive.SHOOTER_BACKWARDS_RPM) {
                shooterFaulted = true;
                power = 0;
            }
        }
        shooterA.setPower(power);
        shooterB.setPower(power);
        telemetry.addData("Outtake RPM", "%.0f / %.0f, power %.2f", rpm, SHOOT_RPM, power);
        return rpm;
    }

    private void showPath() {
        Pose pose = follower.pose();
        telemetry.addData("Pose (in, deg)", "x %.1f, y %.1f, heading %.1f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Path", "%.0f%% done, %.1f in left", 100 * follower.completion(), follower.remainingDistance());
        show();
    }

    private void setFeed(double power) {
        intake.setPower(power);
        transfer.setPower(power);
    }

    private void openGate() {
        gate.setPosition(GamepadAntiDrive.degToPosition(GamepadAntiDrive.GATE_OPEN_DEG));
    }

    private void closeGate() {
        gate.setPosition(GamepadAntiDrive.degToPosition(GamepadAntiDrive.GATE_CLOSED_DEG));
    }

    private void show() {
        telemetry.addData("Step", step);
        if (catcher != null) telemetry.addData("Catcher", catcher.right.report());
        if (shooterFaulted) telemetry.addLine("OUTTAKE STOPPED: encoder reads backwards");
        telemetry.update();
    }

    private DcMotor motor(String name, boolean reversed) {
        DcMotor m = hardwareMap.get(DcMotor.class, name);
        m.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return m;
    }
}
