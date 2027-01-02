package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;

/**
 * RIGHT SERVO ONLY for now: the left servo is not working and stays limp (LEFT_ENABLED). The right one uses the
 * positions measured on the robot with "Cowcatcher Tuner" (RIGHT_UP_POS, RIGHT_DOWN_POS), not the CAD angles.
 *
 * Cow catcher r19f, two arms joined by the tray. The only place that holds catcher positions: the drive
 * programs, the autos and "Catcher Mount r19f" all use it.
 *
 * The arm sits straight on the servo hub, so arm degrees are servo degrees: 0 = on the down stop,
 * 87 = on the up stop.
 *
 * DOWN 0.355 and UP 0.638 are CALCULATED from the CAD and have NOT been tested on the robot.
 */
final class CowCatcher {

    // Set to true once the left servo works again. Its positions below are still the untested CAD ones.
    static final boolean LEFT_ENABLED = false;

    // Measured on the robot 12/30. Only valid with the tuner's PWM range and with the right servo FORWARD.
    static final double RIGHT_UP_POS = 0.0;
    static final double RIGHT_DOWN_POS = 0.345;
    static final double TUNER_PWM_MIN_US = 600;
    static final double TUNER_PWM_MAX_US = 2400;

    // goBILDA 300 deg torque servo. Without this range the hub sends 600 to 2400 us and a position
    // step would mean fewer degrees than the numbers below assume.
    static final double PWM_MIN_US = 500;
    static final double PWM_MAX_US = 2500;
    static final double SERVO_RANGE_DEG = 300;

    // Centre is mid-swing, so a hub fitted there reaches both ends.
    static final double CENTRE_DEG = 43.5;
    static final double DOWN_DEG = 0;     // position 0.355

    // UP, position 0.638. The robot only fits the 18 in start box from about 83 deg up (CAD), and on the 87
    // stop the servo would stall. Each side has its own number because each servo hub can sit up to 2 deg off:
    // find the real stop with "Catcher Mount r19f" and put the angle 2 deg below it here.
    static final double LEFT_UP_DEG = 85;
    static final double RIGHT_UP_DEG = 85;

    // Do the arms stay up when the servos lose power (every time an OpMode ends)? NOT TESTED on the robot.
    // Set to false if they fall: the next slow move then starts from DOWN.
    static final boolean STAY_UP_WITHOUT_POWER = true;
    // After this long somebody has probably moved the arms by hand, so the old angle is worth nothing.
    static final double REMEMBER_S = 120;

    // Starting guess for the direction check only. The checked result is saved on the hub.
    static final boolean LEFT_REVERSED = true;
    static final boolean RIGHT_REVERSED = false;

    // A servo jumps at full speed to a new position. Ramping keeps the tray slow enough to stop by hand.
    static final double RAMP_DEG_PER_S = 20;

    // The servos report no position. Static, so that the TeleOp knows where the auto left the arms.
    private static double lastLeftDeg, lastRightDeg;
    private static ElapsedTime sinceLast = null;

    final Side left;
    final Side right;
    private final ElapsedTime clock = new ElapsedTime();
    private boolean holding = false;
    private boolean directionSaved = false;

    private CowCatcher(ServoImplEx l, ServoImplEx r) {
        left = new Side("Left", l, LEFT_REVERSED, LEFT_ENABLED, false);
        right = new Side("Right", r, RIGHT_REVERSED, true, true);
        if (!LEFT_ENABLED) {
            // One arm with a measured direction: there is no second arm to turn against it.
            directionSaved = true;
            return;
        }
        String[] saved = ReadWriteFile.readFile(directionFile()).trim().split(" ");
        if (saved.length == 2 && isDirection(saved[0]) && isDirection(saved[1])) {
            left.setReversed(saved[0].equals("REVERSE"));
            right.setReversed(saved[1].equals("REVERSE"));
            directionSaved = true;
        }
    }

    /** Null when either name is missing from the robot configuration: driving must work without a catcher. */
    static CowCatcher find(HardwareMap map) {
        ServoImplEx l = map.tryGet(ServoImplEx.class, HardwareNames.CATCHER_LEFT);
        ServoImplEx r = map.tryGet(ServoImplEx.class, HardwareNames.CATCHER_RIGHT);
        return l == null || r == null ? null : new CowCatcher(l, r);
    }

    // On the hub and not in the code, so the drive programs work right after the check, without a new build.
    private static File directionFile() {
        return AppUtil.getInstance().getSettingsFile("cowCatcherDirections.txt");
    }

    private static boolean isDirection(String s) { return s.equals("REVERSE") || s.equals("FORWARD"); }

    boolean isHolding() { return holding; }

    /** True once someone has confirmed on this robot that both arms turn the same way. */
    boolean isDirectionSaved() { return directionSaved; }

    void saveDirection() {
        ReadWriteFile.writeFile(directionFile(), word(left) + " " + word(right));
        directionSaved = true;
    }

    /** After a flip the old result is wrong, and a drive program must not use it. */
    void forgetDirection() {
        ReadWriteFile.writeFile(directionFile(), "");
        directionSaved = false;
    }

    private static String word(Side s) { return s.reversed ? "REVERSE" : "FORWARD"; }

    /** Powers the servos at this angle. They report no position, so this first move is NOT slow. */
    void start(double deg) { start(deg, deg); }

    private void start(double leftDeg, double rightDeg) {
        left.start(leftDeg);
        right.start(rightDeg);
        holding = true;
        clock.reset();
        remember();
    }

    private void remember() {
        lastLeftDeg = left.command;
        lastRightDeg = right.command;
        sinceLast = new ElapsedTime();
    }

    void release() {
        left.release();
        right.release();
        holding = false;
        sinceLast = null;
    }

    void moveDown() { moveTo(DOWN_DEG, DOWN_DEG); }

    void moveUp() { moveTo(LEFT_UP_DEG, RIGHT_UP_DEG); }

    /**
     * For the autos' INIT: powers the arms straight at UP. NOT slow (full servo speed), but it never drops the
     * arms to DOWN first, which the slow moveUp() does when it doesn't know where they are. Same direction lock.
     */
    void jumpUp() {
        if (!directionSaved) return;
        start(LEFT_UP_DEG, RIGHT_UP_DEG);
    }

    /**
     * For the drive programs and autos: both arms slowly to these angles. Refused until the direction check is
     * saved, because one arm going up while the other goes down would twist the tray.
     */
    private void moveTo(double leftDeg, double rightDeg) {
        if (!directionSaved) return;
        if (!holding) {
            // The ramp must start where the arms really are, or the first move is a jump.
            if (rememberedAngleCounts()) start(lastLeftDeg, lastRightDeg);
            else start(DOWN_DEG);
        }
        left.target = leftDeg;
        right.target = rightDeg;
    }

    private static boolean rememberedAngleCounts() {
        return STAY_UP_WITHOUT_POWER && sinceLast != null && sinceLast.seconds() < REMEMBER_S;
    }

    /**
     * For the autos, instead of waitForStart(): jumps the arms straight UP at the start of INIT (full speed, no
     * drop to DOWN first), because with the arms down the robot is longer than 18 in (R102, R103.B). Never in a
     * TeleOp: its INIT falls between auto and teleop, where powered movement is a foul (G403).
     */
    static void raiseUntilStart(LinearOpMode auto, CowCatcher catcher, String readyLine) {
        if (catcher != null) catcher.jumpUp();
        while (auto.opModeInInit()) {
            if (catcher != null) catcher.update();
            auto.telemetry.addLine(readyLine);
            auto.telemetry.addData("Catcher", catcher == null ? "not in the robot configuration"
                    : !catcher.directionSaved ? "LOCKED, arms stay DOWN: run Catcher Mount r19f first"
                    : catcher.isMoving() ? "GOING UP, HANDS OFF" : "UP, holding");
            auto.telemetry.update();
            auto.sleep(20);
        }
        auto.waitForStart();
    }

    boolean isMoving() { return holding && (left.isMoving() || right.isMoving()); }

    /** Call every loop: moves the arms on by the time since the last call. */
    void update() {
        double dt = clock.seconds();
        clock.reset();
        if (!holding) return;
        // Capped so a slow loop cannot turn the ramp into a jump.
        double most = RAMP_DEG_PER_S * Math.min(dt, 0.1);
        left.update(most);
        right.update(most);
        remember();
    }

    /** One arm, in arm degrees. */
    static final class Side {
        final String name;
        private final ServoImplEx servo;
        private final boolean enabled;    // false: never powered
        private final boolean measured;   // true: tuner positions instead of CAD angles
        private boolean reversed;
        double target = CENTRE_DEG;
        private double command = CENTRE_DEG;

        private Side(String name, ServoImplEx servo, boolean reversed, boolean enabled, boolean measured) {
            this.name = name;
            this.servo = servo;
            this.enabled = enabled;
            this.measured = measured;
            servo.setPwmRange(measured ? new PwmControl.PwmRange(TUNER_PWM_MIN_US, TUNER_PWM_MAX_US)
                    : new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));
            setReversed(reversed);
            if (!enabled) servo.setPwmDisable();
        }

        private void setReversed(boolean rev) {
            reversed = rev;
            servo.setDirection(rev ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        }

        private void start(double deg) {
            target = deg;
            command = deg;
            if (!enabled) return;
            // Position before power, so the servo never wakes up at an older command.
            servo.setPosition(position());
            servo.setPwmEnable();
        }

        /** Only this servo: the controller-wide pwmDisable would also drop every other servo on the hub. */
        private void release() { servo.setPwmDisable(); }

        /** Only at centre, which is the same position in both directions, so a flip moves nothing. */
        boolean flip() {
            if (measured) return false;   // its direction is part of the measurement
            if (Math.abs(command - CENTRE_DEG) > 0.01 || Math.abs(target - CENTRE_DEG) > 0.01) return false;
            setReversed(!reversed);
            return true;
        }

        private void update(double most) {
            command += Range.clip(target - command, -most, most);
            if (enabled) servo.setPosition(position());
        }

        private boolean isMoving() { return enabled && Math.abs(target - command) > 0.01; }

        private double position() {
            if (measured) {
                double up = (command - DOWN_DEG) / (RIGHT_UP_DEG - DOWN_DEG);   // 0 = down, 1 = up
                return Range.clip(RIGHT_DOWN_POS + up * (RIGHT_UP_POS - RIGHT_DOWN_POS), 0, 1);
            }
            return 0.5 + (command - CENTRE_DEG) / SERVO_RANGE_DEG;
        }

        String report() {
            if (!enabled) return "OFF (limp)";
            return String.format("arm %.1f deg, position %.3f, %s", command, position(),
                    reversed ? "REVERSE" : "FORWARD");
        }
    }
}
