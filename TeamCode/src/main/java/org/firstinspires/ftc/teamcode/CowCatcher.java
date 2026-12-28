package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;

/**
 * Cow catcher r19f, two arms joined by the tray. The only place that holds catcher positions: the drive
 * programs and "Catcher Mount r19f" both use it.
 *
 * The arm sits straight on the servo hub, so arm degrees are servo degrees: 0 = on the down stop,
 * 87 = on the up stop.
 *
 * DOWN 0.355 and UP 0.628 are CALCULATED from the CAD and have NOT been tested on the robot.
 */
final class CowCatcher {

    // goBILDA 300 deg torque servo. Without this range the hub sends 600 to 2400 us and a position
    // step would mean fewer degrees than the numbers below assume.
    static final double PWM_MIN_US = 500;
    static final double PWM_MAX_US = 2500;
    static final double SERVO_RANGE_DEG = 300;

    // Centre is mid-swing, so a hub fitted there reaches both ends.
    static final double CENTRE_DEG = 43.5;
    static final double DOWN_DEG = 0;     // position 0.355
    static final double UP_DEG = 82;      // position 0.628. Short of the 87 stop on purpose.

    // Starting guess for the direction check only. The checked result is saved on the hub.
    static final boolean LEFT_REVERSED = true;
    static final boolean RIGHT_REVERSED = false;

    // A servo jumps at full speed to a new position. Ramping keeps the tray slow enough to stop by hand.
    static final double RAMP_DEG_PER_S = 20;

    final Side left;
    final Side right;
    private boolean holding = false;
    private boolean directionSaved = false;

    private CowCatcher(ServoImplEx l, ServoImplEx r) {
        left = new Side("Left", l, LEFT_REVERSED);
        right = new Side("Right", r, RIGHT_REVERSED);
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
    void start(double deg) {
        left.start(deg);
        right.start(deg);
        holding = true;
    }

    void release() {
        left.release();
        right.release();
        holding = false;
    }

    /**
     * For the drive programs: both arms slowly to this angle. Refused until the direction check is saved,
     * because one arm going up while the other goes down would twist the tray.
     */
    void moveBothTo(double deg) {
        if (!directionSaved) return;
        // An arm without power falls onto its down stop, so starting there gives a slow first move.
        if (!holding) start(DOWN_DEG);
        left.target = deg;
        right.target = deg;
    }

    void update(double dt) {
        if (!holding) return;
        // Capped so a slow loop cannot turn the ramp into a jump.
        double most = RAMP_DEG_PER_S * Math.min(dt, 0.1);
        left.update(most);
        right.update(most);
    }

    /** One arm, in arm degrees. */
    static final class Side {
        final String name;
        private final ServoImplEx servo;
        private boolean reversed;
        double target = CENTRE_DEG;
        private double command = CENTRE_DEG;

        private Side(String name, ServoImplEx servo, boolean reversed) {
            this.name = name;
            this.servo = servo;
            servo.setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));
            setReversed(reversed);
        }

        private void setReversed(boolean rev) {
            reversed = rev;
            servo.setDirection(rev ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        }

        private void start(double deg) {
            target = deg;
            command = deg;
            // Position before power, so the servo never wakes up at an older command.
            servo.setPosition(position());
            servo.setPwmEnable();
        }

        /** Only this servo: the controller-wide pwmDisable would also drop every other servo on the hub. */
        private void release() { servo.setPwmDisable(); }

        /** Only at centre, which is the same position in both directions, so a flip moves nothing. */
        boolean flip() {
            if (Math.abs(command - CENTRE_DEG) > 0.01 || Math.abs(target - CENTRE_DEG) > 0.01) return false;
            setReversed(!reversed);
            return true;
        }

        private void update(double most) {
            command += Range.clip(target - command, -most, most);
            servo.setPosition(position());
        }

        private double position() { return 0.5 + (command - CENTRE_DEG) / SERVO_RANGE_DEG; }

        String report() {
            return String.format("arm %.1f deg, position %.3f, %s", command, position(),
                    reversed ? "REVERSE" : "FORWARD");
        }
    }
}
