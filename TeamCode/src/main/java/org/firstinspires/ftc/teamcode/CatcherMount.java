package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Cow catcher mounting helper. Holds both catcher servos at a known spot so the brass gears can be
 * fitted with the arms in the matching pose, then lets you trim and read the real end positions.
 *
 * Mounting order (r16): servos centred and held here BEFORE the brass gears go on.
 *   1. Run this OpMode and press START. Nothing moves until you pick a pose.
 *   2. A = hold DOWN (arm on its floor stop, 0 deg). Y = hold UP (arm on its stow stop, 87 deg).
 *      X = hold CENTRE (servo 0.5, arm about 43 deg) if the end poses feel risky.
 *   3. With the servo holding, set the arm by hand on the matching stop and push the brass gear on.
 *   4. Nudge with the D-pad until the arm just touches the stop without buzzing, and copy the
 *      telemetry numbers into DOWN_* and UP_* below.
 *
 * Why trim matters: the 2:1 gears turn the servo 174 deg for the 87 deg arm swing, and one spline tooth
 * on the servo is about 14 deg (7 deg of arm). The gear will rarely land exactly, so the
 * end positions must be measured, not assumed. A servo pushing an arm into a stop stalls and heats.
 *
 * gamepad1:
 *   A / Y / X           hold DOWN / UP / CENTRE (both sides)
 *   D-pad up / down     trim the LEFT servo +/- STEP (hold to repeat)
 *   D-pad right / left  trim the RIGHT servo +/- STEP (hold to repeat)
 *   right bumper        fine steps while held
 *   B                   release both servos (stop holding, PWM off)
 */
// Disabled: its 0.21 / 0.78 are for the old 2:1 gears. On the r19f catcher (arm straight on the servo) they would
// drive the arms hard into the stops. Use "Catcher Mount r19f".
@Disabled
@TeleOp(name = "Catcher Mount", group = "Tuning")
public class CatcherMount extends LinearOpMode {

    // goBILDA 2000 Series torque servos, 300 deg over 500..2500 us (owner 12/20: not the 180 deg Proton).
    // With that PWM range, position 0..1 = 300 deg of servo. The 2:1 gears need 174 deg of servo for
    // 0..87 deg of arm = 0.58 of the range, centred on 0.5 so CENTRE is mid-swing (about 43 deg of arm).
    // Without setPwmRange the hub sends 600..2400 us, 0..1 would only cover about 270 deg, and these numbers would be off.
    static final double PWM_MIN_US = 500;
    static final double PWM_MAX_US = 2500;
    // PLACEHOLDERS until the real ends are measured with this OpMode.
    // The left servo is mirrored, so its direction is reversed and the same numbers mean the same arm pose.
    static final double DOWN_LEFT = 0.21;
    static final double DOWN_RIGHT = 0.21;
    // UP starts about 1.5 deg of arm short of the stow stop; trim up until the arm just touches.
    static final double UP_LEFT = 0.78;
    static final double UP_RIGHT = 0.78;
    static final double CENTRE = 0.5;
    // Hard trim window: about 1.5 deg of arm past each end. The torque servo stalls at about 2.1 N m, roughly
    // 4x what the printed 48T teeth were checked for, so it must never be able to drive an arm into a stop.
    // A gear seated a tooth off is fixed by re-seating it (about 7 deg of arm), not by trimming.
    static final double MIN_POS = 0.20;
    static final double MAX_POS = 0.80;

    static final boolean LEFT_REVERSED = true;   // PLACEHOLDER: flip if A sends the left arm up
    static final boolean RIGHT_REVERSED = false; // PLACEHOLDER: flip if A sends the right arm up

    static final double STEP = 0.01;
    static final double FINE_STEP = 0.002;
    static final double REPEAT_DELAY_S = 0.4;
    static final double REPEAT_EVERY_S = 0.1;

    private final ElapsedTime clock = new ElapsedTime();

    @Override
    public void runOpMode() {
        Servo left = hardwareMap.get(Servo.class, HardwareNames.CATCHER_LEFT);
        Servo right = hardwareMap.get(Servo.class, HardwareNames.CATCHER_RIGHT);
        left.setDirection(LEFT_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        right.setDirection(RIGHT_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        for (Servo sv : new Servo[] {left, right}) {
            if (sv instanceof PwmControl) {
                ((PwmControl) sv).setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));
            }
        }

        telemetry.addLine("Catcher Mount: press START, then A = DOWN, Y = UP, X = CENTRE.");
        telemetry.addLine("Servos do not move until you pick a pose.");
        telemetry.update();
        waitForStart();

        // No command yet, so the servos stay unpowered until a pose is chosen.
        double leftPos = Double.NaN;
        double rightPos = Double.NaN;
        String pose = "none (servos free)";

        Repeat lUp = new Repeat(), lDown = new Repeat(), rUp = new Repeat(), rDown = new Repeat();

        while (opModeIsActive()) {
            double t = clock.seconds();

            if (gamepad1.a) { leftPos = DOWN_LEFT; rightPos = DOWN_RIGHT; pose = "DOWN (0 deg)"; }
            if (gamepad1.y) { leftPos = UP_LEFT;   rightPos = UP_RIGHT;   pose = "UP (87 deg)"; }
            if (gamepad1.x) { leftPos = CENTRE;    rightPos = CENTRE;     pose = "CENTRE"; }

            if (gamepad1.b) {
                left.getController().pwmDisable();
                right.getController().pwmDisable();
                leftPos = Double.NaN;
                rightPos = Double.NaN;
                pose = "released (servos free)";
            }

            boolean holding = !Double.isNaN(leftPos);
            if (holding) {
                double step = gamepad1.right_bumper ? FINE_STEP : STEP;
                if (lUp.fire(gamepad1.dpad_up, t))      leftPos += step;
                if (lDown.fire(gamepad1.dpad_down, t))  leftPos -= step;
                if (rUp.fire(gamepad1.dpad_right, t))   rightPos += step;
                if (rDown.fire(gamepad1.dpad_left, t))  rightPos -= step;
                leftPos = Range.clip(leftPos, MIN_POS, MAX_POS);
                rightPos = Range.clip(rightPos, MIN_POS, MAX_POS);

                // B turns PWM off on the controller, so turn it back on for both before commanding.
                left.getController().pwmEnable();
                right.getController().pwmEnable();
                left.setPosition(leftPos);
                right.setPosition(rightPos);
            }

            telemetry.addData("Pose", pose);
            telemetry.addData("Left  position", holding ? String.format("%.3f", leftPos) : "-");
            telemetry.addData("Right position", holding ? String.format("%.3f", rightPos) : "-");
            telemetry.addLine("Copy the numbers into DOWN_*/UP_* once each arm just touches its stop.");
            telemetry.addLine("If a servo buzzes at a stop, back it off: it is stalling.");
            telemetry.update();
        }
    }

    /** Press-and-hold repeat, same feel as the PF tuner. */
    private static final class Repeat {
        private boolean wasDown = false;
        private double nextAt = 0;

        boolean fire(boolean down, double now) {
            if (!down) { wasDown = false; return false; }
            if (!wasDown) { wasDown = true; nextAt = now + REPEAT_DELAY_S; return true; }
            if (now >= nextAt) { nextAt = now + REPEAT_EVERY_S; return true; }
            return false;
        }
    }
}
