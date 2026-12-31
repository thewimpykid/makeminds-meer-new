package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/**
 * Finds the positions for the cowcatcher servos, "catcherLeft" and "catcherRight". Only moves those two.
 * Each servo has its own position, so you can tune them one at a time or together.
 *
 *   X                     switch mode: LEFT only -> RIGHT only -> BOTH -> LEFT only ...
 *                         (in LEFT only / RIGHT only, the other servo goes limp so the two can't fight)
 *   D-pad up / down       move the selected servo(s) +/- SMALL_STEP
 *   Right / left bumper   move the selected servo(s) +/- BIG_STEP
 *   A                     selected servo(s) to their saved UP position
 *   B                     selected servo(s) to their saved DOWN position
 *   Hold RIGHT TRIGGER + A   SAVE where the selected servo(s) are now as UP
 *   Hold RIGHT TRIGGER + B   SAVE where the selected servo(s) are now as DOWN
 *   Y                     go LIMP (power off both); any move button turns the selected servo(s) back on
 *
 * While CowCatcher.LEFT_ENABLED is false, the left servo stays limp: the mode is RIGHT only and X does nothing.
 *
 * The servos are OFF (limp) through INIT and after PLAY, until you press a move button.
 * The first press only turns a servo on: it jumps to START_POSITION at full speed. Later presses step it.
 * After Y (limp), the next press turns it back on at its last position.
 * Saves go to a file on the Control Hub (see CowcatcherPositions), so they stay after restarts and
 * redeploys, and saving one servo never changes the other one's numbers. No need to type anything in.
 */
@TeleOp(name = "Cowcatcher Tuner", group = "Tuning")
public class CowcatcherTuner extends LinearOpMode {

    // ================= CONFIGURE HERE =================
    static final double START_POSITION = 0.5;      // where the FIRST press sends a servo (0.5 = middle of travel)
    static final double SAVE_TRIGGER = 0.5;        // how far to press the right trigger for a save
    static final boolean LEFT_REVERSED = true;     // the servos are inverted, so one of them is reversed
    static final boolean RIGHT_REVERSED = false;
    static final double SMALL_STEP = 0.01;
    static final double BIG_STEP = 0.05;
    // ===================================================

    private enum Mode { LEFT, RIGHT, BOTH }

    @Override
    public void runOpMode() {
        ServoImplEx left = hardwareMap.get(ServoImplEx.class, HardwareNames.CATCHER_LEFT);
        ServoImplEx right = hardwareMap.get(ServoImplEx.class, HardwareNames.CATCHER_RIGHT);
        left.setDirection(LEFT_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        right.setDirection(RIGHT_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        // Same range as CowCatcher uses for these numbers, whatever program ran before this one.
        PwmControl.PwmRange range =
                new PwmControl.PwmRange(CowCatcher.TUNER_PWM_MIN_US, CowCatcher.TUNER_PWM_MAX_US);
        left.setPwmRange(range);
        right.setPwmRange(range);
        left.setPwmDisable();   // both start limp; nothing is sent until a button press
        right.setPwmDisable();
        CowcatcherPositions saved = CowcatcherPositions.load();

        while (opModeInInit()) {
            telemetry.addLine("Cowcatcher Tuner: both servos are OFF (limp).");
            telemetry.addLine(CowCatcher.LEFT_ENABLED ? "Starts in LEFT only mode. X switches LEFT / RIGHT / BOTH."
                    : "RIGHT servo only. The left servo is turned off in the code.");
            telemetry.addLine("The first move press sends the servo to " + START_POSITION + ". Clear the arms' path.");
            telemetry.addData("Saved positions", saved.fromFile ? "loaded from the robot" : "none yet (using 0.5)");
            telemetry.update();
        }

        Mode mode = CowCatcher.LEFT_ENABLED ? Mode.LEFT : Mode.RIGHT;
        double leftPos = START_POSITION, rightPos = START_POSITION;
        boolean leftOn = false, rightOn = false;
        boolean lastUp = false, lastDown = false, lastRb = false, lastLb = false, lastX = false, lastA = false, lastB = false;
        String saveMsg = "";

        while (opModeIsActive()) {
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            boolean rb = gamepad1.right_bumper, lb = gamepad1.left_bumper, x = gamepad1.x;

            if (CowCatcher.LEFT_ENABLED && x && !lastX) {
                mode = mode == Mode.LEFT ? Mode.RIGHT : mode == Mode.RIGHT ? Mode.BOTH : Mode.LEFT;
                // in a single-servo mode, the other one goes limp so the two can't fight
                if (mode == Mode.LEFT)  { right.setPwmDisable(); rightOn = false; }
                if (mode == Mode.RIGHT) { left.setPwmDisable();  leftOn = false; }
            }

            double step = 0;
            if (up && !lastUp)     step += SMALL_STEP;
            if (down && !lastDown) step -= SMALL_STEP;
            if (rb && !lastRb)     step += BIG_STEP;
            if (lb && !lastLb)     step -= BIG_STEP;
            boolean saving = gamepad1.right_trigger > SAVE_TRIGGER;
            boolean a = gamepad1.a && !saving, b = gamepad1.b && !saving;
            boolean saveUp = saving && gamepad1.a && !lastA, saveDown = saving && gamepad1.b && !lastB;
            boolean pressed = step != 0 || a || b;
            lastUp = up; lastDown = down; lastRb = rb; lastLb = lb; lastX = x; lastA = gamepad1.a; lastB = gamepad1.b;

            boolean doLeft = mode != Mode.RIGHT, doRight = mode != Mode.LEFT;

            // save: only the selected servo(s), and only ones that are ON (a limp servo's spot is unknown)
            if (saveUp || saveDown) {
                String which = "";
                if (doLeft && leftOn) {
                    if (saveUp) saved.leftUp = leftPos; else saved.leftDown = leftPos;
                    which += "left ";
                }
                if (doRight && rightOn) {
                    if (saveUp) saved.rightUp = rightPos; else saved.rightDown = rightPos;
                    which += "right ";
                }
                if (which.isEmpty()) saveMsg = "Nothing saved: turn the servo on first (press a move button)";
                else saveMsg = (saved.save() ? "SAVED " : "SAVE FAILED ") + which + (saveUp ? "UP" : "DOWN");
            }
            if (pressed && doLeft) {
                if (!leftOn) { left.setPwmEnable(); leftOn = true; } // turning on: holds leftPos, no step
                else if (a) leftPos = saved.leftUp;
                else if (b) leftPos = saved.leftDown;
                else leftPos += step;
            }
            if (pressed && doRight) {
                if (!rightOn) { right.setPwmEnable(); rightOn = true; } // turning on: holds rightPos, no step
                else if (a) rightPos = saved.rightUp;
                else if (b) rightPos = saved.rightDown;
                else rightPos += step;
            }
            if (gamepad1.y) {
                left.setPwmDisable();  leftOn = false;
                right.setPwmDisable(); rightOn = false;
            }

            leftPos = round(clamp(leftPos));
            rightPos = round(clamp(rightPos));
            if (leftOn) left.setPosition(leftPos);
            if (rightOn) right.setPosition(rightPos);

            telemetry.addData("Mode (X)", mode == Mode.BOTH ? "BOTH" : mode + " only");
            telemetry.addData("Left", "%.3f  %s", leftPos, leftOn ? "ON" : "OFF (limp)");
            telemetry.addData("Right", "%.3f  %s", rightPos, rightOn ? "ON" : "OFF (limp)");
            telemetry.addData("Saved left", "A = up %.3f, B = down %.3f", saved.leftUp, saved.leftDown);
            telemetry.addData("Saved right", "A = up %.3f, B = down %.3f", saved.rightUp, saved.rightDown);
            telemetry.addLine("Save: hold right trigger + A (as UP) or + B (as DOWN)");
            if (!saveMsg.isEmpty()) telemetry.addLine(saveMsg);
            telemetry.addLine("D-pad up/down: +/- " + SMALL_STEP + "   bumpers: +/- " + BIG_STEP + "   Y: limp");
            telemetry.update();
        }
    }

    private static double clamp(double v) { return Math.max(0.0, Math.min(1.0, v)); }
    private static double round(double v) { return Math.round(v * 1000) / 1000.0; }
}
