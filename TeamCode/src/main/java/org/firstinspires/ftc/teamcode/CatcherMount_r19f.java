package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Cow catcher r19f: check which way the servos turn, hold them while the hubs go on, then find the real
 * DOWN and UP ends. Positions live in CowCatcher. They are calculated, not tested on the robot.
 *
 * gamepad1:
 *   X               hold CENTRE (arm half up). Always first: every other button waits for it.
 *   D-pad up/down   jog the arms up / down, both sides together because the tray joins them
 *   LB or RB held   jog only the LEFT or only the RIGHT side
 *   left trigger    held: small steps
 *   BACK + LB / RB  that side turned the wrong way: flip its direction (only at CENTRE)
 *   LB + RB         "direction checked": saves it on the hub, unlocks the full range and A / Y here,
 *                   and unlocks the catcher buttons in the drive programs
 *   A / Y           slow move of both arms to DOWN / UP
 *   B               let go of both servos. Hold the tray first.
 *
 * Order: direction check with bare servo shafts, hubs on at CENTRE, arms on, then find the ends.
 */
// Disabled while CowCatcher runs the right servo only, on positions measured with "Cowcatcher Tuner": the centre,
// flip and limits here are for the CAD angles. Enable it again together with CowCatcher.LEFT_ENABLED.
@Disabled
@TeleOp(name = "Catcher Mount r19f", group = "Tuning")
public class CatcherMount_r19f extends LinearOpMode {

    // D-pad limit only, Y goes to UP. The hub can land up to 2 deg off (25 teeth), so the 87 stop can be
    // anywhere from 85 to 89 here, and it must be reachable to be found.
    static final double MAX_DEG = 89;
    // Below 0 the hub screws run free in the arm slots (10.5 deg), so a little past DOWN is harmless.
    static final double MIN_DEG = -6;
    // Until the direction is checked, "up" may really be "down". 15 deg shows it and hits nothing.
    static final double UNCHECKED_DEG = 15;

    static final double STEP_DEG = 1.5;
    static final double FINE_STEP_DEG = 0.5;
    static final double REPEAT_DELAY_S = 0.4;
    static final double REPEAT_EVERY_S = 0.1;

    // Asked again on every run, even with a saved result: this program is used when servos were just changed.
    private boolean checked = false;

    @Override
    public void runOpMode() {
        CowCatcher catcher = CowCatcher.find(hardwareMap);
        if (catcher == null) {
            telemetry.addLine("Servos not found. Add catcherLeft and catcherRight to the ACTIVE robot configuration.");
            telemetry.update();
            waitForStart();
            return;
        }

        telemetry.addLine("Catcher Mount r19f. Press START, then X = CENTRE.");
        telemetry.addLine("Arms already on? Hold the tray HALF UP before X: the servos jump there.");
        telemetry.update();
        waitForStart();

        ElapsedTime clock = new ElapsedTime();
        Repeat up = new Repeat(), down = new Repeat();
        boolean flipWasDown = false;

        while (opModeIsActive()) {
            double now = clock.seconds();

            boolean lb = gamepad1.left_bumper, rb = gamepad1.right_bumper, back = gamepad1.back;
            boolean flip = back && (lb != rb);

            if (gamepad1.b) {
                catcher.release();
            } else if (gamepad1.x) {
                if (!catcher.isHolding()) {
                    catcher.start(CowCatcher.CENTRE_DEG);
                } else {
                    target(catcher, CowCatcher.CENTRE_DEG);
                }
            } else if (catcher.isHolding()) {
                if (flip && !flipWasDown && (lb ? catcher.left : catcher.right).flip()) {
                    checked = false;
                    catcher.forgetDirection();
                }

                if (lb && rb && !back && !checked) {
                    checked = true;
                    catcher.saveDirection();
                }
                if (checked && gamepad1.a) catcher.moveDown();
                if (checked && gamepad1.y) catcher.moveUp();

                double step = gamepad1.left_trigger > 0.5 ? FINE_STEP_DEG : STEP_DEG;
                double move = 0;
                if (up.fire(gamepad1.dpad_up, now)) move += step;
                if (down.fire(gamepad1.dpad_down, now)) move -= step;
                if (move != 0 && !back) {
                    if (lb == rb || lb) jog(catcher.left, move);
                    if (lb == rb || rb) jog(catcher.right, move);
                }
            }
            // Every loop, whatever branch ran, or a flip held through X would block the next one.
            flipWasDown = flip;

            catcher.update();
            show(catcher);
        }
    }

    private static void target(CowCatcher catcher, double deg) {
        catcher.left.target = deg;
        catcher.right.target = deg;
    }

    private void jog(CowCatcher.Side side, double move) {
        double lo = checked ? MIN_DEG : CowCatcher.CENTRE_DEG - UNCHECKED_DEG;
        double hi = checked ? MAX_DEG : CowCatcher.CENTRE_DEG + UNCHECKED_DEG;
        side.target = Range.clip(side.target + move, lo, hi);
    }

    private void show(CowCatcher catcher) {
        if (!catcher.isHolding()) {
            telemetry.addLine("Servos free. Hold the tray HALF UP, then X = CENTRE.");
        } else if (!checked) {
            telemetry.addLine("DIRECTION CHECK, before the arms go on.");
            telemetry.addLine("D-pad up: the TOP of both shafts must turn to the BACK of the robot.");
            telemetry.addLine("Wrong side: X, then BACK + LB (left) or BACK + RB (right).");
            telemetry.addLine("Both right: LB + RB together (saved on the hub). Then X, hubs on.");
        } else {
            telemetry.addLine("D-pad = both sides. LB / RB held = one side. A = DOWN, Y = UP.");
            telemetry.addLine("DOWN: stop as soon as the arm rests on its stop.");
            telemetry.addLine("UP: small steps until it touches the stop, note the angle, go back 2 deg. Buzzing = stalling.");
        }
        telemetry.addData(catcher.left.name, catcher.isHolding() ? catcher.left.report() : "free");
        telemetry.addData(catcher.right.name, catcher.isHolding() ? catcher.right.report() : "free");
        telemetry.update();
    }

    /** One step per press, then repeats while held. */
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
