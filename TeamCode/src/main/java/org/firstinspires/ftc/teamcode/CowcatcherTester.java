package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Compares two DOWN positions for the RIGHT cowcatcher servo. The left servo stays limp.
 *
 *   Y   UP      0.000
 *   A   DOWN 1  0.345
 *   B   DOWN 2  0.370
 *   X   limp
 *   Right / left bumper    5 deg toward up / down
 *   Right / left trigger   1 deg toward up / down (one step per pull; only once the servo is on)
 *
 * Nothing moves until a button is pressed. The first press, and the first one after X, goes there at FULL SPEED
 * because the servo reports no position. Later moves are as slow as in the drive programs.
 */
@TeleOp(name = "Cowcatcher Tester", group = "Tuning")
public class CowcatcherTester extends LinearOpMode {

    static final double UP = 0.0;
    static final double DOWN_1 = 0.345;
    static final double DOWN_2 = 0.37;
    static final double SPEED_PER_S = 0.08;   // servo position per second, about the drive programs' ramp

    // 300 deg over 500..2500 us, so the 600..2400 us used here is 270 deg for position 0..1.
    static final double DEG = 1.0 / 270;

    @Override
    public void runOpMode() {
        ServoImplEx left = hardwareMap.get(ServoImplEx.class, HardwareNames.CATCHER_LEFT);
        ServoImplEx right = hardwareMap.get(ServoImplEx.class, HardwareNames.CATCHER_RIGHT);
        // Same range as the tuner and CowCatcher, or the same numbers would be different angles.
        right.setPwmRange(new PwmControl.PwmRange(CowCatcher.TUNER_PWM_MIN_US, CowCatcher.TUNER_PWM_MAX_US));
        right.setDirection(Servo.Direction.FORWARD);
        left.setPwmDisable();
        right.setPwmDisable();

        telemetry.addLine("RIGHT servo only. Y = up 0, A = down 0.345, B = down 0.37, X = limp.");
        telemetry.addLine("The first press moves at FULL SPEED. Hands clear.");
        telemetry.update();
        waitForStart();

        boolean on = false;
        double target = UP, position = UP;
        String name = "";
        boolean lastRb = false, lastLb = false, lastRt = false, lastLt = false;
        ElapsedTime clock = new ElapsedTime();

        while (opModeIsActive()) {
            double dt = Math.min(clock.seconds(), 0.1);   // a slow loop must not become a jump
            clock.reset();

            boolean pressed = false;
            if (gamepad1.x) {
                right.setPwmDisable();
                on = false;
            } else if (!gamepad1.start) {   // Start + A / B pairs the gamepad
                if (gamepad1.y)      { target = UP;     name = "UP";     pressed = true; }
                else if (gamepad1.a) { target = DOWN_1; name = "DOWN 1"; pressed = true; }
                else if (gamepad1.b) { target = DOWN_2; name = "DOWN 2"; pressed = true; }
            }

            boolean rb = gamepad1.right_bumper, lb = gamepad1.left_bumper;
            // Lower release point, so a finger resting on the trigger cannot step twice.
            boolean rt = gamepad1.right_trigger > (lastRt ? 0.2 : 0.5), lt = gamepad1.left_trigger > (lastLt ? 0.2 : 0.5);
            double nudge = 0;   // degrees toward DOWN
            if (rb && !lastRb) nudge -= 5;
            if (lb && !lastLb) nudge += 5;
            if (rt && !lastRt) nudge -= 1;
            if (lt && !lastLt) nudge += 1;
            lastRb = rb; lastLb = lb; lastRt = rt; lastLt = lt;
            if (on && !pressed && nudge != 0) {
                target = Range.clip(target + nudge * DEG, 0, 1);
                name = "CUSTOM";
            }

            if (pressed && !on) {
                position = target;
                right.setPosition(position);   // position before power
                right.setPwmEnable();
                on = true;
            } else if (on) {
                position += Range.clip(target - position, -SPEED_PER_S * dt, SPEED_PER_S * dt);
                right.setPosition(position);
            }

            telemetry.addData("Right", !on ? "OFF (limp)" : String.format("%s %.3f, now %.3f%s", name, target,
                    position, Math.abs(target - position) > 0.0005 ? "  MOVING" : "  THERE"));
            if (on) telemetry.addData("Angle from up", "%.1f deg", target / DEG);
            telemetry.addLine("Bumpers 5 deg, triggers 1 deg: right = toward up, left = toward down");
            telemetry.addLine("Y = up 0   A = down 0.345   B = down 0.37   X = limp");
            telemetry.update();
        }
    }
}
