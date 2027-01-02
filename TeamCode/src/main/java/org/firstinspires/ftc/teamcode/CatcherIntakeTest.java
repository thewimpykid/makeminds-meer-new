package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * Cow catcher + intake test, gamepad 1. Nothing moves during INIT.
 *
 *   A        cow catcher UP    (full servo speed, no slow ramp)
 *   B        cow catcher DOWN  (full servo speed, no slow ramp)
 *   hold X   intake + transfer in REVERSE; let go and they run forward again
 *
 * From PLAY the intake and transfer run forward the whole time. They share an axle, so they always run together.
 * Cow catcher positions come from CowCatcher (right servo only for now); motor directions from GamepadAntiDrive.
 * The cow catcher moves at FULL SPEED: keep hands clear of the tray.
 */
@TeleOp(name = "Catcher Intake Test", group = "Test")
public class CatcherIntakeTest extends LinearOpMode {

    // ================= CONFIGURE HERE =================
    static final double FORWARD_POWER = 1.0;   // intake + transfer, normally
    static final double REVERSE_POWER = 1.0;   // intake + transfer while X is held
    // ===================================================

    @Override
    public void runOpMode() {
        DcMotor intake = motor(HardwareNames.INTAKE, GamepadAntiDrive.INTAKE_REVERSED);
        DcMotor transfer = motor(HardwareNames.TRANSFER, GamepadAntiDrive.TRANSFER_REVERSED);
        CowCatcher catcher = CowCatcher.find(hardwareMap);   // null when the servos are not in the configuration

        telemetry.addLine("A = cow catcher UP, B = DOWN, both at FULL SPEED: hands clear.");
        telemetry.addLine("Intake runs from PLAY. Hold X to reverse it. Nothing moves during INIT.");
        telemetry.update();
        waitForStart();

        String catcherState = "not moved yet";
        boolean lastA = false, lastB = false;

        while (opModeIsActive()) {
            // Cow catcher: one press = straight to UP or DOWN at full servo speed.
            boolean a = gamepad1.a && !gamepad1.start;   // Start + A / B pairs the gamepad
            boolean b = gamepad1.b && !gamepad1.start;
            if (catcher != null && catcher.isDirectionSaved()) {
                if (a && !lastA) {
                    catcher.jumpUp();
                    catcherState = "UP";
                } else if (b && !lastB) {
                    catcher.start(CowCatcher.DOWN_DEG);   // start() powers the servo straight at that angle
                    catcherState = "DOWN";
                }
                catcher.update();
            }
            lastA = a;
            lastB = b;

            // Intake + transfer: always on, reversed while X is held.
            boolean reverse = gamepad1.x;
            double power = reverse ? -REVERSE_POWER : FORWARD_POWER;
            intake.setPower(power);
            transfer.setPower(power);

            telemetry.addData("Intake + transfer", reverse ? "REVERSE" : "FORWARD   (hold X to reverse)");
            telemetry.addData("Cow catcher", catcher == null ? "not in the robot configuration"
                    : !catcher.isDirectionSaved() ? "LOCKED: run Catcher Mount r19f first"
                    : catcherState + "   (A = up, B = down)");
            if (catcher != null) telemetry.addData("Right servo", catcher.right.report());
            telemetry.update();
        }
    }

    private DcMotor motor(String name, boolean reversed) {
        DcMotor m = hardwareMap.get(DcMotor.class, name);
        m.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return m;
    }
}
