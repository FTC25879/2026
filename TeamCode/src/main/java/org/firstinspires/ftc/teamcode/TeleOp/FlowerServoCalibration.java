package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Flower Servo Calibration", group = "Tests")
public class FlowerServoCalibration extends LinearOpMode {
    private static final double STEP = 0.01;

    @Override
    public void runOpMode() {
        Servo flower1 = hardwareMap.get(Servo.class, "flower1");
        Servo flower2 = hardwareMap.get(Servo.class, "flower2");
        // Use the same directions in the competition code.
        flower1.setDirection(Servo.Direction.FORWARD);
        flower2.setDirection(Servo.Direction.FORWARD);

        double p1 = 0.50, p2 = 0.50;
        double up1 = 0.75, up2 = 0.75;
        double down1 = 0.10, down2 = 0.10;
        boolean upSaved = false, downSaved = false;

        telemetry.addLine("Clear both servo arms before START.");
        telemetry.addLine("START moves both servos to 0.50.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        // Capture held buttons so START cannot trigger an adjustment.
        boolean lastUp = gamepad1.dpad_up, lastDown = gamepad1.dpad_down;
        boolean lastRight = gamepad1.dpad_right, lastLeft = gamepad1.dpad_left;
        boolean lastA = gamepad1.a, lastB = gamepad1.b, lastY = gamepad1.y;
        boolean lastLB = gamepad1.left_bumper, lastRB = gamepad1.right_bumper;

        while (opModeIsActive()) {
            boolean u = gamepad1.dpad_up, d = gamepad1.dpad_down;
            boolean r = gamepad1.dpad_right, l = gamepad1.dpad_left;
            boolean a = gamepad1.a, b = gamepad1.b, y = gamepad1.y;
            boolean lb = gamepad1.left_bumper, rb = gamepad1.right_bumper;

            if (a && !lastA) {
                p1 = p2 = 0.50;
            } else if (b && !lastB && upSaved) {
                p1 = up1; p2 = up2;
            } else if (y && !lastY && downSaved) {
                p1 = down1; p2 = down2;
            } else {
                if (u && !lastUp && !d) p1 += STEP;
                if (d && !lastDown && !u) p1 -= STEP;
                if (r && !lastRight && !l) p2 += STEP;
                if (l && !lastLeft && !r) p2 -= STEP;
            }

            p1 = Range.clip(p1, 0.0, 1.0);
            p2 = Range.clip(p2, 0.0, 1.0);
            flower1.setPosition(p1);
            flower2.setPosition(p2);

            if (lb && !lastLB && !rb) {
                up1 = p1; up2 = p2; upSaved = true;
            }
            if (rb && !lastRB && !lb) {
                down1 = p1; down2 = p2; downSaved = true;
            }

            lastUp = u; lastDown = d; lastRight = r; lastLeft = l;
            lastA = a; lastB = b; lastY = y; lastLB = lb; lastRB = rb;

            telemetry.addLine("FLOWER CALIBRATION - GAMEPAD 1");
            telemetry.addData("Flower 1 command", "%.2f", p1);
            telemetry.addData("Flower 2 command", "%.2f", p2);
            telemetry.addLine("UP/DOWN: flower1 | RIGHT/LEFT: flower2");
            telemetry.addLine("A: center both | LB: record UP | RB: record DOWN");
            telemetry.addLine("B: test recorded UP | Y: test recorded DOWN");
            telemetry.addData("UP", upSaved ? String.format(java.util.Locale.US, "%.2f / %.2f", up1, up2) : "NOT RECORDED");
            telemetry.addData("DOWN", downSaved ? String.format(java.util.Locale.US, "%.2f / %.2f", down1, down2) : "NOT RECORDED");
            telemetry.addLine("Copy recorded values before STOP (not saved to disk).");
            telemetry.update();
            sleep(20);
        }
    }
}
