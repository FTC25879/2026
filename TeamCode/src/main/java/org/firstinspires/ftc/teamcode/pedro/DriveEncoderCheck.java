package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.Locale;

/**
 * Guided, driver-controlled calibration for four drive encoders + hub IMU.
 * Does not require the AutoTune web server or extra odometry hardware.
 * No shooter, intake, gate or other mechanisms are initialized or commanded.
 */
@TeleOp(name = "Pedro 3 - Drive Encoder Check", group = "Diagnostics")
public class DriveEncoderCheck extends LinearOpMode {
    private enum Step { FORWARD, LEFT_STRAFE, TURN_CCW, DONE }

    private static final double MAX_POWER = 0.20;
    private static final double DEADBAND = 0.10;
    private static final double MAX_TRANSLATION_YAW_ERROR_DEG = 5.0;
    private static final double TURN_ANGLE_DEG = 90.0;
    private static final double TURN_TOLERANCE_DEG = 5.0;
    private static final long SETTLE_NS = 300_000_000L;
    private static final int MIN_WHEEL_TICKS = 5;

    private Mecanum drive;
    // Order: FL, FR, BL, BR. SDK positions include current motor direction.
    private DcMotorEx[] wheels;
    private IMU imu;
    private Step step = Step.FORWARD;
    private int distanceIn = 48;
    private int[] startTicks = new int[4];
    private int[] signs = new int[4];
    private double startYaw;
    private double forwardTicksPerInch, strafeTicksPerInch, turnMeasured;
    private boolean armed;
    private long lastMotionNs;
    private String message = "Position robot at starting tape, then D-pad LEFT.";

    @Override
    public void runOpMode() throws InterruptedException {
        try {
            drive = new Mecanum(hardwareMap, Constants.drivetrainConfig);
            wheels = new DcMotorEx[] {
                    hardwareMap.get(DcMotorEx.class, Constants.drivetrainConfig.frontLeftName.get()),
                    hardwareMap.get(DcMotorEx.class, Constants.drivetrainConfig.frontRightName.get()),
                    hardwareMap.get(DcMotorEx.class, Constants.drivetrainConfig.backLeftName.get()),
                    hardwareMap.get(DcMotorEx.class, Constants.drivetrainConfig.backRightName.get())
            };
            imu = hardwareMap.get(IMU.class, "imu");
            if (!imu.initialize(new IMU.Parameters(Constants.HUB_ORIENTATION))) {
                throw new IllegalStateException("IMU initialization failed");
            }
            if (!Double.isFinite(yaw())) throw new IllegalStateException("Invalid IMU yaw");
        } catch (RuntimeException e) {
            if (drive != null) drive.stop();
            telemetry.addLine("CANNOT CALIBRATE: check motor names and IMU 'imu'.");
            telemetry.addData("Reason", e.getMessage());
            telemetry.update();
            // Keep the error readable until the driver stops this diagnostic.
            while (!isStopRequested()) sleep(100);
            return;
        }

        try {
            // Select test distance; the robot cannot move during INIT.
            while (!isStarted() && !isStopRequested()) {
                if (gamepad1.dpad_up && !gamepad1.dpad_down) distanceIn = 48;
                if (gamepad1.dpad_down && !gamepad1.dpad_up) distanceIn = 24;
                telemetry.clearAll();
                telemetry.addLine("PEDRO 3 - ENCODER + IMU CALIBRATION");
                telemetry.addData("Measured distance (in)", distanceIn);
                telemetry.addLine("D-pad UP: 48 inches | DOWN: 24 inches");
                telemetry.addLine("Tape the start/end points using the same robot reference.");
                telemetry.addLine("Shooter and gate OFF. Drive capped at 20%.");
                telemetry.addLine("START, then follow the three tests.");
                telemetry.update();
                sleep(40);
            }
            if (isStopRequested()) return;

            boolean oldLeft = gamepad1.dpad_left;
            boolean oldRight = gamepad1.dpad_right;
            while (opModeIsActive()) {
                boolean left = gamepad1.dpad_left;
                boolean right = gamepad1.dpad_right;
                boolean resetPressed = left && !oldLeft && !right;
                boolean capturePressed = right && !oldRight && !left;
                oldLeft = left;
                oldRight = right;
                long now = System.nanoTime();

                double x = deadband(-gamepad1.left_stick_y);
                double y = deadband(-gamepad1.left_stick_x);
                double turn = deadband(-gamepad1.right_stick_x);
                boolean sticksCentered = x == 0 && y == 0 && turn == 0;

                if (resetPressed && step != Step.DONE && sticksCentered) {
                    drive.stop();
                    startTicks = readTicks();
                    startYaw = yaw();
                    lastMotionNs = now;
                    armed = true;
                    message = "Move exactly as instructed, stop, then D-pad RIGHT.";
                }
                if (capturePressed && armed && sticksCentered) {
                    drive.stop();
                    if (now - lastMotionNs >= SETTLE_NS) {
                        capture();
                    } else {
                        message = "Let robot stop fully; press RIGHT again.";
                    }
                }
                if (armed && step != Step.DONE) {
                    // Only the axis needed for this test is allowed. This
                    // prevents accidental turning during distance calibration.
                    double f = step == Step.FORWARD ? x * MAX_POWER : 0;
                    double s = step == Step.LEFT_STRAFE ? y * MAX_POWER : 0;
                    double r = step == Step.TURN_CCW ? turn * MAX_POWER : 0;
                    if (f != 0 || s != 0 || r != 0) {
                        lastMotionNs = now;
                        drive.drive(new DrivePowers(f, s, r), true);
                    } else drive.stop();
                } else drive.stop();

                show();
                sleep(40);
            }
        } finally {
            drive.stop();
        }
    }

    private static double deadband(double value) {
        return Math.abs(value) <= DEADBAND ? 0 : value;
    }

    private int[] readTicks() {
        return new int[] {wheels[0].getCurrentPosition(), wheels[1].getCurrentPosition(),
                wheels[2].getCurrentPosition(), wheels[3].getCurrentPosition()};
    }

    private int[] deltas() {
        int[] d = readTicks();
        for (int i = 0; i < d.length; i++) d[i] -= startTicks[i];
        return d;
    }

    private double yaw() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    private double headingChange() {
        return Math.IEEEremainder(yaw() - startYaw, 360.0);
    }

    private void capture() {
        int[] d = deltas();
        double heading = headingChange();
        if (!Double.isFinite(heading)) {
            message = "Invalid IMU reading. Check configuration and retry.";
            return;
        }
        if (step == Step.TURN_CCW) {
            turnMeasured = heading;
            if (Math.abs(heading - TURN_ANGLE_DEG) > TURN_TOLERANCE_DEG) {
                message = "FAIL: expected +90 deg. Verify actual turn and hub orientation.";
                return;
            }
            step = Step.DONE;
            armed = false;
            message = "COMPLETE - copy all six values below into RobotConfig.java.";
            return;
        }
        if (Math.abs(heading) > MAX_TRANSLATION_YAW_ERROR_DEG) {
            message = "Too much turning. Repeat straight with D-pad LEFT.";
            return;
        }
        int min = Integer.MAX_VALUE;
        int max = 0;
        for (int value : d) {
            min = Math.min(min, Math.abs(value));
            max = Math.max(max, Math.abs(value));
        }
        if (min < MIN_WHEEL_TICKS || max > 2.0 * min) {
            message = "Encoder missing or wheel mismatch. Check all four wheels and retry.";
            return;
        }

        if (step == Step.FORWARD) {
            double sum = 0;
            for (int i = 0; i < 4; i++) {
                signs[i] = d[i] > 0 ? 1 : -1;
                sum += Math.abs(d[i]);
            }
            forwardTicksPerInch = sum / (4.0 * distanceIn);
            step = Step.LEFT_STRAFE;
        } else {
            int fl = signs[0] * d[0];
            int fr = signs[1] * d[1];
            int bl = signs[2] * d[2];
            int br = signs[3] * d[3];
            if (!(fl < 0 && fr > 0 && bl > 0 && br < 0)) {
                message = "Wrong left-strafe encoder pattern. Verify wheel directions and move LEFT.";
                return;
            }
            strafeTicksPerInch = (-fl + fr + bl - br) / (4.0 * distanceIn);
            step = Step.TURN_CCW;
        }
        armed = false;
        message = "Measurement saved. Reposition, then D-pad LEFT for next test.";
    }

    private void show() {
        telemetry.clearAll();
        if (step == Step.DONE) {
            telemetry.addLine("CALIBRATION COMPLETE");
            telemetry.addLine("Copy VALUES into existing RobotConfig.java fields:");
            telemetry.addData("ENCODER_FL_SIGN", signs[0]);
            telemetry.addData("ENCODER_FR_SIGN", signs[1]);
            telemetry.addData("ENCODER_BL_SIGN", signs[2]);
            telemetry.addData("ENCODER_BR_SIGN", signs[3]);
            telemetry.addData("FORWARD_TICKS_PER_INCH", String.format(Locale.US, "%.6f", forwardTicksPerInch));
            telemetry.addData("STRAFE_TICKS_PER_INCH", String.format(Locale.US, "%.6f", strafeTicksPerInch));
            telemetry.addData("IMU +90 test", "%.1f deg - PASS", turnMeasured);
            telemetry.addLine("Take a picture before STOP. Values are NOT saved automatically.");
        } else {
            telemetry.addLine("PEDRO 3 - ENCODER + IMU CALIBRATION");
            switch (step) {
                case FORWARD:
                    telemetry.addLine("1/3 FORWARD: left stick UP, exactly " + distanceIn + " in.");
                    break;
                case LEFT_STRAFE:
                    telemetry.addLine("2/3 LEFT: left stick LEFT, exactly " + distanceIn + " in.");
                    break;
                case TURN_CCW:
                    telemetry.addLine("3/3 TURN: right stick LEFT, exactly 90 deg counterclockwise.");
                    break;
                default: break;
            }
            telemetry.addLine("D-pad LEFT: reset at starting mark / enable motion");
            telemetry.addLine("D-pad RIGHT: save after measured motion and stop");
            telemetry.addData("State", armed ? "MEASURING" : "WAITING FOR LEFT");
            if (armed) {
                int[] d = deltas();
                telemetry.addData("Raw FL FR BL BR", "%d %d %d %d", d[0], d[1], d[2], d[3]);
                telemetry.addData("Heading change", "%+.1f deg", headingChange());
            }
            telemetry.addData("Status", message);
        }
        telemetry.update();
    }
}
