package org.firstinspires.ftc.teamcode.autonomous;


import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

/**
 * HELIX #25879 - New Shooter autonomous.
 * First three gate openings spaced 500 ms apart (nominal).
 * Feed balls 2 and 3 during the closed part of the preceding gate cycle.
 * Feed ball 4, shake left/right in place, restore IMU heading, then shoot.
 * Original encoder path, INIT settings, and shooter PI controller retained.
 */
@Autonomous(name = "New Shooter", group = "Helix")
public class AutoNewShooter extends LinearOpMode {

    // ---------- Driver-adjustable during INIT ----------
    private static final double DEFAULT_FIRST_FORWARD_IN = 12.0;
    private static final double DEFAULT_SHOOTER_RPM = 2550.0;
    private double baseDistanceIn = 58.0;
    private double firstForwardIn = DEFAULT_FIRST_FORWARD_IN;
    private double targetRPM = DEFAULT_SHOOTER_RPM;
    private boolean lastUp, lastDown, lastLeft, lastRight, lastA, lastB;

    private static final long INTAKE_FEED_MS = 1000; // fourth ball only
    private static final long FAST_SHOT_INTERVAL_MS = 500; // gate-open to gate-open

    // ---------- Automatic last-ball shake (yaw, not strafe) ----------
    private static final double SHAKE_ANGLE_DEG = 4.0;
    private static final double SHAKE_SWEEP_POWER = 0.32;
    private static final double SHAKE_SWEEP_TOLERANCE_DEG = 0.60;
    private static final double SHAKE_RETURN_TOLERANCE_DEG = 0.80;
    private static final double SHAKE_RETURN_KP = 0.045;
    private static final double SHAKE_RETURN_KD = 0.0025;
    private static final double SHAKE_RETURN_MIN_POWER = 0.09;
    private static final double SHAKE_RETURN_MAX_POWER = 0.17;
    private static final double SHAKE_RETURN_COAST_S = 0.040;
    private static final double SHAKE_MAX_EXCURSION_DEG = 10.0;
    private static final double SHAKE_STILL_RATE_DEG_S = 4.0;
    private static final long SHAKE_CAPTURE_STABLE_MS = 100;
    private static final long SHAKE_RETURN_STABLE_MS = 60;
    private static final long SHAKE_CAPTURE_TIMEOUT_MS = 600;
    private static final long SHAKE_SWEEP_TIMEOUT_MS = 900;
    private static final long SHAKE_RETURN_TIMEOUT_MS = 1500;
    private static final double SHAKE_TURN_SIGN = -1.0; // positive IMU yaw = left
    private static final long IMU_MAX_AGE_NS = 100_000_000L;
    private static final double INTAKE_FEED_POWER = 1.0;

    // ---------- Field path ----------
    private static final double FIRST_DRIVE_POWER = 0.55;
    private static final double REPOSITION_POWER = 0.60;
    private static final double LEFT_FIRST_IN = 26.0;
    private static final double LEFT_LAST_IN = 25.0;

    // EXAMPLE: 20:1 REV HD Hex drive motor (560 output ticks/rev), 96mm wheels.
    // Verify motor gearing and actual wheel size; then calibrate on the floor.
    private static final double DRIVE_TICKS_PER_INCH = 560.0 / (Math.PI * (96.0 / 25.4));
    // Mecanum strafe loses distance due to sliding; adjust from measured travel.
    private static final double STRAFE_MULTIPLIER = 1.15;
    private static final int POSITION_TOLERANCE_TICKS = 25;

    // ---------- Shooter: same working PI approach as NewMecanumDrive ----------
    private static final double TICKS_PER_SHOOTER_REV = 28.0; // bare HD Hex, 1:1
    private static final double START_POWER = 0.55;
    private static final double NOMINAL_FREE_RPM = 6000.0;
    private static final double SHOOTER_KP = 0.00017;
    private static final double SHOOTER_KI = 0.00030;
    private static final double MAX_INTEGRAL = 0.55;
    private static final double RPM_FILTER_ALPHA = 0.40;
    private static final double SHOOTER_CONTROL_PERIOD = 0.040;
    private static final double STARTUP_RAMP_PER_SECOND = 0.60;
    private static final double READY_FILTERED_BAND_RPM = 20.0;
    private static final double READY_RAW_BAND_RPM = 50.0;
    private static final long STABLE_MS = 350;
    private static final double MAX_RPM_WAIT_SEC = 3.0; // first and fourth shots only
    private static final int SHOTS = 4;
    private static final long GATE_OPEN_MS = 250;
    private static final long GATE_CLOSE_MS = 250;
    private static final double GATE_CLOSED = 0.189;
    private static final double GATE_OPEN = 0.50;

    // AUTO period is 30s. Stop all powered activity with safety margin.
    private static final double AUTO_LIMIT_SEC = 29.5;

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotorEx shooter;
    private DcMotor ballPusher;
    private Servo gate;
    private IMU imu;
    private boolean imuInitialized;
    private double imuYaw, imuRate;
    private long imuSampleNs;
    private String shakeStatus = "NOT RUN";

    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime shooterControlTimer = new ElapsedTime();
    private final ElapsedTime shooterSpinTimer = new ElapsedTime();
    private double actualRPM = 0;
    private double filteredRPM = 0;
    private double shooterPower = 0;
    private double integratedPower = 0;
    private boolean filterInitialized = false;
    private boolean shooterEnabled = false;
    private boolean shooterFault = false;
    private int gateCycles = 0;

    @Override
    public void runOpMode() {
        initializeHardware();

        // All selections are BEFORE START, never during AUTO.
        while (opModeInInit() && !isStopRequested()) {
            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;
            if (up && !lastUp && !down) targetRPM = Range.clip(targetRPM + 10, 500, 5000);
            if (down && !lastDown && !up) targetRPM = Range.clip(targetRPM - 10, 500, 5000);
            if (right && !lastRight && !left) firstForwardIn = Range.clip(firstForwardIn + 1, 0, 60);
            if (left && !lastLeft && !right) firstForwardIn = Range.clip(firstForwardIn - 1, 0, 60);
            lastUp = up;
            lastDown = down;
            lastLeft = left;
            lastRight = right;
            // A = decrease base distance by 1 inch
            // B = increase base distance by 1 inch
            boolean a = gamepad1.a;
            boolean b = gamepad1.b;

            if (a && !lastA && !b) {
                baseDistanceIn = Range.clip(baseDistanceIn - 1, 0, 120);
            }

            if (b && !lastB && !a) {
                baseDistanceIn = Range.clip(baseDistanceIn + 1, 0, 120);
            }

            lastA = a;
            lastB = b;

            telemetry.addLine("HELIX #25879  |  NEW SHOOTER");
            telemetry.addData("1. Drive to shooter", "%.0f inches", firstForwardIn);
            telemetry.addData("2. Drive after shooting", "%.0f inches", remainingForward());
            telemetry.addLine("A/B: Base distance -1/+1 inch");
            telemetry.addData("Shooter target", "%.0f RPM", targetRPM);
            telemetry.addLine("DPAD LEFT/RIGHT: first forward -1/+1 inch");
            telemetry.addLine("DPAD DOWN/UP: shooter RPM -10/+10");
            telemetry.addLine("Shots 1-3: 0.5s apart | Shot 4: feed + shake + aim");
            telemetry.addData("IMU for last shot", imuInitialized ? "INITIALIZED" : "NOT AVAILABLE");
            telemetry.addLine("Path: forward, shoot, left, forward, left");
            telemetry.addLine("Check motor encoder connections before START");
            telemetry.update();
            sleep(30);
        }

        waitForStart();
        if (isStopRequested()) return;
        matchTimer.reset();
        gateCycles = 0;
        String outcome = "COMPLETED";
        try {
            startShooter();

            // Drive toward shooting spot WHILE continuously controlling RPM.
            if (!move( firstForwardIn, 0, FIRST_DRIVE_POWER, "Forward to shoot")) {
                outcome = "ABORT: first drive";
                return;
            }

            // Wait for the original RPM readiness check only for the first shot.
            boolean firstReady = waitForRPM(MAX_RPM_WAIT_SEC, 1);
            if (!canRun() || shooterFault) {
                outcome = "ABORT: first shot unavailable";
                return;
            }
            // The fast interval includes both gate travel and feeding.
            for (int shot = 1; shot <= 3; shot++) {
                if (!shootFastBall(shot, shot == 1 && firstReady)) {
                    outcome = "ABORT: fast shot " + shot;
                    return;
                }
            }

            // Keep the original 1-second intake feed for ball 4, then shake.
            if (!feedNextBall(4)) {
                outcome = "ABORT: fourth ball feed";
                return;
            }
            if (!shakeLastBall()) {
                outcome = "ABORT: " + shakeStatus;
                return; // Do not fire or follow path with unverified heading.
            }
            boolean lastReady = waitForRPM(MAX_RPM_WAIT_SEC, 4);
            if (!canRun() || shooterFault || !shootBall(4, lastReady)) {
                outcome = "ABORT: fourth shot unavailable";
                return;
            }

            // Stop shooter before the original repositioning portion.
            stopShooter();
            if (!canRun()) {
                outcome = "AUTO TIME LIMIT";
                return;
            }

            if (!move(0, -LEFT_FIRST_IN, REPOSITION_POWER, "Left 26")) {
                outcome = "ABORT: left 26";
                return;
            }
            if (!move(remainingForward(), 0, REPOSITION_POWER, "Forward remaining")) {
                outcome = "ABORT: forward remaining";
                return;
            }
            if (!move(0, -LEFT_LAST_IN, REPOSITION_POWER, "Left 25")) {
                outcome = "ABORT: left 25";
                return;
            }
        } finally {
            stopAllMotors();
            telemetry.addData("Result", outcome);
            telemetry.addData("Gate cycles", "%d / %d", gateCycles, SHOTS);
            telemetry.addData("Last-ball shake", shakeStatus);
            telemetry.addData("Elapsed", "%.1f sec", matchTimer.seconds());
            telemetry.update();
        }
    }

    /** Fast shots: keep gate-open time unchanged; feed while gate is closed. */
    private boolean shootFastBall(int shot, boolean rpmReady) {
        if (!canRun() || shooterFault) return false;
        updateShooter();
        if (shooterFault) return false;
        telemetry.addData("Gate cycle", "%d / %d", shot, SHOTS);
        telemetry.addData("RPM", "%.0f / %.0f", actualRPM, targetRPM);
        telemetry.addData("Shot timing", shot == 1
                ? (rpmReady ? "READY" : "3s TIMEOUT - SHOOT ANYWAY")
                : "FAST - NO EXTRA RPM WAIT");
        telemetry.update();

        ElapsedTime cycle = new ElapsedTime();
        gate.setPosition(GATE_OPEN);
        cycle.reset();
        if (!pauseAndControlShooter(GATE_OPEN_MS)) return false;
        gate.setPosition(GATE_CLOSED);
        gateCycles++;

        // The next ball must load within the 250 ms closed portion.
        // Shot 3 is followed by the separate full-length feed for ball 4.
        if (shot < 3) ballPusher.setPower(INTAKE_FEED_POWER);
        ElapsedTime closed = new ElapsedTime();
        try {
            while (canRun() && !shooterFault &&
                    (cycle.milliseconds() < FAST_SHOT_INTERVAL_MS ||
                            closed.milliseconds() < GATE_CLOSE_MS)) {
                updateShooter();
                sleep(5);
            }
            return canRun() && !shooterFault;
        } finally {
            ballPusher.setPower(0);
        }
    }

    private void initializeImu() {
        try {
            imu = hardwareMap.get(IMU.class, "imu");
            imuInitialized = imu.initialize(new IMU.Parameters(
                    new RevHubOrientationOnRobot(
                            RevHubOrientationOnRobot.LogoFacingDirection.UP,
                            RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD)));
        } catch (RuntimeException e) {
            imuInitialized = false;
        }
    }

    private boolean readShakeImu() {
        if (!imuInitialized) return false;
        try {
            YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
            imuYaw = angles.getYaw(AngleUnit.DEGREES);
            imuRate = imu.getRobotAngularVelocity(AngleUnit.DEGREES).zRotationRate;
            imuSampleNs = angles.getAcquisitionTime();
            long age = System.nanoTime() - imuSampleNs;
            return Double.isFinite(imuYaw) && Double.isFinite(imuRate)
                    && Math.abs(imuRate) < 500.0 && imuSampleNs > 0
                    && age >= 0 && age <= IMU_MAX_AGE_NS;
        } catch (RuntimeException e) {
            return false;
        }
    }

    private static double headingDelta(double target, double current) {
        return Math.IEEEremainder(target - current, 360.0);
    }

    /** Same turn mixer and sign as the TeleOp L2 shake. */
    private void setShakeTurn(double yawPower) {
        double turn = SHAKE_TURN_SIGN * yawPower;
        frontLeft.setPower(turn);
        backLeft.setPower(turn);
        frontRight.setPower(-turn);
        backRight.setPower(-turn);
    }

    private boolean shakeFail(String reason) {
        shakeStatus = reason;
        return false;
    }

    private boolean shakeLastBall() {
        gate.setPosition(GATE_CLOSED);
        ballPusher.setPower(0);
        stopDrive();
        if (!imuInitialized) return shakeFail("IMU NOT CONFIGURED");
        for (DcMotor motor : driveMotors()) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        try {
            shakeStatus = "CAPTURING HEADING";
            ElapsedTime phase = new ElapsedTime();
            long stableSince = 0, lastSample = 0;
            boolean captured = false;
            while (canRun() && phase.milliseconds() < SHAKE_CAPTURE_TIMEOUT_MS) {
                updateShooter();
                if (!readShakeImu()) return shakeFail("IMU READ FAILED");
                if (imuSampleNs != lastSample) {
                    lastSample = imuSampleNs;
                    if (Math.abs(imuRate) <= SHAKE_STILL_RATE_DEG_S) {
                        if (stableSince == 0) stableSince = imuSampleNs;
                        if (imuSampleNs - stableSince >= SHAKE_CAPTURE_STABLE_MS * 1_000_000L) {
                            captured = true;
                            break;
                        }
                    } else stableSince = 0;
                }
                sleep(10);
            }
            if (!captured) return shakeFail("HEADING NOT STABLE");
            final double originalYaw = imuYaw;
            boolean fullSweep = true;

            // +yaw is LEFT. Reverse immediately at the first sweep target.
            for (int direction : new int[]{1, -1}) {
                shakeStatus = direction > 0 ? "SHAKE LEFT" : "SHAKE RIGHT";
                double phaseOriginYaw = imuYaw;
                phase.reset();
                boolean reached = false;
                while (canRun() && phase.milliseconds() < SHAKE_SWEEP_TIMEOUT_MS) {
                    updateShooter();
                    if (!readShakeImu()) return shakeFail("IMU LOST DURING SHAKE");
                    double offset = headingDelta(imuYaw, originalYaw);
                    if (Math.abs(offset) > SHAKE_MAX_EXCURSION_DEG)
                        return shakeFail("SHAKE ANGLE LIMIT");
                    if (phase.milliseconds() > 150 &&
                            direction * headingDelta(imuYaw, phaseOriginYaw) < -2.0)
                        return shakeFail("SHAKE WRONG DIRECTION");
                    if (direction * offset >= SHAKE_ANGLE_DEG - SHAKE_SWEEP_TOLERANCE_DEG) {
                        reached = true;
                        break;
                    }
                    setShakeTurn(direction * SHAKE_SWEEP_POWER);
                    sleep(10);
                }
                if (!reached) { fullSweep = false; break; }
            }

            // Return to the heading captured before the shake using IMU feedback.
            stopDrive();
            shakeStatus = "RESTORING HEADING";
            phase.reset();
            stableSince = 0;
            lastSample = 0;
            while (canRun() && phase.milliseconds() < SHAKE_RETURN_TIMEOUT_MS) {
                updateShooter();
                if (!readShakeImu()) return shakeFail("IMU LOST DURING RETURN");
                double error = headingDelta(originalYaw, imuYaw);
                if (Math.abs(error) > SHAKE_MAX_EXCURSION_DEG)
                    return shakeFail("RETURN ANGLE LIMIT");
                boolean inBand = Math.abs(error) <= SHAKE_RETURN_TOLERANCE_DEG;
                if (imuSampleNs != lastSample) {
                    lastSample = imuSampleNs;
                    if (inBand && Math.abs(imuRate) <= SHAKE_STILL_RATE_DEG_S) {
                        if (stableSince == 0) stableSince = imuSampleNs;
                        if (imuSampleNs - stableSince >= SHAKE_RETURN_STABLE_MS * 1_000_000L) {
                            shakeStatus = fullSweep ? "HEADING RESTORED"
                                    : "HEADING RESTORED - PARTIAL SHAKE";
                            telemetry.addData("Shake final error", "%.2f deg", error);
                            telemetry.addData("Shake status", shakeStatus);
                            telemetry.update();
                            return true;
                        }
                    } else stableSince = 0;
                }
                double direction = Math.signum(error);
                double alongRate = direction * imuRate;
                double stopLead = Math.min(1.0,
                        Math.max(0.0, alongRate) * SHAKE_RETURN_COAST_S);
                if (inBand || Math.abs(error) <= SHAKE_RETURN_TOLERANCE_DEG + stopLead) {
                    stopDrive();
                } else {
                    double power = Range.clip(SHAKE_RETURN_KP * Math.abs(error)
                                    - SHAKE_RETURN_KD * alongRate,
                            SHAKE_RETURN_MIN_POWER, SHAKE_RETURN_MAX_POWER);
                    setShakeTurn(direction * power);
                }
                sleep(10);
            }
            return shakeFail("HEADING RETURN TIMEOUT");
        } finally {
            stopDrive();
            for (DcMotor motor : driveMotors()) {
                motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            }
        }
    }

    private boolean feedNextBall(int shotNumber) {

        if (!canRun()) return false;

        gate.setPosition(GATE_CLOSED);

        telemetry.addData("Feeding ball", "%d", shotNumber);
        telemetry.update();

        ballPusher.setPower(INTAKE_FEED_POWER);

        try {
            return pauseAndControlShooter(INTAKE_FEED_MS);
        } finally {
            ballPusher.setPower(0);
        }
    }

    private void initializeHardware() {
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        backRight = hardwareMap.get(DcMotor.class, "backRight");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        ballPusher = hardwareMap.get(DcMotor.class, "ballPusher");
        gate = hardwareMap.get(Servo.class, "gate");

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.FORWARD);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);
        shooter.setDirection(DcMotor.Direction.REVERSE);

        for (DcMotor motor : driveMotors()) {
            motor.setPower(0);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setPower(0);
        ballPusher.setPower(0);
        gate.setPosition(GATE_CLOSED);
        initializeImu();
    }

    private double remainingForward() {
        return baseDistanceIn + (DEFAULT_FIRST_FORWARD_IN - firstForwardIn);
    }

    private DcMotor[] driveMotors() {
        return new DcMotor[]{frontLeft, backLeft, frontRight, backRight};
    }

    /** Positive forward inches, negative strafe inches means LEFT. */
    private boolean move(double forwardIn, double strafeRightIn,
                         double speed, String label) {
        if (!canRun()) return false;
        int fTicks = (int)Math.round(forwardIn * DRIVE_TICKS_PER_INCH); // Reversed forward direction
        int sTicks = -(int)Math.round(strafeRightIn * DRIVE_TICKS_PER_INCH * STRAFE_MULTIPLIER);
        // Same mixer as TeleOp: FL=F+S; BL=F-S; FR=F-S; BR=F+S
        int[] deltas = {fTicks + sTicks, fTicks - sTicks,
                fTicks - sTicks, fTicks + sTicks};
        DcMotor[] motors = driveMotors();
        int[] targets = new int[4];
        int[] starts = new int[4];
        int largestDelta = 0;
        for (int i = 0; i < 4; i++) {
            starts[i] = motors[i].getCurrentPosition();
            targets[i] = starts[i] + deltas[i];
            largestDelta = Math.max(largestDelta, Math.abs(deltas[i]));
            motors[i].setTargetPosition(targets[i]);
            motors[i].setMode(DcMotor.RunMode.RUN_TO_POSITION);
            motors[i].setPower(Math.abs(speed));
        }

        ElapsedTime moveTimer = new ElapsedTime();
        double distance = Math.max(Math.abs(forwardIn), Math.abs(strafeRightIn));
        double timeout = Math.max(2.0, distance / (10.0 * Math.max(0.10, speed)) + 2.0);
        boolean encoderMoved = largestDelta <= POSITION_TOLERANCE_TICKS;
        boolean arrived = false;
        while (canRun() && moveTimer.seconds() < timeout) {
            updateShooter();
            int maxError = 0;
            int minTravel = Integer.MAX_VALUE;
            for (int i = 0; i < 4; i++) {
                int now = motors[i].getCurrentPosition();
                maxError = Math.max(maxError, Math.abs(targets[i] - now));
                minTravel = Math.min(minTravel, Math.abs(now - starts[i]));
            }
            if (minTravel > 15) encoderMoved = true;
            if (maxError <= POSITION_TOLERANCE_TICKS) {
                arrived = true;
                break;
            }
            if (moveTimer.seconds() > 0.7 && !encoderMoved) break;
            telemetry.addData("Step", label);
            telemetry.addData("Drive error", "%d ticks", maxError);
            telemetry.addData("Shooter RPM", "%.0f / %.0f", actualRPM, targetRPM);
            telemetry.addData("Shooter power", "%.1f%%", shooterPower * 100);
            telemetry.addData("Match elapsed", "%.1f sec", matchTimer.seconds());
            telemetry.update();
            sleep(20);
        }
        stopDrive();
        for (DcMotor motor : motors) motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        return arrived;
    }

    private void startShooter() {
        shooterEnabled = true;
        shooterFault = false;
        filterInitialized = false;
        integratedPower = 0;
        shooterPower = START_POWER;
        shooter.setPower(shooterPower);
        shooterControlTimer.reset();
        shooterSpinTimer.reset();
    }

    private void updateShooter() {
        if (!shooterEnabled || shooterFault) return;
        actualRPM = Math.abs(shooter.getVelocity()) * 60.0 / TICKS_PER_SHOOTER_REV;
        if (shooterSpinTimer.seconds() > 1.5 && actualRPM < 100.0
                && shooterPower >= 0.50) {
            shooterFault = true;
            shooterPower = 0;
            shooter.setPower(0);
            return;
        }
        double dt = shooterControlTimer.seconds();
        if (dt < SHOOTER_CONTROL_PERIOD) return;
        shooterControlTimer.reset();
        dt = Range.clip(dt, 0.01, 0.15);
        if (!filterInitialized) {
            filteredRPM = actualRPM;
            filterInitialized = true;
        } else {
            filteredRPM += RPM_FILTER_ALPHA * (actualRPM - filteredRPM);
        }
        double error = targetRPM - filteredRPM;
        double feedForward = Range.clip(START_POWER +
                (targetRPM - DEFAULT_SHOOTER_RPM) / NOMINAL_FREE_RPM, 0.0, 1.0);
        double upper = Range.clip(START_POWER + shooterSpinTimer.seconds() *
                STARTUP_RAMP_PER_SECOND, START_POWER, 1.0);
        double preliminary = feedForward + SHOOTER_KP * error + integratedPower;
        if (!(preliminary >= upper && error > 0) &&
                !(preliminary <= 0 && error < 0)) {
            integratedPower = Range.clip(integratedPower + SHOOTER_KI * error * dt,
                    -MAX_INTEGRAL, MAX_INTEGRAL);
        }
        shooterPower = Range.clip(feedForward + SHOOTER_KP * error + integratedPower,
                0.0, upper);
        shooter.setPower(shooterPower);
    }

    /** Wait for stability 350ms, up to 3 seconds for shot 1 or 4. */
    private boolean waitForRPM(double seconds, int shotNumber) {
        ElapsedTime wait = new ElapsedTime();
        ElapsedTime stable = new ElapsedTime();
        boolean wasInBand = false;
        while (canRun() && wait.seconds() < seconds) {
            updateShooter();
            if (shooterFault) return false;
            boolean within = !shooterFault && filterInitialized
                    && Math.abs(filteredRPM - targetRPM) <= READY_FILTERED_BAND_RPM
                    && Math.abs(actualRPM - targetRPM) <= READY_RAW_BAND_RPM;
            if (within && !wasInBand) stable.reset();
            if (within && stable.milliseconds() >= STABLE_MS) return true;
            wasInBand = within;
            telemetry.addData("Shot", "%d / %d", shotNumber, SHOTS);
            telemetry.addData("Shooter target", "%.0f RPM", targetRPM);
            telemetry.addData("Measured RPM", "%.0f", actualRPM);
            telemetry.addData("RPM status", shooterFault ? "ENCODER FAULT" :
                    within ? "STABILIZING" : "ADJUSTING");
            telemetry.addData("RPM wait", "%.1f / 3.0 sec", wait.seconds());
            telemetry.update();
            sleep(20);
        }
        return false; // caller shoots on RPM timeout, as requested
    }

    private boolean shootBall(int shot, boolean rpmReady) {
        if (!canRun()) return false;
        telemetry.addData("Gate cycle", "%d / %d", shot, SHOTS);
        telemetry.addData("RPM", rpmReady ? "READY" : "3s TIMEOUT - SHOOT ANYWAY");
        telemetry.update();
        gate.setPosition(GATE_OPEN);
        if (!pauseAndControlShooter(GATE_OPEN_MS)) return false;
        gate.setPosition(GATE_CLOSED);
        gateCycles++;
        return pauseAndControlShooter(GATE_CLOSE_MS);
    }

    private boolean pauseAndControlShooter(long milliseconds) {
        ElapsedTime time = new ElapsedTime();
        while (canRun() && !shooterFault && time.milliseconds() < milliseconds) {
            updateShooter();
            sleep(5);
        }
        return canRun() && !shooterFault;
    }

    private void stopShooter() {
        shooterEnabled = false;
        shooter.setPower(0);
        shooterPower = 0;
    }

    private void stopDrive() {
        for (DcMotor motor : driveMotors()) motor.setPower(0);
    }

    private void stopAllMotors() {
        stopDrive();
        stopShooter();
        ballPusher.setPower(0);
        gate.setPosition(GATE_CLOSED);
    }

    private boolean canRun() {
        return opModeIsActive() && matchTimer.seconds() < AUTO_LIMIT_SEC;
    }
}
