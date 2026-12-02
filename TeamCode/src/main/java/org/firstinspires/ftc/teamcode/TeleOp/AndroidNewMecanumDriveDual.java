package org.firstinspires.ftc.teamcode.TeleOp;

import android.annotation.SuppressLint;
import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * HELIX HYDRAULICS #25879 - competition TeleOp, FTC SDK 12.0.
 * BOTH gamepads: A shooter toggle; B stick toggle; X intake hold;
 * D-pad LEFT reverse intake; Y manual gate hold (any RPM).
 * D-pad RIGHT hold = align to an upright HIVE on your alliance (turn only).
 * Release to stop aiming; joysticks or Y cancel aim until released. Camera acquires heading; IMU turns in bounded steps; camera validates.
 * INIT D-pad LEFT=RED, RIGHT=BLUE; UP/DOWN adjusts gate travel; Y previews gate.
 * INIT START + UP/DOWN jogs both flower servos.
 * INIT X = -10 ms, B = +10 ms shooter recovery lookahead.
 * Optional INIT camera calibration: align the ball exit at exactly 35 in
 * horizontally from the center of the HIVE mouth; hold A for 1 second.
 * Drivetrain, shooter and intake remain OFF in INIT.
 * Match D-pad UP/DOWN +/-10 RPM; RB + UP/DOWN gate travel trim (Reyansh).
 * BACK (front center button) diagnostics; L3/R3 hold precision drive/turn.
 * Rear triggers and LB remain unused; RB is used only for master gate trim.
 * Shooter/gate control and constants match the Reyansh master.
 * Preserves original hardware names, motor directions, camera/IMU aiming and
 * 28 ticks/motor revolution (1:1). Test aiming with shooter OFF first.
 */
@TeleOp(name = "25879 - Luca Competition TeleOp Dual")
public class AndroidNewMecanumDriveDual extends LinearOpMode {
    private DcMotor frontLeft, backLeft, frontRight, backRight;
    private DcMotorEx shooter;
    private DcMotor ballPusher;
    private Servo gate, stick;
    // Expansion Hub: port 1 flower1 (robot right), port 2 flower2 (robot left).
    // The names, not the physical port numbers, identify them in hardwareMap.
    private Servo flower1, flower2;
    private boolean flowerServosReady;
    private boolean flowerCommanded;
    // Shared normalized position. No servo motion until the driver jogs it.
    private static final double FLOWER_TEST_START = 0.50;
    private static final double FLOWER_TEST_MIN = 0.0;
    private static final double FLOWER_TEST_MAX = 1.0;
    private static final double FLOWER_JOG_STEP = 0.01;
    private static final long FLOWER_JOG_PERIOD_NS = 80_000_000L;
    // Set true if flower2 is mechanically mirrored and needs opposite
    // electrical direction for matching mechanical motion.
    private static final boolean FLOWER2_REVERSED = false;
    private double flowerTestPosition = FLOWER_TEST_START;
    private long lastFlowerJogNs;
    private int lastFlowerJogDirection;
    private String flowerStatus = "NOT CONFIGURED";

    // Shooter speed control. Adjust after measured on-robot testing.
    private static final double DEFAULT_TARGET_RPM = 2550.0;
    private static final double RPM_STEP = 10.0;
    private static final double MIN_TARGET_RPM = 0.0;
    private static final double MAX_TARGET_RPM = 6000.0;
    private static final double TICKS_PER_MOTOR_REV = 28.0;
    private static final double START_POWER = 0.55;
    private static final double NOMINAL_FREE_RPM = 6000.0;
    private static final double SHOOTER_KP = 0.00020;
    private static final double SHOOTER_KI_UP = 0.00006;
    private static final double SHOOTER_KI_DOWN = 0.00025;
    private static final double MAX_POSITIVE_INTEGRAL = 0.08;
    private static final double MAX_NEGATIVE_INTEGRAL = 0.30;
    private static final double RPM_FILTER_ALPHA = 0.55;
    private static final double CONTROL_PERIOD_S = 0.040;

    // Shot recovery: anticipate rising RPM near target; taper power before overshoot.
    // Keep the normal PI gains and steady-speed power calibration unchanged.
    private static final double RECOVERY_WINDOW_RPM = 200.0;
    private static final int RECOVERY_LOOKAHEAD_DEFAULT_MS = 80;
    private static final int RECOVERY_LOOKAHEAD_MIN_MS = 0;
    private static final int RECOVERY_LOOKAHEAD_MAX_MS = 200;
    private static final int RECOVERY_LOOKAHEAD_STEP_MS = 10;
    private int recoveryLookaheadMs = RECOVERY_LOOKAHEAD_DEFAULT_MS;
    private boolean recoveryTuneLatched = true; // release both buttons before accepting a press
    private static final double RECOVERY_MAX_LEAD_RPM = 75.0;
    private static final double RECOVERY_MIN_RISE_RPM_PER_S = 200.0;
    private static final double STARTUP_POWER_RAMP_PER_S = 0.60;
    private static final double OVERSPEED_COAST_RPM = 130.0;
    private static final double OVERSPEED_RESUME_RPM = 30.0;
    private static final double RPM_READY_BAND = 20.0;
    private static final double RPM_RAW_BAND = 50.0;
    private static final double RPM_READY_TIME_MS = 350.0;

    private double targetRPM = DEFAULT_TARGET_RPM;
    private double actualRPM = 0;
    private double filteredRPM = 0;
    private double previousControlRPM = 0;
    private double shooterPower = 0;
    private double integratedPower = 0;
    private boolean filterInitialized = false;
    private boolean shooterOn = false;
    private boolean shooterFault = false;
    private boolean overspeedCoasting = false;
    private boolean rpmInRange = false;
    private boolean rpmReady = false;
    private final ElapsedTime controlTimer = new ElapsedTime();
    private final ElapsedTime spinupTimer = new ElapsedTime();
    private final ElapsedTime stableTimer = new ElapsedTime();

    // GATE POSITION DEFAULTS: set GATE_DEFAULT_OPEN to the desired open position.
    // The gate starts CLOSED (0.189) and opens to 0.349 when Y is held.
    // Legal GATE_DEFAULT_OPEN range with current limits: 0.209 through 0.500.
    private static final double GATE_CLOSED = 0.189;
    private static final double GATE_DEFAULT_OPEN = 0.349;
    private static final double GATE_TRAVEL_STEP = 0.010;
    private static final double GATE_TRAVEL_MIN = 0.020;
    private static final double GATE_TRAVEL_MAX = 0.311;
    // Keep live gamepad tuning as a travel offset from the closed position.
    private double gateTravel = Range.clip(GATE_DEFAULT_OPEN - GATE_CLOSED,
            GATE_TRAVEL_MIN, GATE_TRAVEL_MAX);
    private static final double STICK_CLOSED = 0.80;
    private static final double STICK_OPEN = 0.20;
    private boolean stickOpen = false;
    private boolean gatePushing = false;

    private static final double NORMAL_SPEED = 1.0;
    private static final double PRECISION_SPEED = 0.25;
    private static final double DRIVE_DEADBAND = 0.08;

    // STRAIGHT DRIVE COMPENSATION (forward AND reverse).
    // Start at 1.00, then reduce the gain of a faster wheel in 0.01-0.02 steps.
    // 0.98 means 2% less longitudinal power. Example: left side too fast =
    // lower both FRONT_LEFT_FORWARD_GAIN and BACK_LEFT_FORWARD_GAIN slightly.
    // Leave strafe, manual turn, and IMU auto-aim power unchanged.
    private static final double FRONT_LEFT_FORWARD_GAIN = 1.00;
    private static final double BACK_LEFT_FORWARD_GAIN = 1.00;
    private static final double FRONT_RIGHT_FORWARD_GAIN = 1.00;
    private static final double BACK_RIGHT_FORWARD_GAIN = 1.00;
    private int driveController = 1;
    private boolean precisionDrive = false;
    private boolean precisionTurn = false;

    private enum IntakeMode { OFF, FORWARD, REVERSE }
    private static final double INTAKE_TIMEOUT_S = 10.0;
    private static final double INTAKE_REVERSE_PAUSE_S = 0.15;
    private IntakeMode intakeMode = IntakeMode.OFF;
    private boolean intakeTimedOut = false;
    private boolean intakeRequireRelease = false;
    private boolean intakeReversalPending = false;
    private final ElapsedTime intakeTimer = new ElapsedTime();
    private final ElapsedTime reversalTimer = new ElapsedTime();

    private boolean lastA1, lastA2, lastB1, lastB2;
    private boolean lastUp1, lastUp2, lastDown1, lastDown2;
    private boolean lastBack1, lastBack2;
    private static final double LOW_BATTERY_V = 11.5;
    private static final double CRITICAL_BATTERY_V = 11.0;
    private boolean detailsPage = false;
    private final ElapsedTime screenTimer = new ElapsedTime();
    // ---------------- BIOBUZZ VISION / AIM ----------------
    private enum Alliance { NOT_SELECTED, RED, BLUE }
    private Alliance alliance = Alliance.NOT_SELECTED;
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTags;
    private String cameraStatus = "OPENING";
    private double cameraFps = 0;

    // Measured from camera lens to horizontal ball release centerline (inches).
    // Update if the camera is moved. Assumes no camera roll.
    private static final double SHOOTER_OFFSET_RIGHT_IN = 4.5;
    private static final double SHOOTER_OFFSET_FORWARD_IN = 1.5;
    private static final double CAMERA_PITCH_UP_DEG = 45.0; // approximate measured tilt; refine on robot
    // These are persistent Java defaults. Optional INIT calibration is session-only.
    private static final double CAMERA_YAW_LEFT_DEG = 0.0;
    private static final double CAMERA_HORIZONTAL_SCALE = 1.0;
    private double calibratedCameraYawDeg = CAMERA_YAW_LEFT_DEG;
    private double calibratedRangeScale = CAMERA_HORIZONTAL_SCALE;
    // Desired horizontal distance from the ball release centerline to HIVE.
    // This is a driver guidance reference only; tune it using shot tests.
    private static final double DESIRED_SHOT_DISTANCE_IN = 60.0;
    // Physical tape-measure calibration distance (not a shooting setpoint):
    // horizontal distance from the ball release point to the HIVE mouth center.
    private static final double CALIBRATION_DISTANCE_IN = 35.0;
    private static final double STRAFE_GUIDE_DEADBAND_IN = 1.0;
    private static final double RANGE_GUIDE_DEADBAND_IN = 2.0;

    // Require a repeatable stationary cluster before trusting its guidance.
    private static final int VISION_WINDOW = 7;
    private static final int VISION_MIN_INLIERS = 5;
    private static final double RANGE_SPREAD_IN = 3.0;
    private static final double BEARING_SPREAD_DEG = 1.5;
    private static final double HEIGHT_SPREAD_IN = 3.0;
    private static final long VISION_MAX_AGE_NS = 250_000_000L;
    private static final long VISION_WINDOW_AGE_NS = 1_300_000_000L;

    // IMU heading is positive CCW/left. Use the exact orientation of the REV hub.
    private static final String IMU_NAME = "imu";
    private static final RevHubOrientationOnRobot.LogoFacingDirection IMU_LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    private static final RevHubOrientationOnRobot.UsbFacingDirection IMU_USB =
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
    private IMU imu;
    private boolean imuInitialized, imuValid;
    private double imuYaw, imuRate;
    private long imuReadNs, lastImuAttemptNs;
    private String imuStatus = "NOT INITIALIZED";
    private static final long IMU_READ_PERIOD_NS = 20_000_000L;
    private static final long IMU_MAX_AGE_NS = 100_000_000L;

    // Small one-direction IMU steps, slow and rate-damped. Never reverse
    // within the same hold, even if a camera estimate changes direction.
    private static final double AIM_DEADBAND_DEG = 2.0;         // camera validation tolerance
    private static final double AIM_IMU_TOLERANCE_DEG = 0.75;
    private static final double AIM_MAX_STEP_DEG = 4.0;
    private static final double AIM_MAX_PLAN_DEG = 35.0;
    private static final double AIM_MAX_FINAL_CORRECTION_DEG = 3.0;
    private static final double AIM_MAX_VALIDATION_RESIDUAL_DEG = 8.0;
    private static final double AIM_KP = 0.040;
    private static final double AIM_KD = 0.0018;
    private static final double AIM_MIN_POWER = 0.09;
    private static final double AIM_MAX_POWER = 0.15;
    private static final double AIM_COAST_LEAD_S = 0.035;
    private static final double AIM_STATIONARY_RATE_DEG_S = 4.0;
    // Positive manual turn is right. Positive IMU/camera yaw is left.
    private static final double AIM_TURN_SIGN = -1.0;
    private static final long AIM_SETTLE_NS = 180_000_000L;
    private static final long AIM_STEP_TIMEOUT_NS = 800_000_000L;
    private static final long AIM_SESSION_TIMEOUT_NS = 8_000_000_000L;
    private static final int AIM_MAX_STEPS = 16;
    private static final int AIM_MAX_CAMERA_CORRECTIONS = 1;

    private enum AimPhase { IDLE, ACQUIRE, TURN_STEP, STEP_SETTLE, VALIDATE, DONE, FAILED }
    private AimPhase aimPhase = AimPhase.IDLE;
    private double planOriginYaw, planTargetYaw, planDirection;
    private double stepOriginYaw, stepTargetYaw, stepDirection;
    private double firstPlanDirection, firstPlanYaw;
    private int aimSteps, cameraCorrections;
    private long aimSessionStartNs, stepStartNs, settleEndNs;
    private boolean aimWasHeld, aimNeedsRelease, aimBrakeEnabled;
    private DcMotor.ZeroPowerBehavior[] previousDriveZero;
    private String aimStatus = "MANUAL";
    private long lastManualMotionNs;

    // One-point calibration is optional, in INIT only. Requires EXACTLY
    // CALIBRATION_DISTANCE_IN, measured horizontally from ball exit to HIVE mouth.
    // A one-second hold queues a calibration; result stays visible until retried.
    private static final long CALIBRATION_HOLD_NS = 1_000_000_000L;
    private static final long CALIBRATION_CAPTURE_TIMEOUT_NS = 6_000_000_000L;
    private static final long INIT_DISPLAY_PERIOD_NS = 650_000_000L;
    private static final long INIT_CAMERA_STATUS_DEBOUNCE_NS = 750_000_000L;
    private long calibrationHoldStartNs, calibrationDeadlineNs;
    private boolean calibrationConsumed, calibrationRequested, calibrationSucceeded;
    private String calibrationStatus = "NOT CALIBRATED";
    private boolean initCameraReady, initCameraCandidate;
    private long initCameraCandidateSinceNs;

    private static class HivePose {
        final String name;
        final int visibility;
        final double cameraDistance, cameraBearing, shooterDistance, shooterBearing, roll;
        final double cameraX, cameraY, cameraZ, cameraDistance3D, elevation, pitch, yaw;
        final double cameraGroundDistance, targetHeightAboveLens;
        final double rawLevelX, rawLevelY, shooterX, shooterY;
        final long receiptNs;
        HivePose(String name, int visibility, double cameraDistance, double cameraBearing,
                 double shooterDistance, double shooterBearing, double roll, long receiptNs,
                 double cameraX, double cameraY, double cameraZ,
                 double elevation, double pitch, double yaw,
                 double cameraGroundDistance, double targetHeightAboveLens,
                 double rawLevelX, double rawLevelY, double shooterX, double shooterY) {
            this.name = name;
            this.visibility = visibility;
            this.cameraDistance = cameraDistance;
            this.cameraBearing = cameraBearing;
            this.shooterDistance = shooterDistance;
            this.shooterBearing = shooterBearing;
            this.roll = roll;
            this.receiptNs = receiptNs;
            this.cameraX = cameraX;
            this.cameraY = cameraY;
            this.cameraZ = cameraZ;
            this.cameraDistance3D = Math.hypot(cameraDistance, cameraZ);
            this.elevation = elevation;
            this.pitch = pitch;
            this.yaw = yaw;
            this.cameraGroundDistance = cameraGroundDistance;
            this.targetHeightAboveLens = targetHeightAboveLens;
            this.rawLevelX = rawLevelX;
            this.rawLevelY = rawLevelY;
            this.shooterX = shooterX;
            this.shooterY = shooterY;
        }
    }

    private final List<HivePose> poseWindow = new ArrayList<>();
    private HivePose latestPose;
    // Raw clusters from the latest processed frame, including those not eligible
    // for aiming. Diagnostic-only; never used to command the drivetrain.
    private List<AprilTagDetection> visibleDetections = new ArrayList<>();
    private long visibleFrameNs;
    private boolean visionStable;
    private int visionInliers;
    private double stableDistance, stableBearing, stableX, stableY;
    private double stableRawLevelX, stableRawLevelY, stableGround, stableHeight, stableSlant;
    private String lockedHive;

    @Override
    public void runOpMode() {
        initializeHardware();
        try {
            initializeImu();
            initializeVision();
            runInitSetup();
            if (isStopRequested()) return;
            controlTimer.reset();
            screenTimer.reset();
            // A held aim button from INIT must be released after START.
            aimNeedsRelease = gamepad1.dpad_right || gamepad2.dpad_right;
            if (aimNeedsRelease) aimStatus = "RELEASE AIM AFTER START";
            clearPoseWindow();
            while (opModeIsActive()) {
                updateButtons();
                updateShooter();
                updateShooterStatus();
                updateIntakeAndServos();
                updateDrive();
                updateDashboard();
                idle();
            }
        } finally {
            stopAllMotors();
            restoreDriveZeroBehavior();
            gate.setPosition(GATE_CLOSED);
            if (visionPortal != null) {
                try { visionPortal.close(); } catch (RuntimeException ignored) { }
            }
        }
    }

    private void initializeHardware() {
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        backRight = hardwareMap.get(DcMotor.class, "backRight");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        ballPusher = hardwareMap.get(DcMotor.class, "ballPusher");
        gate = hardwareMap.get(Servo.class, "gate");
        stick = hardwareMap.get(Servo.class, "stick");
        initializeFlowerServos();

        backLeft.setDirection(DcMotor.Direction.FORWARD);
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.FORWARD);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        shooter.setDirection(DcMotor.Direction.REVERSE);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setPower(0);
        ballPusher.setPower(0);
        gate.setPosition(GATE_CLOSED);
        stick.setPosition(STICK_CLOSED);
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);
        telemetry.setMsTransmissionInterval(200);
    }

    // The two flower servos are optional so missing new config cannot prevent
    // manual TeleOp. Both are required for synchronized movement.
    private void initializeFlowerServos() {
        try {
            flower1 = hardwareMap.get(Servo.class, "flower1");
            flower2 = hardwareMap.get(Servo.class, "flower2");
            if (flower1 == flower2) {
                flowerStatus = "CHECK TWO DISTINCT SERVOS";
                return;
            }
            flowerServosReady = true;
            // getPosition is the last SDK command, not a measured horn angle.
            // Reuse a valid last right-servo command; otherwise start near center.
            double right = flower1.getPosition();
            if (finite(right) && right >= FLOWER_TEST_MIN && right <= FLOWER_TEST_MAX) {
                flowerTestPosition = right;
            }
            flowerStatus = "READY - NOT MOVED";
        } catch (RuntimeException e) {
            flowerServosReady = false;
            flowerStatus = "CHECK flower1 / flower2 CONFIG";
        }
    }

    private void updateFlowerJogInInit(long now) {
        boolean up = (gamepad1.start && gamepad1.dpad_up)
                || (gamepad2.start && gamepad2.dpad_up);
        boolean down = (gamepad1.start && gamepad1.dpad_down)
                || (gamepad2.start && gamepad2.dpad_down);
        int direction = up == down ? 0 : up ? 1 : -1;
        if (!flowerServosReady || direction == 0) {
            lastFlowerJogDirection = 0;
            return;
        }
        if (calibrationRequested) {
            lastFlowerJogDirection = 0;
            return; // Keep the robot stationary during vision capture.
        }
        if (direction == lastFlowerJogDirection
                && now - lastFlowerJogNs < FLOWER_JOG_PERIOD_NS) return;
        lastFlowerJogDirection = direction;
        lastFlowerJogNs = now;
        double next = Range.clip(flowerTestPosition + direction * FLOWER_JOG_STEP,
                FLOWER_TEST_MIN, FLOWER_TEST_MAX);
        if (flowerCommanded && next == flowerTestPosition) return;
        try {
            // Same logical command and same control iteration for both servos.
            flower1.setPosition(next);
            flower2.setPosition(FLOWER2_REVERSED ? 1.0 - next : next);
            flowerTestPosition = next;
            flowerCommanded = true;
            flowerStatus = "HOLDING POSITION";
        } catch (RuntimeException e) {
            flowerServosReady = false;
            flowerStatus = "SERVO ERROR - STOP AND CHECK";
        }
    }

    private void updateInitCameraIndicator(long now) {
        boolean stable = alliance != Alliance.NOT_SELECTED && visionStable && latestPose != null
                && now - latestPose.receiptNs <= VISION_MAX_AGE_NS;
        if (stable != initCameraCandidate) {
            initCameraCandidate = stable;
            initCameraCandidateSinceNs = now;
        }
        if (now - initCameraCandidateSinceNs >= INIT_CAMERA_STATUS_DEBOUNCE_NS) {
            initCameraReady = initCameraCandidate;
        }
    }

    // INIT: restore the master gate trim/preview alongside Android vision and flowers.
    // Drivetrain, shooter and intake remain off.
    private void runInitSetup() {
        long nextDisplayNs = 0;
        boolean previousUp = false;
        boolean previousDown = false;
        gatePushing = false;
        gate.setPosition(GATE_CLOSED);
        while (!isStarted() && !isStopRequested()) {
            long now = System.nanoTime();
            // Refresh INIT immediately when the setting changes.
            if (updateRecoveryLookaheadInInit()) nextDisplayNs = 0;

            boolean red = gamepad1.dpad_left || gamepad2.dpad_left;
            boolean blue = gamepad1.dpad_right || gamepad2.dpad_right;
            Alliance selected = red && !blue ? Alliance.RED
                    : blue && !red ? Alliance.BLUE : alliance;
            if (selected != alliance && !calibrationRequested) {
                alliance = selected;
                latestPose = null;
                clearPoseWindow();
                initCameraReady = false;
                initCameraCandidate = false;
                initCameraCandidateSinceNs = now;
            }

            // Unmodified D-pad UP/DOWN adjusts gate travel just like Reyansh.
            // START + D-pad UP/DOWN is reserved for the two flower servos.
            boolean up = (gamepad1.dpad_up && !gamepad1.start)
                    || (gamepad2.dpad_up && !gamepad2.start);
            boolean down = (gamepad1.dpad_down && !gamepad1.start)
                    || (gamepad2.dpad_down && !gamepad2.start);
            if (up && !previousUp && !down) changeGateTravel(+1);
            else if (down && !previousDown && !up) changeGateTravel(-1);
            previousUp = up;
            previousDown = down;

            // Master gate preview: Y hold opens, release closes; shooter off.
            gatePushing = gamepad1.y || gamepad2.y;
            gate.setPosition(gatePushing ? gateOpenPosition() : GATE_CLOSED);

            readImu(now);
            updateFlowerJogInInit(now);
            boolean flowerSettled = lastFlowerJogNs == 0
                    || now - lastFlowerJogNs >= AIM_SETTLE_NS;
            updateVision(now, flowerSettled &&
                    (!imuValid || Math.abs(imuRate) <= AIM_STATIONARY_RATE_DEG_S));
            updateCalibrationInInit(now);
            updateInitCameraIndicator(now);

            // Camera processing and servo jog continue at full loop speed.
            // The display updates slowly and only shows stable instructions.
            if (now >= nextDisplayNs) {
                nextDisplayNs = now + INIT_DISPLAY_PERIOD_NS;
                telemetry.clearAll();
                telemetry.addLine(color("<b>25879 | BEFORE START</b>", "#55BBFF"));
                telemetry.addLine(color("<b>SHOOTER RECOVERY: " + recoveryLookaheadMs
                        + " ms (default " + RECOVERY_LOOKAHEAD_DEFAULT_MS + ")</b>", "#51DF99"));
                telemetry.addLine("X (Square) -10 | B (Circle) +10 ms");
                telemetry.addLine("Press and release for each step. Release before START.");
                telemetry.addLine("1. D-pad LEFT = RED | RIGHT = BLUE");
                telemetry.addLine(color("Alliance: " + (alliance == Alliance.NOT_SELECTED
                                ? "CHOOSE RED OR BLUE" : alliance.toString()),
                        alliance == Alliance.RED ? "#FF5964"
                                : alliance == Alliance.BLUE ? "#55BBFF" : "#FFD166"));
                telemetry.addLine(String.format(Locale.US,
                        "2. Measure %.0f in horizontally:", CALIBRATION_DISTANCE_IN));
                telemetry.addLine("Ball exit to center of HIVE mouth.");
                telemetry.addLine("Point shooter at mouth center.");
                telemetry.addLine("3. Hold A for 1 sec; keep robot still.");
                if (calibrationRequested) {
                    telemetry.addLine(color("<b>CALIBRATING... WAIT</b>", "#FFD166"));
                } else if (calibrationSucceeded) {
                    telemetry.addLine(color("<b>CALIBRATION SAVED FOR THIS RUN</b>", "#51DF99"));
                    telemetry.addLine("35 in reference set. Ready to START.");
                } else {
                    telemetry.addLine(color("Camera: " + (initCameraReady ? "READY"
                            : "WAIT FOR HIVE"), initCameraReady ? "#51DF99" : "#FFD166"));
                    telemetry.addLine("CAL: " + calibrationStatus);
                }
                telemetry.addLine(color("<b>FLOWERS: START + UP/DOWN (hold)</b>", "#55BBFF"));
                if (flowerServosReady) {
                    telemetry.addLine(mono(String.format(Locale.US,
                            "Both %.3f | %s", flowerTestPosition,
                            flowerCommanded ? "HOLD" : "NOT COMMANDED")));
                    if (FLOWER2_REVERSED) telemetry.addLine("Left servo mirrored");
                } else telemetry.addLine(color(flowerStatus, "#FF5964"));
                telemetry.addLine(color("<b>GATE: UP/DOWN | Hold Y to preview</b>", "#55BBFF"));
                telemetry.addLine(mono(String.format(Locale.US,
                        "Closed %.3f | Open %.3f | Travel %.3f",
                        GATE_CLOSED, gateOpenPosition(), gateTravel)));
                telemetry.addLine("No balls during gate preview. START = match.");
                telemetry.update();
            }
            sleep(40);
        }
        gatePushing = false;
        gate.setPosition(GATE_CLOSED);
        // Flowers retain the final test command. No match flower controls yet.
        // Latch existing controls so held INIT buttons do not trigger actions.
        lastUp1 = gamepad1.dpad_up;
        lastUp2 = gamepad2.dpad_up;
        lastDown1 = gamepad1.dpad_down;
        lastDown2 = gamepad2.dpad_down;
        lastA1 = gamepad1.a;
        lastA2 = gamepad2.a;
        lastB1 = gamepad1.b;
        lastB2 = gamepad2.b;
        lastBack1 = gamepad1.back;
        lastBack2 = gamepad2.back;
    }

    // X/B in INIT changes recovery lookahead one step per button press.
    // Both gamepads work; release both buttons to arm the next adjustment.
    private boolean updateRecoveryLookaheadInInit() {
        boolean decrease = gamepad1.x || gamepad2.x;
        boolean increase = gamepad1.b || gamepad2.b;
        if (!decrease && !increase) {
            recoveryTuneLatched = false;
            return false;
        }
        if (recoveryTuneLatched) return false;
        recoveryTuneLatched = true;
        if (increase == decrease) return false; // opposing commands: no change
        int before = recoveryLookaheadMs;
        recoveryLookaheadMs = Math.max(RECOVERY_LOOKAHEAD_MIN_MS,
                Math.min(RECOVERY_LOOKAHEAD_MAX_MS, recoveryLookaheadMs
                        + (increase ? RECOVERY_LOOKAHEAD_STEP_MS : -RECOVERY_LOOKAHEAD_STEP_MS)));
        return recoveryLookaheadMs != before;
    }

    private double gateOpenPosition() {
        return Range.clip(GATE_CLOSED + gateTravel, 0.0, 1.0);
    }

    private void changeGateTravel(int steps) {
        gateTravel = Range.clip(gateTravel + steps * GATE_TRAVEL_STEP,
                GATE_TRAVEL_MIN, GATE_TRAVEL_MAX);
    }

    private void updateButtons() {
        boolean a = (gamepad1.a && !lastA1) || (gamepad2.a && !lastA2);
        if (a) { shooterOn = !shooterOn; resetShooterControl(); }
        lastA1 = gamepad1.a;
        lastA2 = gamepad2.a;

        boolean b = (gamepad1.b && !lastB1) || (gamepad2.b && !lastB2);
        if (b) {
            stickOpen = !stickOpen;
            stick.setPosition(stickOpen ? STICK_OPEN : STICK_CLOSED);
        }
        lastB1 = gamepad1.b;
        lastB2 = gamepad2.b;

        updateIntakeCommand(gamepad1.x || gamepad2.x,
                gamepad1.dpad_left || gamepad2.dpad_left);

        boolean up = gamepad1.dpad_up || gamepad2.dpad_up;
        boolean down = gamepad1.dpad_down || gamepad2.dpad_down;
        boolean upPressed = (gamepad1.dpad_up && !lastUp1)
                || (gamepad2.dpad_up && !lastUp2);
        boolean downPressed = (gamepad1.dpad_down && !lastDown1)
                || (gamepad2.dpad_down && !lastDown2);
        // RB switches D-pad UP/DOWN from shooter RPM to gate travel trim.
        boolean gateTrim = gamepad1.right_bumper || gamepad2.right_bumper;
        if (upPressed && !down) {
            if (gateTrim) changeGateTravel(+1);
            else {
                targetRPM = Math.min(MAX_TARGET_RPM, targetRPM + RPM_STEP);
                resetReadiness();
            }
        } else if (downPressed && !up) {
            if (gateTrim) changeGateTravel(-1);
            else {
                targetRPM = Math.max(MIN_TARGET_RPM, targetRPM - RPM_STEP);
                resetReadiness();
            }
        }
        lastUp1 = gamepad1.dpad_up;
        lastUp2 = gamepad2.dpad_up;
        lastDown1 = gamepad1.dpad_down;
        lastDown2 = gamepad2.dpad_down;

        updateDetailsButton();
    }

    private void updateDetailsButton() {
        boolean back = (gamepad1.back && !lastBack1)
                || (gamepad2.back && !lastBack2);
        if (back) detailsPage = !detailsPage;
        lastBack1 = gamepad1.back;
        lastBack2 = gamepad2.back;
    }

    private void updateIntakeCommand(boolean forwardHeld, boolean reverseHeld) {
        if (!forwardHeld && !reverseHeld) {
            intakeMode = IntakeMode.OFF;
            intakeReversalPending = false;
            intakeRequireRelease = false;
            return;
        }
        if (intakeRequireRelease || (forwardHeld && reverseHeld)) {
            intakeMode = IntakeMode.OFF;
            intakeReversalPending = false;
            return;
        }
        IntakeMode requested = forwardHeld ? IntakeMode.FORWARD : IntakeMode.REVERSE;
        if (intakeMode != requested) {
            boolean reversing = intakeMode != IntakeMode.OFF;
            intakeMode = requested;
            intakeTimedOut = false;
            intakeTimer.reset();
            intakeReversalPending = reversing;
            if (reversing) reversalTimer.reset();
        }
    }

    private void resetReadiness() {
        gatePushing = false;
        if (gate != null) gate.setPosition(GATE_CLOSED);
        rpmInRange = false;
        rpmReady = false;
        stableTimer.reset();
    }

    private void resetShooterControl() {
        resetReadiness();
        filterInitialized = false;
        previousControlRPM = 0;
        integratedPower = 0;
        overspeedCoasting = false;
        shooterFault = false;
        controlTimer.reset();
        spinupTimer.reset();
        if (!shooterOn) {
            shooterPower = 0;
            shooter.setPower(0);
        } else {
            shooterPower = START_POWER;
            shooter.setPower(shooterPower);
        }
    }

    // Software PI speed control with anti-windup and overspeed coast.
    private void updateShooter() {
        actualRPM = Math.abs(shooter.getVelocity()) * 60.0 / TICKS_PER_MOTOR_REV;

        if (shooterOn && !shooterFault && spinupTimer.seconds() > 1.5
                && actualRPM < 100.0 && shooterPower >= 0.50) {
            shooterFault = true;
            shooter.setPower(0);
            shooterPower = 0;
            resetReadiness();
        }
        if (!shooterOn || shooterFault || targetRPM <= 0) {
            shooterPower = 0;
            integratedPower = 0;
            previousControlRPM = actualRPM;
            overspeedCoasting = false;
            shooter.setPower(0);
            return;
        }

        double elapsed = controlTimer.seconds();
        if (elapsed < CONTROL_PERIOD_S) return;
        controlTimer.reset();
        double dt = Range.clip(elapsed, 0.01, 0.15);

        // Use consecutive controller samples, not repeated reads inside the main loop.
        double riseRateRPM = filterInitialized
                ? (actualRPM - previousControlRPM) / elapsed : 0.0;
        previousControlRPM = actualRPM;
        if (!filterInitialized) {
            filteredRPM = actualRPM;
            filterInitialized = true;
        } else {
            filteredRPM += RPM_FILTER_ALPHA * (actualRPM - filteredRPM);
        }

        // After a shot the filter lags behind the rising raw RPM. Near target,
        // use the faster of the two readings to avoid continuing to add power.
        boolean recoveringNearTarget = actualRPM >= targetRPM - RECOVERY_WINDOW_RPM
                && actualRPM > filteredRPM && riseRateRPM > RECOVERY_MIN_RISE_RPM_PER_S;
        double recoveryLeadRPM = recoveringNearTarget
                ? Range.clip((riseRateRPM - RECOVERY_MIN_RISE_RPM_PER_S)
                             * (recoveryLookaheadMs / 1000.0), 0.0, RECOVERY_MAX_LEAD_RPM)
                : 0.0;
        // React immediately if raw RPM reaches/exceeds the target too.
        double controlRPM = recoveringNearTarget || actualRPM >= targetRPM
                ? Math.max(filteredRPM, actualRPM) : filteredRPM;
        double error = targetRPM - controlRPM;
        // Bounded derivative-on-measurement damping; no active reverse braking.
        double proportionalError = error - recoveryLeadRPM;
        double feedForward = Range.clip(START_POWER
                        + (targetRPM - DEFAULT_TARGET_RPM) / NOMINAL_FREE_RPM,
                0.0, 1.0);
        double upperLimit = Range.clip(START_POWER
                        + spinupTimer.seconds() * STARTUP_POWER_RAMP_PER_S,
                START_POWER, 1.0);

        if (!overspeedCoasting &&
                (filteredRPM > targetRPM + OVERSPEED_COAST_RPM
                        || actualRPM > targetRPM + 220.0)) {
            overspeedCoasting = true;
            integratedPower = Range.clip(
                    Math.min(integratedPower, 0.0) - 0.03,
                    -MAX_NEGATIVE_INTEGRAL, 0.0);
        }
        if (overspeedCoasting
                && filteredRPM <= targetRPM + OVERSPEED_RESUME_RPM
                && actualRPM <= targetRPM + 80.0) {
            overspeedCoasting = false;
        }
        if (overspeedCoasting) {
            shooterPower = 0.0; // FLOAT: coast; does not actively brake.
            shooter.setPower(0.0);
            return;
        }

        if (error < -50.0) {
            integratedPower = Math.min(integratedPower, 0.0);
        }
        double preliminary = feedForward + SHOOTER_KP * proportionalError + integratedPower;
        // Do not accumulate extra integral power while RPM is rapidly recovering.
        // Resume normal integration as soon as the flywheel is no longer rising fast.
        if (!recoveringNearTarget && error > 0.0 && error < 180.0
                && preliminary < upperLimit) {
            integratedPower += SHOOTER_KI_UP * error * dt;
        } else if (error < 0.0 && preliminary > 0.0) {
            integratedPower += SHOOTER_KI_DOWN * error * dt;
        }
        integratedPower = Range.clip(integratedPower,
                -MAX_NEGATIVE_INTEGRAL, MAX_POSITIVE_INTEGRAL);
        shooterPower = Range.clip(feedForward + SHOOTER_KP * proportionalError
                + integratedPower, 0.0, upperLimit);
        shooter.setPower(shooterPower);
    }

    private void updateShooterStatus() {
        if (!shooterOn || shooterFault || targetRPM <= 0) {
            resetReadiness();
            return;
        }
        boolean inBandNow = Math.abs(filteredRPM - targetRPM) <= RPM_READY_BAND
                && Math.abs(actualRPM - targetRPM) <= RPM_RAW_BAND;
        if (inBandNow && !rpmInRange) stableTimer.reset();
        rpmInRange = inBandNow;
        rpmReady = inBandNow && stableTimer.milliseconds() >= RPM_READY_TIME_MS;
    }

    private String rpmWaitReason() {
        if (!shooterOn) return "OFF";
        if (shooterFault) return "ENCODER / SPIN FAULT";
        if (targetRPM <= 0) return "TARGET 0";
        if (overspeedCoasting) return "OVERSPEED - COAST";
        if (rpmReady) return "READY";
        if (!filterInitialized) return "WAITING FOR FIRST RPM SAMPLE";
        if (!finite(actualRPM) || !finite(filteredRPM)) return "INVALID RPM";
        if (Math.abs(filteredRPM - targetRPM) > RPM_READY_BAND) {
            return filteredRPM < targetRPM ? "BELOW TARGET" : "ABOVE TARGET";
        }
        if (Math.abs(actualRPM - targetRPM) > RPM_RAW_BAND) return "RAW RPM OUTSIDE BAND";
        if (rpmInRange) return String.format(Locale.US, "STABILIZING %.0f/%.0f ms",
                stableTimer.milliseconds(), RPM_READY_TIME_MS);
        return "WAITING FOR RPM";
    }

    private void updateIntakeAndServos() {
        if (intakeMode != IntakeMode.OFF && intakeTimer.seconds() >= INTAKE_TIMEOUT_S) {
            intakeMode = IntakeMode.OFF;
            intakeTimedOut = true;
            intakeRequireRelease = true;
            intakeReversalPending = false;
        }
        if (intakeReversalPending && reversalTimer.seconds() < INTAKE_REVERSE_PAUSE_S) {
            ballPusher.setPower(0.0);
        } else if (intakeMode == IntakeMode.FORWARD) {
            intakeReversalPending = false;
            ballPusher.setPower(1.0);
        } else if (intakeMode == IntakeMode.REVERSE) {
            intakeReversalPending = false;
            ballPusher.setPower(-1.0);
        } else {
            ballPusher.setPower(0.0);
        }
        // Gate is deliberately MANUAL: Y while held, no RPM interlock.
        gatePushing = (gamepad1.y || gamepad2.y);
        gate.setPosition(gatePushing ? gateOpenPosition() : GATE_CLOSED);
    }

    private void updateDrive() {
        double p1 = Math.max(Math.abs(gamepad1.left_stick_y),
                Math.max(Math.abs(gamepad1.left_stick_x),
                        Math.abs(gamepad1.right_stick_x)));
        double p2 = Math.max(Math.abs(gamepad2.left_stick_y),
                Math.max(Math.abs(gamepad2.left_stick_x),
                        Math.abs(gamepad2.right_stick_x)));
        boolean usePad2 = p1 <= DRIVE_DEADBAND && p2 > DRIVE_DEADBAND;
        driveController = usePad2 ? 2 : 1;
        double forward = -(usePad2 ? gamepad2.left_stick_y : gamepad1.left_stick_y);
        double strafe = (usePad2 ? gamepad2.left_stick_x : gamepad1.left_stick_x) * 1.1;
        double turn = usePad2 ? gamepad2.right_stick_x : gamepad1.right_stick_x;
        if (Math.abs(forward) < DRIVE_DEADBAND) forward = 0;
        if (Math.abs(strafe) < DRIVE_DEADBAND) strafe = 0;
        if (Math.abs(turn) < DRIVE_DEADBAND) turn = 0;
        // Front-facing stick buttons replace rear triggers.
        precisionDrive = gamepad1.left_stick_button || gamepad2.left_stick_button;
        precisionTurn = gamepad1.right_stick_button || gamepad2.right_stick_button;

        long now = System.nanoTime();
        readImu(now);
        boolean movingManually = p1 > DRIVE_DEADBAND || p2 > DRIVE_DEADBAND;
        boolean aimHeld = gamepad1.dpad_right || gamepad2.dpad_right;
        if (movingManually) lastManualMotionNs = now;

        if (!aimHeld) {
            if (aimWasHeld || aimPhase != AimPhase.IDLE) cancelAim(now);
            aimNeedsRelease = false;
            aimWasHeld = false;
            aimPhase = AimPhase.IDLE;
            aimStatus = "MANUAL";
            lockedHive = null;
        } else if (movingManually || gatePushing) {
            aimNeedsRelease = true;
            cancelAim(now);
            aimStatus = movingManually ? "MANUAL OVERRIDE" : "GATE HELD";
        }

        boolean autoActive = aimHeld && !aimNeedsRelease;
        if (autoActive && !aimWasHeld) {
            aimWasHeld = true;
            aimPhase = AimPhase.ACQUIRE;
            aimSessionStartNs = now;
            aimSteps = 0;
            cameraCorrections = 0;
            firstPlanDirection = 0;
            lockedHive = null;
        }

        boolean cameraStationary = !movingManually
                && aimPhase != AimPhase.TURN_STEP
                && aimPhase != AimPhase.STEP_SETTLE
                && now >= settleEndNs && now - lastManualMotionNs >= AIM_SETTLE_NS
                && (!imuValid || Math.abs(imuRate) <= AIM_STATIONARY_RATE_DEG_S);
        updateVision(now, cameraStationary);

        if (!autoActive) {
            applyDrive(forward, strafe, turn);
            return;
        }

        precisionDrive = false;
        precisionTurn = false;
        if (alliance == Alliance.NOT_SELECTED) {
            failAim("SELECT ALLIANCE IN INIT", now);
            return;
        }
        if (!imuValid || now - imuReadNs > IMU_MAX_AGE_NS) {
            failAim("IMU UNAVAILABLE", now);
            return;
        }
        if (aimPhase == AimPhase.DONE || aimPhase == AimPhase.FAILED) {
            if (aimPhase == AimPhase.DONE) {
                // Report changed/lost vision, but remain stopped until release.
                aimStatus = visionStable && latestPose != null
                        && lockedHive != null && lockedHive.equals(latestPose.name)
                        && Math.abs(stableBearing) <= AIM_DEADBAND_DEG
                        ? "ALIGNED" : "ALIGNMENT UNVERIFIED - RELEASE";
            }
            applyDrive(0, 0, 0);
            return; // no camera chasing/reversing after a decision
        }
        if (now - aimSessionStartNs > AIM_SESSION_TIMEOUT_NS) {
            failAim("AIM TIMEOUT - RELEASE", now);
            return;
        }

        switch (aimPhase) {
            case TURN_STEP:
                // Once a step starts, the CAMERA DOES NOT steer it. The IMU
                // controls the short fixed heading change even if vision jitters.
                runImuStep(now);
                return;
            case STEP_SETTLE:
                applyDrive(0, 0, 0);
                if (now < settleEndNs || Math.abs(imuRate) > AIM_STATIONARY_RATE_DEG_S) return;
                double remain = headingDelta(planTargetYaw, imuYaw);
                if (Math.abs(remain) <= AIM_IMU_TOLERANCE_DEG
                        || Math.signum(remain) != planDirection) {
                    // Stop on overshoot; never reverse to chase the IMU target.
                    aimPhase = AimPhase.VALIDATE;
                    clearPoseWindow();
                    aimStatus = "CAMERA VALIDATING";
                    return;
                }
                // Do not start additional steps if the original target was lost.
                if (latestPose == null || !lockedHive.equals(latestPose.name)
                        || now - latestPose.receiptNs > VISION_MAX_AGE_NS) {
                    aimStatus = "TARGET LOST - WAITING";
                    return;
                }
                startImuStep(now);
                return;
            case ACQUIRE:
            case VALIDATE:
                applyDrive(0, 0, 0);
                if (!cameraStationary || !visionStable || latestPose == null
                        || now - latestPose.receiptNs > VISION_MAX_AGE_NS) {
                    aimStatus = aimPhase == AimPhase.ACQUIRE
                            ? "WAIT STABLE HIVE" : "CAMERA VALIDATING";
                    return;
                }
                if (lockedHive == null) lockedHive = latestPose.name;
                if (!lockedHive.equals(latestPose.name)) {
                    failAim("HIVE CHANGED - RELEASE", now);
                    return;
                }
                double residual = stableBearing;
                if (Math.abs(residual) <= AIM_DEADBAND_DEG) {
                    aimPhase = AimPhase.DONE;
                    aimStatus = "ALIGNED";
                    return;
                }
                if (aimPhase == AimPhase.ACQUIRE) {
                    if (Math.abs(residual) > AIM_MAX_PLAN_DEG) {
                        failAim("TURN CLOSER MANUALLY", now);
                        return;
                    }
                    firstPlanYaw = imuYaw;
                    firstPlanDirection = Math.signum(residual);
                    enableAimBrake();
                    beginImuPlan(residual, now);
                    return;
                }
                // Validation: permit ONE small same-direction correction only.
                // Opposite direction or a large disagreement means bad vision,
                // uncertain calibration, or overshoot. Stop instead of bouncing.
                if (cameraCorrections >= AIM_MAX_CAMERA_CORRECTIONS
                        || Math.signum(residual) != firstPlanDirection
                        || Math.abs(residual) > AIM_MAX_VALIDATION_RESIDUAL_DEG) {
                    failAim("VERIFY AIM - RELEASE", now);
                    return;
                }
                cameraCorrections++;
                beginImuPlan(Math.copySign(Math.min(Math.abs(residual),
                        AIM_MAX_FINAL_CORRECTION_DEG), residual), now);
                return;
            default:
                applyDrive(0, 0, 0);
        }
    }

    // Signed shortest heading difference, in degrees. Handles +180/-180 wrap.
    private static double headingDelta(double target, double current) {
        return Math.IEEEremainder(target - current, 360.0);
    }

    private void beginImuPlan(double cameraBearing, long now) {
        planOriginYaw = imuYaw;
        planTargetYaw = Math.IEEEremainder(planOriginYaw + cameraBearing, 360.0);
        planDirection = Math.signum(cameraBearing);
        startImuStep(now);
    }

    private void startImuStep(long now) {
        if (aimSteps >= AIM_MAX_STEPS) {
            failAim("STEP LIMIT - RELEASE", now);
            return;
        }
        double remain = headingDelta(planTargetYaw, imuYaw);
        if (Math.abs(remain) <= AIM_IMU_TOLERANCE_DEG
                || Math.signum(remain) != planDirection) {
            aimPhase = AimPhase.VALIDATE;
            clearPoseWindow();
            applyDrive(0, 0, 0);
            return;
        }
        stepOriginYaw = imuYaw;
        stepDirection = Math.signum(remain);
        stepTargetYaw = Math.IEEEremainder(imuYaw + Math.copySign(
                Math.min(Math.abs(remain), AIM_MAX_STEP_DEG), remain), 360.0);
        stepStartNs = now;
        aimSteps++;
        aimPhase = AimPhase.TURN_STEP;
        clearPoseWindow();
        runImuStep(now);
    }

    private void runImuStep(long now) {
        double remaining = stepDirection * headingDelta(stepTargetYaw, imuYaw);
        double progress = stepDirection * headingDelta(imuYaw, stepOriginYaw);
        double alongRate = stepDirection * imuRate;
        if (progress < -0.8) {
            failAim("IMU WRONG DIRECTION", now);
            return;
        }
        if (now - stepStartNs > AIM_STEP_TIMEOUT_NS) {
            failAim("IMU STEP TIMEOUT", now);
            return;
        }
        // Predict stopping distance so that inertia cannot easily carry the
        // drivetrain past the step target. Never command a reverse correction.
        double stopLead = Math.min(1.4, Math.max(0, alongRate) * AIM_COAST_LEAD_S);
        if (remaining <= AIM_IMU_TOLERANCE_DEG + stopLead) {
            applyDrive(0, 0, 0);
            aimPhase = AimPhase.STEP_SETTLE;
            settleEndNs = now + AIM_SETTLE_NS;
            clearPoseWindow();
            aimStatus = "IMU SETTLING";
            return;
        }
        double power = Range.clip(AIM_KP * remaining - AIM_KD * Math.max(0, alongRate),
                AIM_MIN_POWER, AIM_MAX_POWER);
        aimStatus = String.format(Locale.US, "IMU %s %.1f deg",
                stepDirection > 0 ? "LEFT" : "RIGHT", Math.abs(headingDelta(planTargetYaw, imuYaw)));
        applyDrive(0, 0, AIM_TURN_SIGN * stepDirection * power);
    }

    private void cancelAim(long now) {
        applyDrive(0, 0, 0);
        restoreDriveZeroBehavior();
        settleEndNs = now + AIM_SETTLE_NS;
        clearPoseWindow();
        aimPhase = AimPhase.IDLE;
    }

    private void failAim(String reason, long now) {
        applyDrive(0, 0, 0);
        restoreDriveZeroBehavior();
        settleEndNs = now + AIM_SETTLE_NS;
        clearPoseWindow();
        aimPhase = AimPhase.FAILED;
        aimStatus = reason;
    }

    private DcMotor[] driveMotors() {
        return new DcMotor[]{frontLeft, backLeft, frontRight, backRight};
    }

    private void enableAimBrake() {
        if (aimBrakeEnabled) return;
        DcMotor[] motors = driveMotors();
        previousDriveZero = new DcMotor.ZeroPowerBehavior[motors.length];
        for (int i = 0; i < motors.length; i++) previousDriveZero[i] = motors[i].getZeroPowerBehavior();
        aimBrakeEnabled = true;
        for (DcMotor motor : motors) motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    private void restoreDriveZeroBehavior() {
        if (!aimBrakeEnabled) return;
        DcMotor[] motors = driveMotors();
        for (int i = 0; i < motors.length; i++) {
            if (previousDriveZero[i] == DcMotor.ZeroPowerBehavior.BRAKE
                    || previousDriveZero[i] == DcMotor.ZeroPowerBehavior.FLOAT) {
                motors[i].setZeroPowerBehavior(previousDriveZero[i]);
            }
        }
        aimBrakeEnabled = false;
    }

    private void initializeImu() {
        try {
            try { imu = hardwareMap.get(IMU.class, IMU_NAME); }
            catch (RuntimeException e) {
                List<IMU> imus = hardwareMap.getAll(IMU.class);
                if (imus.size() == 1) imu = imus.get(0);
                else { imuStatus = "CONFIGURE IMU AS imu"; return; }
            }
            imuInitialized = imu.initialize(new IMU.Parameters(
                    new RevHubOrientationOnRobot(IMU_LOGO, IMU_USB)));
            imuStatus = imuInitialized ? "INITIALIZED" : "INITIALIZATION FAILED";
        } catch (RuntimeException e) {
            imuInitialized = false;
            imuStatus = "IMU INIT ERROR";
        }
    }

    private void readImu(long now) {
        if (!imuInitialized || imu == null) { imuValid = false; return; }
        if (now - lastImuAttemptNs < IMU_READ_PERIOD_NS) return;
        lastImuAttemptNs = now;
        try {
            double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            double rate = imu.getRobotAngularVelocity(AngleUnit.DEGREES).zRotationRate;
            imuValid = finite(yaw) && finite(rate) && Math.abs(rate) < 500.0;
            if (imuValid) {
                imuYaw = yaw;
                imuRate = rate;
                imuReadNs = now;
                imuStatus = "OK";
            } else imuStatus = "INVALID IMU DATA";
        } catch (RuntimeException e) {
            imuValid = false;
            imuStatus = "IMU READ ERROR";
        }
    }

    private void applyDrive(double forward, double strafe, double turn) {
        double ds = precisionDrive ? PRECISION_SPEED : NORMAL_SPEED;
        double ts = precisionTurn ? PRECISION_SPEED : NORMAL_SPEED;
        // Apply each gain only to the longitudinal component, before shared
        // normalization so no motor exceeds +/-1 and wheel ratios are preserved.
        double fl = forward * ds * FRONT_LEFT_FORWARD_GAIN + turn * ts + strafe * ds;
        double bl = forward * ds * BACK_LEFT_FORWARD_GAIN + turn * ts - strafe * ds;
        double fr = forward * ds * FRONT_RIGHT_FORWARD_GAIN - turn * ts - strafe * ds;
        double br = forward * ds * BACK_RIGHT_FORWARD_GAIN - turn * ts + strafe * ds;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(bl)),
                Math.max(Math.abs(fr), Math.abs(br))));
        frontLeft.setPower(fl / max);
        backLeft.setPower(bl / max);
        frontRight.setPower(fr / max);
        backRight.setPower(br / max);
    }

    // Camera failure never prevents manual TeleOp.
    private void initializeVision() {
        try {
            List<WebcamName> webcams = hardwareMap.getAll(WebcamName.class);
            if (webcams.isEmpty()) {
                cameraStatus = "NO WEBCAM CONFIGURED";
                return;
            }
            aprilTags = new AprilTagProcessor.Builder()
                    .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                    .setDrawTagOutline(true)
                    .setDrawTagID(true)
                    .build();
            aprilTags.setDecimation(1);
            // C270 built-in lens calibration is 640x480. Do not use 720p
            // with these calibration values or force a different model's intrinsics.
            visionPortal = new VisionPortal.Builder()
                    .setCamera(webcams.get(0))
                    .setCameraResolution(new Size(640, 480))
                    .addProcessor(aprilTags)
                    .enableLiveView(false)
                    .build();
            cameraStatus = "OPENING";
        } catch (RuntimeException e) {
            cameraStatus = "CAMERA INIT FAILED: " + e.getClass().getSimpleName();
            aprilTags = null;
        }
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }

    private void clearPoseWindow() {
        poseWindow.clear();
        visionStable = false;
        visionInliers = 0;
    }

    private boolean allianceMatches(String name) {
        if (alliance == Alliance.NOT_SELECTED) return true; // preview only
        String upper = name.toUpperCase(Locale.US);
        return alliance == Alliance.RED ? upper.startsWith("R") : upper.startsWith("B");
    }

    private HivePose convertCluster(AprilTagDetection detection, long now) {
        if (!(detection instanceof AprilTagClusterDetection) || detection.ftcPose == null) return null;
        AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
        if (cluster.metadata == null || cluster.metadata.name == null) return null;
        String name = cluster.metadata.name;
        if (!allianceMatches(name)) return null;
        if (lockedHive != null && !lockedHive.equals(name)) return null;
        double x = detection.ftcPose.x;
        double y = detection.ftcPose.y;
        double z = detection.ftcPose.z;
        double roll = detection.ftcPose.roll;
        double camBearing = detection.ftcPose.bearing;
        // Upright scoring cells only; extra margin near +/-90 deg.
        if (!finite(x) || !finite(y) || !finite(z) || !finite(roll)
                || !finite(camBearing) || y <= 0 || Math.abs(roll) >= 80.0) return null;

        // Convert camera coordinates to level robot coordinates (right, forward, up).
        // Camera pitch is positive looking up, yaw positive looking left.
        double pitch = Math.toRadians(CAMERA_PITCH_UP_DEG);
        double yaw = Math.toRadians(calibratedCameraYawDeg);
        double levelY = y * Math.cos(pitch) - z * Math.sin(pitch);
        double levelZ = y * Math.sin(pitch) + z * Math.cos(pitch);
        double robotX = calibratedRangeScale * (x * Math.cos(yaw) - levelY * Math.sin(yaw));
        double robotY = calibratedRangeScale * (x * Math.sin(yaw) + levelY * Math.cos(yaw));
        double shooterX = robotX - SHOOTER_OFFSET_RIGHT_IN;
        double shooterY = robotY - SHOOTER_OFFSET_FORWARD_IN;
        double distance = Math.hypot(shooterX, shooterY);
        double bearing = Math.toDegrees(Math.atan2(-shooterX, shooterY));
        // Only aim forward and within a sane on-field operating range.
        if (!finite(distance) || !finite(bearing) || shooterY <= 0
                || distance < 12 || distance > 144) return null;
        return new HivePose(name, cluster.percentClusterFound,
                Math.hypot(x, y), camBearing, distance, bearing, roll, now,
                x, y, z, detection.ftcPose.elevation,
                detection.ftcPose.pitch, detection.ftcPose.yaw,
                Math.hypot(robotX, robotY), levelZ, x, levelY, shooterX, shooterY);
    }

    private void updateVision(long now, boolean collectStationary) {
        if (!collectStationary) clearPoseWindow();
        if (visionPortal == null || aprilTags == null) {
            visibleDetections = new ArrayList<>();
            latestPose = null;
            clearPoseWindow();
            return;
        }
        try {
            VisionPortal.CameraState state = visionPortal.getCameraState();
            cameraStatus = state.toString();
            if (state != VisionPortal.CameraState.STREAMING) {
                visibleDetections = new ArrayList<>();
                latestPose = null;
                clearPoseWindow();
                cameraFps = 0;
                return;
            }
            // null = no new processed frame; empty = new frame without a target.
            List<AprilTagDetection> fresh = aprilTags.getFreshDetections();
            if (fresh == null) {
                if (now - visibleFrameNs > VISION_MAX_AGE_NS && !visibleDetections.isEmpty()) {
                    visibleDetections = new ArrayList<>();
                }
                if (latestPose == null || now - latestPose.receiptNs > VISION_MAX_AGE_NS) {
                    latestPose = null;
                    clearPoseWindow();
                }
                return;
            }
            visibleDetections = fresh;
            visibleFrameNs = now;
            HivePose best = null;
            for (AprilTagDetection detection : fresh) {
                HivePose pose = convertCluster(detection, now);
                if (pose == null) continue;
                // Retain the same target if it is still visible; otherwise favor
                // a centered target with sufficient visibility, without hopping.
                if (latestPose != null && pose.name.equals(latestPose.name)) {
                    best = pose;
                    break;
                }
                if (best == null || pose.visibility > best.visibility
                        || (pose.visibility == best.visibility
                        && Math.abs(pose.shooterBearing) < Math.abs(best.shooterBearing))) {
                    best = pose;
                }
            }
            if (best == null) {
                latestPose = null;
                clearPoseWindow();
                return;
            }
            if (latestPose == null || !best.name.equals(latestPose.name)) clearPoseWindow();
            latestPose = best;
            if (!collectStationary) return;
            poseWindow.add(best);
            while (poseWindow.size() > VISION_WINDOW
                    || now - poseWindow.get(0).receiptNs > VISION_WINDOW_AGE_NS) {
                poseWindow.remove(0);
                if (poseWindow.isEmpty()) break;
            }
            evaluatePoseWindow();
        } catch (RuntimeException e) {
            visibleDetections = new ArrayList<>();
            latestPose = null;
            clearPoseWindow();
            cameraStatus = "VISION ERROR: " + e.getClass().getSimpleName();
        }
    }

    private double median(double[] values) {
        Arrays.sort(values);
        int middle = values.length / 2;
        return values.length % 2 == 0 ? (values[middle - 1] + values[middle]) / 2.0
                : values[middle];
    }

    private void evaluatePoseWindow() {
        visionStable = false;
        visionInliers = 0;
        int n = poseWindow.size();
        if (n < VISION_WINDOW) return;
        double[] ranges = new double[n], bearings = new double[n], heights = new double[n];
        for (int i = 0; i < n; i++) {
            HivePose p = poseWindow.get(i);
            ranges[i] = p.shooterDistance;
            bearings[i] = p.shooterBearing;
            heights[i] = p.targetHeightAboveLens;
        }
        double md = median(ranges), mb = median(bearings), mh = median(heights);
        double minD = Double.POSITIVE_INFINITY, maxD = Double.NEGATIVE_INFINITY;
        double minB = Double.POSITIVE_INFINITY, maxB = Double.NEGATIVE_INFINITY;
        double minH = Double.POSITIVE_INFINITY, maxH = Double.NEGATIVE_INFINITY;
        List<HivePose> inliers = new ArrayList<>();
        boolean latestInlier = false;
        for (int i = 0; i < n; i++) {
            HivePose p = poseWindow.get(i);
            if (Math.abs(p.shooterDistance - md) <= RANGE_SPREAD_IN
                    && Math.abs(p.shooterBearing - mb) <= BEARING_SPREAD_DEG
                    && Math.abs(p.targetHeightAboveLens - mh) <= HEIGHT_SPREAD_IN) {
                inliers.add(p);
                minD = Math.min(minD, p.shooterDistance);
                maxD = Math.max(maxD, p.shooterDistance);
                minB = Math.min(minB, p.shooterBearing);
                maxB = Math.max(maxB, p.shooterBearing);
                minH = Math.min(minH, p.targetHeightAboveLens);
                maxH = Math.max(maxH, p.targetHeightAboveLens);
                if (i == n - 1) latestInlier = true;
            }
        }
        visionInliers = inliers.size();
        visionStable = visionInliers >= VISION_MIN_INLIERS && latestInlier
                && maxD - minD <= RANGE_SPREAD_IN && maxB - minB <= BEARING_SPREAD_DEG
                && maxH - minH <= HEIGHT_SPREAD_IN;
        if (!visionStable) return;

        // Filter Cartesian components together; calculate angle and range from
        // the same filtered vector. No independent, contradictory outputs.
        double[] xs = new double[visionInliers], ys = new double[visionInliers];
        double[] rawXs = new double[visionInliers], rawYs = new double[visionInliers];
        double[] zs = new double[visionInliers], slants = new double[visionInliers];
        for (int i = 0; i < visionInliers; i++) {
            HivePose p = inliers.get(i);
            xs[i] = p.shooterX; ys[i] = p.shooterY;
            rawXs[i] = p.rawLevelX; rawYs[i] = p.rawLevelY;
            zs[i] = p.targetHeightAboveLens; slants[i] = p.cameraDistance3D;
        }
        stableX = median(xs); stableY = median(ys);
        stableDistance = Math.hypot(stableX, stableY);
        stableBearing = Math.toDegrees(Math.atan2(-stableX, stableY));
        stableRawLevelX = median(rawXs); stableRawLevelY = median(rawYs);
        stableGround = Math.hypot(stableX + SHOOTER_OFFSET_RIGHT_IN,
                stableY + SHOOTER_OFFSET_FORWARD_IN);
        stableHeight = median(zs); stableSlant = median(slants);
    }

    private void updateCalibrationInInit(long now) {
        // Hold A for one second to queue calibration. Driver can release A and
        // read the result; capture waits up to six seconds for a stable target.
        boolean held = gamepad1.a || gamepad2.a;
        if (!held) {
            calibrationHoldStartNs = 0;
            calibrationConsumed = false;
        } else if (!calibrationConsumed && !calibrationRequested) {
            if (calibrationHoldStartNs == 0) calibrationHoldStartNs = now;
            if (now - calibrationHoldStartNs >= CALIBRATION_HOLD_NS) {
                calibrationConsumed = true;
                if (alliance == Alliance.NOT_SELECTED) {
                    calibrationStatus = "FIRST CHOOSE RED OR BLUE";
                    calibrationSucceeded = false;
                    return;
                }
                calibrationRequested = true;
                calibrationSucceeded = false;
                calibrationDeadlineNs = now + CALIBRATION_CAPTURE_TIMEOUT_NS;
                calibrationStatus = "CALIBRATING - WAIT";
                // Only use new stationary frames after the request.
                latestPose = null;
                clearPoseWindow();
                return;
            }
        }
        if (!calibrationRequested) return;
        if (now >= calibrationDeadlineNs) {
            calibrationRequested = false;
            calibrationStatus = "NO STABLE HIVE - TRY A AGAIN";
            return;
        }

        boolean flowerSettled = lastFlowerJogNs == 0
                || now - lastFlowerJogNs >= AIM_SETTLE_NS;
        if (!visionStable || latestPose == null || !flowerSettled
                || now - latestPose.receiptNs > VISION_MAX_AGE_NS
                || (imuValid && Math.abs(imuRate) > AIM_STATIONARY_RATE_DEG_S)) return;

        // The center of the launch line is the physical measuring origin.
        // Expected camera-to-HIVE vector includes both measured offsets.
        double expectedX = SHOOTER_OFFSET_RIGHT_IN;
        double expectedY = CALIBRATION_DISTANCE_IN + SHOOTER_OFFSET_FORWARD_IN;
        double measured = Math.hypot(stableRawLevelX, stableRawLevelY);
        double scale = Math.hypot(expectedX, expectedY) / measured;
        double expectedBearing = Math.toDegrees(Math.atan2(-expectedX, expectedY));
        double observedBearing = Math.toDegrees(Math.atan2(-stableRawLevelX, stableRawLevelY));
        double trim = headingDelta(expectedBearing, observedBearing);
        calibrationRequested = false;
        if (!finite(scale) || scale < 0.75 || scale > 1.30 || Math.abs(trim) > 15.0) {
            calibrationStatus = "CHECK 35 IN / CENTER - TRY A AGAIN";
            return;
        }
        calibratedRangeScale = scale;
        calibratedCameraYawDeg = trim;
        calibrationSucceeded = true;
        calibrationStatus = String.format(Locale.US,
                "%.0f in | scale %.3f | yaw %+.2f",
                CALIBRATION_DISTANCE_IN, scale, trim);
        latestPose = null;
        clearPoseWindow();
    }

    // Positive FTC bearing means LEFT; negative means RIGHT. The camera angle
    // is raw; the shooter angle accounts for lens-to-ball-release offsets.
    private String bearingDirection(double angle, double deadband) {
        if (!finite(angle)) return "UNKNOWN";
        if (Math.abs(angle) <= deadband) return "CENTER";
        return angle > 0 ? "LEFT" : "RIGHT";
    }

    private String movementGuide(double inches, double deadband,
                                 String positive, String negative, String ok) {
        if (!finite(inches)) return "--";
        if (Math.abs(inches) <= deadband) return ok;
        return String.format(Locale.US, "%s %.1f in",
                inches > 0 ? positive : negative, Math.abs(inches));
    }

    private void addVisionTelemetry(boolean details) {
        // FPS read only on dashboard updates, not on each drivetrain iteration.
        if (visionPortal != null) {
            try { cameraFps = visionPortal.getFps(); }
            catch (RuntimeException ignored) { cameraFps = 0; }
        }
        if (latestPose == null) {
            telemetry.addLine(color("HIVE: NO VALID TARGET", "#FFD166"));
        } else {
            telemetry.addLine(color("HIVE: " + latestPose.name + " | " + latestPose.visibility
                            + "% | " + (visionStable ? "STABLE EST" : "UNSTABLE"),
                    visionStable ? "#51DF99" : "#FFD166"));
            if (visionStable) {
                telemetry.addLine(mono(String.format(Locale.US,
                        "CAM 3D %.1f | GROUND %.1f in", stableSlant, stableGround)));
                String turn = Math.abs(stableBearing) <= AIM_DEADBAND_DEG ? "AIM CENTER"
                        : String.format(Locale.US, "TURN %s %.1f deg",
                        stableBearing > 0 ? "LEFT" : "RIGHT", Math.abs(stableBearing));
                telemetry.addLine(mono(String.format(Locale.US, "SHOT EST %.1f in | %s",
                        stableDistance, turn)));
                String side = movementGuide(stableX, STRAFE_GUIDE_DEADBAND_IN,
                        "RIGHT", "LEFT", "SIDE OK");
                String range = movementGuide(stableY - DESIRED_SHOT_DISTANCE_IN,
                        RANGE_GUIDE_DEADBAND_IN, "FWD", "BACK", "RANGE OK");
                telemetry.addLine(color(mono(side + " | " + range), "#51DF99"));
            } else {
                telemetry.addLine("Range / movement: WAIT STABLE");
            }
            if (details) {
                telemetry.addLine(mono(String.format(Locale.US,
                        "RAW CAM XYZ %+.1f / %+.1f / %+.1f in",
                        latestPose.cameraX, latestPose.cameraY, latestPose.cameraZ)));
                telemetry.addLine(mono(String.format(Locale.US,
                        "RAW 3D %.1f | corrected ground %.1f",
                        latestPose.cameraDistance3D, latestPose.cameraGroundDistance)));
                telemetry.addLine(mono(String.format(Locale.US,
                        "Raw HIVE above lens %.1f | cam pitch %.1f",
                        latestPose.targetHeightAboveLens, CAMERA_PITCH_UP_DEG)));
                telemetry.addLine(mono(String.format(Locale.US,
                        "RAW shot XY %+.1f / %.1f in | bearing %+.1f",
                        latestPose.shooterX, latestPose.shooterY, latestPose.shooterBearing)));
                telemetry.addLine(mono(String.format(Locale.US,
                        "Tag yaw %+.1f | pitch %+.1f | roll %+.1f",
                        latestPose.yaw, latestPose.pitch, latestPose.roll)));
                if (visionStable) telemetry.addLine(mono(String.format(Locale.US,
                        "Filtered shot X %+.1f / Y %.1f | HIVE height %.1f",
                        stableX, stableY, stableHeight)));
            }
        }
        if (details) {
            telemetry.addLine(mono(String.format(Locale.US, "CAL scale %.3f | yaw %+.2f deg",
                    calibratedRangeScale, calibratedCameraYawDeg)));
            telemetry.addLine(imuValid ? mono(String.format(Locale.US,
                    "IMU yaw %+.1f | rate %+.1f deg/s", imuYaw, imuRate)) : "IMU: " + imuStatus);
            if (aimWasHeld && aimSteps > 0) {
                telemetry.addLine(mono(String.format(Locale.US,
                        "IMU origin %.1f | target %.1f | step %.1f",
                        firstPlanYaw, planTargetYaw, stepTargetYaw)));
            }
        }
        if (details) {
            telemetry.addLine(mono(String.format(Locale.US,
                    "Camera %.1f FPS | fresh frames %d/%d | inliers %d",
                    cameraFps, poseWindow.size(), VISION_WINDOW, visionInliers)));
            telemetry.addLine("Bearing: + LEFT | - RIGHT; visibility = tags found");
            int clusters = 0;
            if (System.nanoTime() - visibleFrameNs <= VISION_MAX_AGE_NS) {
                for (AprilTagDetection detection : visibleDetections) {
                    if (!(detection instanceof AprilTagClusterDetection)) continue;
                    AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                    if (cluster.metadata == null || cluster.metadata.name == null) continue;
                    clusters++;
                    String name = cluster.metadata.name;
                    if (detection.ftcPose == null) {
                        telemetry.addLine(name + " | NO POSE");
                        continue;
                    }
                    double roll = detection.ftcPose.roll;
                    String orientation = !finite(roll) ? "UNKNOWN"
                            : Math.abs(roll) < 80 ? "UPRIGHT"
                              : Math.abs(roll) >= 90 ? "INVERTED" : "TILTED";
                    telemetry.addLine(mono(String.format(Locale.US,
                            "%s %d%% | %s | %+.1f deg%s",
                            name, cluster.percentClusterFound, orientation,
                            detection.ftcPose.bearing,
                            allianceMatches(name) ? "" : " OTHER ALLIANCE")));
                }
            }
            if (clusters == 0) telemetry.addLine("No HIVE clusters in current frame");
        }
        if (!isStarted()) return;
        telemetry.addLine(color("AIM: " + aimStatus + (imuValid ? "" : " | NO IMU"),
                aimStatus.equals("ALIGNED") ? "#51DF99" : "#55BBFF"));
    }

    @SuppressLint("DefaultLocale")
    private void updateDashboard() {
        if (screenTimer.milliseconds() < 200) return;
        screenTimer.reset();
        double volts = readBatteryVoltage();
        double amps = detailsPage ? readShooterAmps() : Double.NaN;
        String reason = rpmWaitReason();
        String stateColor = rpmReady ? "#51DF99"
                : shooterFault ? "#FF5964" : shooterOn ? "#FFD166" : "#9BA9BB";
        String batteryState = Double.isNaN(volts) ? "N/A"
                : volts < CRITICAL_BATTERY_V ? "CRITICAL"
                  : volts < LOW_BATTERY_V ? "LOW" : "OK";
        String batteryColor = Double.isNaN(volts) ? "#9BA9BB"
                : volts < CRITICAL_BATTERY_V ? "#FF5964"
                  : volts < LOW_BATTERY_V ? "#FFD166" : "#51DF99";

        telemetry.clearAll();
        telemetry.addLine(color("<b>25879 | " + alliance + "</b>", "#55BBFF"));
        telemetry.addLine(color("<big><b>" + (rpmReady ? "READY TO SHOOT"
                : shooterOn ? reason : "SHOOTER OFF") + "</b></big>", stateColor));
        telemetry.addLine(mono(String.format(Locale.US, "RPM %.0f / %.0f | ERR %+.0f",
                actualRPM, targetRPM, actualRPM - targetRPM)));
        addVisionTelemetry(detailsPage);
        telemetry.addLine("INTAKE " + intakeStatusText() + " " + intakeCountdownText()
                + " | GATE " + status(gatePushing, "OPEN", "CLOSED")
                + " | STICK " + status(stickOpen, "OPEN", "CLOSED"));
        telemetry.addLine(mono(String.format(Locale.US, "PWR %.0f%% | BAT %sV ",
                shooterPower * 100, fmt(volts, 1))) + color(batteryState, batteryColor));
        if (detailsPage) {
            telemetry.addLine(mono(String.format(Locale.US, "Filtered %.1f | I-term %+.4f | %sA",
                    filteredRPM, integratedPower, fmt(amps, 1))));
            telemetry.addLine(mono(String.format(Locale.US,
                    "Ready: +/-%.0f filtered, +/-%.0f raw, %.0f ms",
                    RPM_READY_BAND, RPM_RAW_BAND, RPM_READY_TIME_MS)));
            telemetry.addLine("Shooter recovery lookahead: " + recoveryLookaheadMs + " ms");
            telemetry.addLine(mono(String.format(Locale.US, "Gate open %.3f | travel %.3f",
                    gateOpenPosition(), gateTravel)));
            telemetry.addLine(mono(String.format(Locale.US,
                    "Drive gains FL %.2f BL %.2f FR %.2f BR %.2f",
                    FRONT_LEFT_FORWARD_GAIN, BACK_LEFT_FORWARD_GAIN,
                    FRONT_RIGHT_FORWARD_GAIN, BACK_RIGHT_FORWARD_GAIN)));
            telemetry.addLine("GP" + driveController + " | L3/R3 precision | RB+Dpad gate trim");
        }
        telemetry.addLine("BACK: " + (detailsPage ? "MATCH" : "DETAILS") + " | Y: GATE");
        telemetry.update();
    }

    private String intakeStatusText() {
        if (intakeTimedOut) return "AUTO OFF (10s)";
        if (intakeMode == IntakeMode.FORWARD) return "FORWARD";
        if (intakeMode == IntakeMode.REVERSE) return "REVERSE";
        return "OFF";
    }

    @SuppressLint("DefaultLocale")
    private String intakeCountdownText() {
        if (intakeTimedOut) return "0.0s";
        if (intakeMode == IntakeMode.OFF) return "--";
        return String.format("%.1fs", Math.max(0.0,
                INTAKE_TIMEOUT_S - intakeTimer.seconds()));
    }

    private String status(boolean enabled, String yes, String no) {
        return color(enabled ? yes : no, enabled ? "#51DF99" : "#9BA9BB");
    }

    private String color(String content, String hex) {
        return "<font color='" + hex + "'>" + content + "</font>";
    }

    private String mono(String content) {
        return "<font face='monospace'>" + content + "</font>";
    }

    private String fmt(double value, int digits) {
        if (Double.isNaN(value)) return "--";
        return String.format(digits == 1 ? "%.1f" : "%.2f", value);
    }

    private double readBatteryVoltage() {
        double lowest = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double volts = sensor.getVoltage();
            if (volts > 0 && volts < lowest) lowest = volts;
        }
        return lowest == Double.POSITIVE_INFINITY ? Double.NaN : lowest;
    }

    private double readShooterAmps() {
        try {
            return shooter.getCurrent(CurrentUnit.AMPS);
        } catch (RuntimeException e) {
            return Double.NaN;
        }
    }

    private void stopAllMotors() {
        frontLeft.setPower(0);
        backLeft.setPower(0);
        frontRight.setPower(0);
        backRight.setPower(0);
        shooter.setPower(0);
        ballPusher.setPower(0);
    }
}
