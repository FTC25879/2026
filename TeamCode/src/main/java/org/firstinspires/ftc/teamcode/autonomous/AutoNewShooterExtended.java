package org.firstinspires.ftc.teamcode.autonomous;


import android.content.SharedPreferences;
import android.util.Size;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.math.BigDecimal;
import java.util.List;
import java.util.Locale;

/**
 * HELIX #25879 - New Shooter Extended autonomous (BIOBUZZ 2026-2027).
 *
 * Symmetric 18x18 in field model (144x144 in field, 24 in tiles, audience = South):
 *   RED:  Start (63, 9) [C1, facing S], Shoot (63, 17), Nearest Flower D1/E1 (96, 0),
 *         Opposite Shoot (63, 127), Park A5 Loading Zone (9, 105).
 *   BLUE: Start (81, 135) [D6, facing N], Shoot (81, 127), Nearest Flower B6/C6 (48, 144),
 *         Opposite Shoot (81, 17), Park F2 Loading Zone (135, 39).
 *
 * Robot axes in move(forwardIn, strafeRightIn):
 *   +forwardIn     = chassis BACKWARD (shooter side)
 *   -forwardIn     = chassis FORWARD  (intake + flower adapter side)
 *   -strafeRightIn = chassis RIGHT
 *   +strafeRightIn = chassis LEFT
 *
 * Sequence:
 *   1. Drive 8 in backward to shooting spot and shoot 4 pre-loaded Pollen (with shake + wait).
 *   2. Go to nearest Flower (LEFT 33 in, lower flower adapter, FORWARD 8 in with intake ON,
 *      collect Pollen, raise adapter, return BACKWARD 8 in, RIGHT 33 in to shooting spot).
 *   3. Check AprilTag cluster (optional webcam; missing camera safely takes fallback branch):
 *      - Tag FOUND:     shoot up to 4 more balls -> normal Park (RIGHT 28, BACK 88, RIGHT 26).
 *      - Tag NOT FOUND: drive underneath Hive frame (110 in) -> turn 180 deg -> shoot up to 4
 *                       balls from opposite side -> Park (LEFT 54, BACK 22).
 *   4. Time-budget guards reserve time so the robot always attempts to Park before 30 s.
 */
@Autonomous(name = "R03 - New Shooter Extended", group = "Helix")
public class AutoNewShooterExtended extends LinearOpMode {

    // ---------- Driver-adjustable during INIT ----------
    private static final double DEFAULT_FIRST_FORWARD_IN = 12.0;
    private static final double DEFAULT_SHOOTER_RPM = 2450.0;
    // Original Auto Shooter distance reference (24 + 58 = 82 inches).
    // Keep the reference separate from the new 12-inch starting setting.
    private static final double DISTANCE_REFERENCE_IN = 24.0;
    private double baseDistanceIn = 67.0;
    private double firstForwardIn = DEFAULT_FIRST_FORWARD_IN;
    private double targetRPM = DEFAULT_SHOOTER_RPM;
    private boolean lastUp, lastDown, lastLeft, lastRight, lastA, lastB;

    private static final long FAST_SHOT_INTERVAL_MS = 700; // nominal gate-open to gate-open
    private static final long POST_SHAKE_WAIT_MS = 500; // after forward/backward jog ends
    private static final double POST_SHAKE_JOG_IN = 0.0;
    private static final double POST_SHAKE_JOG_POWER = 0.65;
    private static final int POST_SHAKE_JOG_TOLERANCE_TICKS = 5;
    private static final long POST_SHAKE_JOG_LEG_TIMEOUT_MS = 800;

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

    // ---------- Field path ----------
    private static final double FIRST_DRIVE_POWER = 0.85; // reduced from 1.0 to limit startup current sag during spin-up
    private static final double REPOSITION_POWER = 0.85;
    private static final double LEFT_FIRST_IN = 24.0;
    private static final double LEFT_LAST_IN = 24.0;

    // ---------- Extended BIOBUZZ field geometry (144x144 in field, 18x18 in robot) ----------
    // Start edge is 48 in (4 ft) from the Flower 1 / Loading Zone wall -> center 57 in from wall:
    //   RED:  Start (57, 9)  -> Shoot (57, 21)  -> Opp. Shoot (57, 123) -> Park (9, 105)
    //   BLUE: Start (87, 135)-> Shoot (87, 123) -> Opp. Shoot (87, 21)  -> Park (135, 39)
    private static final double FIELD_SIZE_IN = 144.0;
    private static final double ROBOT_SIZE_IN = 18.0;
    private static final double ROBOT_HALF_IN = ROBOT_SIZE_IN / 2.0; // 9.0 in
    private static final double RED_START_X_IN = 57.0, RED_START_Y_IN = 9.0;
    private static final double BLUE_START_X_IN = 87.0, BLUE_START_Y_IN = 135.0;

    // Own-half Flower near Loading Zone (same robot-local offset for RED & BLUE):
    //   BLUE: F4/F5 wall seam at (144, 96) -> 48 in from corner wall; staged at (123, 96) (12 in clear of wall)
    //   RED:  A2/A3 wall seam at (0, 48)   -> 48 in from corner wall; staged at (21, 48) (12 in clear of wall)
    //   Back distance is computed dynamically by flowerBackIn() so the Flower stays fixed when firstForwardIn changes.
    private static final double FLOWER_WALL_ROW_IN = 48.0;
    private static final double FLOWER_STRAFE_RIGHT_IN = 36.0; // nominal 57 -> 21 in from wall
    private static final double FLOWER_DIAG_EXTRA_RIGHT_IN = 3.0; // pulled back 3 in from 6.0 for safer turning & arm lowering
    private static final double FLOWER_DIAG_BACK_ADJUST_IN = 4.0;  // +0.5 in from 3.5 to center Flower 1 alignment
    private static final double FLOWER_APPROACH_FORWARD_IN = 12.0; // +3 in for extra standoff + 1 in deeper into Flower 1
    private static final double FLOWER_DRIVE_POWER = 1.0;
    private static final double FLOWER_INTAKE_POWER = 0.90;       // strong pull-through torque without slamming at full 1.0
    private static final double FLOWER_INTAKE_BURP_POWER = -0.50; // firm enough to break a jam (still <~half a turn)
    private static final long FLOWER_INTAKE_BURP_MS = 160;        // hard-capped reverse pulse before shaking back
    private static final double INTAKE_JAM_AMPS = 4.5;            // log1225: normal 0.9-1.4 A, jam 6.2-9.99 A
    private static final int INTAKE_JAM_MAX_TICKS = 20;           // log1225: normal +300..+400 ticks/150ms, jam -1..0
    private static final long INTAKE_JAM_CONFIRM_NS = 150_000_000L; // sustained stall >=150 ms ignores 1-frame startup spike
    private static final double INTAKE_UNJAM_POWER = -0.60;       // brief reverse pulse to clear wedged Pollen
    private static final long INTAKE_UNJAM_MS = 180;
    private static final long INTAKE_UNJAM_COOLDOWN_MS = 350;
    private static final int INTAKE_UNJAM_MAX_RETRIES = 3;
    private static final double INTAKE_REVERSE_SHOOTER_RPM = 300.0;
    private static final double INTAKE_REVERSE_MAX_DUTY = 0.45;
    private static final double OPPOSITE_LANE_SHIFT_IN = 5.0;     // adjusted for 3 in extra standoff -> x=111 (BLUE) / x=33 (RED)
    private static final double OPPOSITE_LANE_TO_SHOOT2_IN = 26.5; // -0.5 in from 27.0
    private static final double OPPOSITE_RUN_EXTRA_IN = 9.0;       // pulled back 1.5 in from 10.5 (FWD 84.0 in)
    private static final double OPPOSITE_STRAFE_FWD_BIAS = 0.10;   // cancels ~4 in backward drift during RIGHT strafe
    private static final double PARK_SHIFT_TOWARD_WALL_IN = 6.0;   // parks in F2/A5 half nearest perpendicular wall (y=33 BLUE / y=111 RED)
    private static final double SECOND_FLOWER_LEFT_IN = 9.0;      // BLUE: D1/E1 (87 -> 96); RED: B6/C6 (57 -> 48)
    private static final long FLOWER_LOWER_MS = 450;
    private static final long FLOWER_INTAKE_MS = 2000;
    private static final double FLOWER_SHAKE_BACK_IN = 1.5; // quick back/forward pump to unstick bridged Pollen
    private static final long FLOWER_INTAKE_PHASE_MS = 650;
    private static final long SECOND_FLOWER_INTAKE_MS = 1500;
    private static final long FLOWER_RAISE_MS = 350;
    private boolean intakeReverseActive;
    private boolean stopIntakeAtMidpoint;
    private long lastIntakeAmpLogNs;
    private double intakePeakAmps;
    private int lastIntakeLogPos;
    private long intakeJamSinceNs;
    private long intakeUnjamUntilNs;
    private long intakeUnjamCooldownUntilNs;
    private int intakeUnjamCount;
    private boolean intakeUnjamming;
    private int revLastPos;
    private long revLastNs;
    private boolean hasInitialYaw;
    private double initialImuYaw;

    // Opposite-side crossing underneath center Hive frame (49.46 in wide, 30.6 in tall clearance).
    // Robot at x=63 (Red) / x=81 (Blue) spans 54..72 (Red) / 72..90 (Blue), clearing foot bars by ~6.7 in.
    private static final double UNDER_HIVE_DRIVE_POWER = 0.85;
    private static final double TURN_180_MIN_POWER = 0.20;
    private static final double TURN_180_MAX_POWER = 0.90;
    private static final double TURN_180_KP = 0.022;
    private static final double TURN_180_KD = 0.002;
    private static final double TURN_180_TOLERANCE_DEG = 2.5;
    private static final long TURN_180_STABLE_MS = 0;
    private static final long TURN_180_TIMEOUT_MS = 2200;

    // Time budgets so the robot always attempts to Park before the 30.0 s limit.
    private static final double PARK_RESERVE_SAME_SIDE_SEC = 5.5;
    private static final double PARK_RESERVE_OPPOSITE_SIDE_SEC = 2.8;
    private static final double MIN_TIME_FOR_FLOWER_SEC = 10.0;
    private static final double MIN_TIME_FOR_SECOND_FLOWER_SEC = 6.0;
    private static final double MIN_TIME_FOR_UNDER_HIVE_SEC = 8.5;

    // Optional Flower adapter servos (same hardware names & calibrated positions as DualV31).
    private static final double FLOWER1_STANDING_POSITION = 0.75;
    private static final double FLOWER1_DOWN_POSITION = 0.15;
    private static final double FLOWER2_STANDING_POSITION = 0.75;
    private static final double FLOWER2_DOWN_POSITION = 0.15;
    private static final boolean FLOWER2_REVERSED = false;

    // Optional AprilTag camera check (same C270 640x480 cluster setup as DualV31).
    // Disabled (false) to save CPU, USB bandwidth, battery, and INIT time while camera is unused in Auto.
    // To re-enable the webcam & AprilTag pipeline later, simply flip VISION_ENABLED back to true.
    private static final boolean VISION_ENABLED = false;
    private enum AllianceFilter { ANY, RED, BLUE }
    private AllianceFilter allianceFilter = AllianceFilter.ANY;
    private boolean lastX;
    private static final long APRILTAG_CHECK_MS = 300;
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTags;
    private String cameraStatus = "OFF";
    private String initTagPreview = "WAITING";
    private long initTagSeenNs = 0;
    private String aprilTagCheckStatus = "NOT CHECKED";
    private String branchTaken = "INITIAL ONLY";

    // EXAMPLE: 20:1 REV HD Hex drive motor (560 output ticks/rev), 96mm wheels.
    // Verify motor gearing and actual wheel size; then calibrate on the floor.
    private static final double DRIVE_TICKS_PER_INCH = 560.0 / (Math.PI * (96.0 / 25.4));
    // Mecanum strafe loses distance due to sliding; adjust from measured travel.
    private static final double STRAFE_MULTIPLIER = 1.15;
    private static final int POSITION_TOLERANCE_TICKS = 12; // ~0.25 in (was 25 ticks = ~0.53 in early stop)

    // ---------- Shooter: standalone Predictive V2 runtime controller ----------
    private static final double MAX_RPM_WAIT_SEC = 3.0; // FIRST shot only
    private static final double SECOND_VOLLEY_RPM_WAIT_SEC = 2.0;
    private static final double PER_SHOT_RPM_WAIT_SEC = 1.5;
    private static final double SHOOT_RPM_TOLERANCE = 10.0; // only shoot when within targetRPM +/- 10 RPM
    private static final int SHOTS = 4;
    private static final int SECOND_VOLLEY_SHOTS = 5; // extra 1 pulse catches late-arriving balls (guarded by park deadline)
    private static final long GATE_OPEN_MS = 150; // match Dec 10 V2 TeleOp
    private static final long GATE_CLOSE_MS = 250;
    private static final double GATE_CLOSED = 0.170; // matched to DualV31

    // Global autonomous deadline. Local safety limits still protect each mechanism.
    private static final double AUTO_LIMIT_SEC = 30.0;
    private static final String LOG_TAG = "HELIX_AUTO";
    private int stepWarnings;
    private String lastWarning = "NONE";

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotorEx shooter;
    private DcMotor ballPusher;
    private Servo gate;
    private Servo flower1, flower2;
    private boolean flowerServosReady;
    private String flowerStatus = "NOT CONFIGURED";
    private IMU imu;
    private boolean imuInitialized;
    private double imuYaw, imuRate;
    private long imuSampleNs;
    private String shakeStatus = "NOT RUN";

    private final ElapsedTime matchTimer = new ElapsedTime();
    private double actualRPM = Double.NaN;
    private double shooterPower = 0;
    private boolean shooterEnabled, shooterFault, modelLoaded;
    private boolean autoMotion;
    private PredictiveV2 v2;
    private int gateCycles;
    private int trackingShot = -1;
    private final double[] shotOpenMs = new double[SHOTS];
    private final double[] shotStartRPM = new double[SHOTS];
    private final double[] shotMinRPM = new double[SHOTS];
    private double shakeCompleteMs = Double.NaN;

    @Override
    public void runOpMode() {
        initializeHardware();

        // All selections are BEFORE START, never during AUTO.
        while (opModeInInit() && !isStopRequested()) {
            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;
            if (up && !lastUp && !down) targetRPM = Range.clip(targetRPM + 10, 500, 3000);
            if (down && !lastDown && !up) targetRPM = Range.clip(targetRPM - 10, 500, 3000);
            if (right && !lastRight && !left) firstForwardIn = Range.clip(firstForwardIn + 1, 0, 60);
            if (left && !lastLeft && !right) firstForwardIn = Range.clip(firstForwardIn - 1, 0, 60);
            lastUp = up;
            lastDown = down;
            lastLeft = left;
            lastRight = right;
            // Same INIT base-distance adjustment as the original Auto Shooter.
            boolean a = gamepad1.a;
            boolean b = gamepad1.b;
            if (a && !lastA && !b) baseDistanceIn = Range.clip(baseDistanceIn - 1, 0, 120);
            if (b && !lastB && !a) baseDistanceIn = Range.clip(baseDistanceIn + 1, 0, 120);
            lastA = a;
            lastB = b;
            // X cycles AprilTag alliance filter: ANY -> RED -> BLUE -> ANY.
            boolean x = gamepad1.x;
            if (x && !lastX) {
                AllianceFilter[] vals = AllianceFilter.values();
                allianceFilter = vals[(allianceFilter.ordinal() + 1) % vals.length];
            }
            lastX = x;
            updateInitCameraPreview();
            telemetry.addLine("HELIX #25879  |  NEW SHOOTER EXTENDED");
            telemetry.addData("Start pose (18x18)", "RED (%.0f,%.0f) / BLUE (%.0f,%.0f)",
                    RED_START_X_IN, RED_START_Y_IN, BLUE_START_X_IN, BLUE_START_Y_IN);
            telemetry.addData("1. Backward to shoot (shooter OFF)", "%.0f inches", firstForwardIn);
            telemetry.addData("2. Backward after shooting", "%.0f inches", remainingForward());
            telemetry.addData("Base distance", "%.0f inches", baseDistanceIn);
            telemetry.addData("Own-side Flower", "RIGHT %.0f in, BACK %.0f in, 90° CW, FWD %.0f in",
                    FLOWER_STRAFE_RIGHT_IN, flowerBackIn(), FLOWER_APPROACH_FORWARD_IN);
            telemetry.addData("Under-Hive cross", "%.0f in", underHiveCrossIn());
            telemetry.addData("AprilTag filter (X)", allianceFilter);
            telemetry.addData("Camera", cameraStatus);
            telemetry.addData("INIT Tag Preview", initTagPreview);
            telemetry.addData("Flowers", flowerStatus);
            telemetry.addLine("A/B: Base distance -1/+1 in | X: Tag filter");
            if (remainingForward() < 0) telemetry.addLine("WARNING: remaining move is forward, not backward");
            telemetry.addData("Shooter target", "%.0f RPM", targetRPM);
            telemetry.addLine("DPAD LEFT/RIGHT: initial backward -1/+1 in");
            telemetry.addLine("DPAD DOWN/UP: shooter RPM -10/+10");
            telemetry.addData("Predictive V2", v2.status());
            if (!modelLoaded) telemetry.addLine("WARNING: no verified V2 model; shooting skipped, drive continues");
            telemetry.addData("IMU", imuInitialized ? "INITIALIZED" : "NOT AVAILABLE");
            telemetry.update();
            sleep(30);
        }

        waitForStart();
        if (isStopRequested()) return;
        matchTimer.reset();
        gateCycles = 0;
        java.util.Arrays.fill(shotOpenMs, Double.NaN);
        java.util.Arrays.fill(shotStartRPM, Double.NaN);
        java.util.Arrays.fill(shotMinRPM, Double.NaN);
        shakeCompleteMs = Double.NaN;
        stepWarnings = 0;
        lastWarning = "NONE";
        aprilTagCheckStatus = "NOT CHECKED";
        branchTaken = "INITIAL ONLY";
        hasInitialYaw = imuInitialized && readShakeImu();
        if (hasInitialYaw) initialImuYaw = imuYaw;
        String outcome = "UNEXPECTED EXIT";
        try {
            autoLog("START | initial=" + firstForwardIn + " | remaining=" + remainingForward()
                    + " | targetRPM=" + targetRPM + " | model=" + modelLoaded
                    + " | imu=" + imuInitialized + " | yaw0=" + (hasInitialYaw ? String.format(Locale.US, "%.1f", initialImuYaw) : "N/A")
                    + " | cam=" + cameraStatus
                    + " | flowers=" + flowerStatus + " | filter=" + allianceFilter);
            // Start launcher wheel immediately on START so it spins up during the first drive.
            ballPusher.setPower(0);
            v2.commandGate(false);
            setFlowersDown(false);
            if (modelLoaded) {
                startShooter();
                // Apply initial full-spinup command immediately before setting drive motor targets.
                updateShooter();
            } else {
                shooter.setPower(0);
            }
            runDriveStep(firstForwardIn, 0, FIRST_DRIVE_POWER, "Backward to shoot (shooter spinning up)");

            if (canRun() && modelLoaded) {
                boolean firstReady = waitForRPM(MAX_RPM_WAIT_SEC, 1);
                for (int shot = 1; shot <= SHOTS && canRun(); shot++) {
                    if (!shootFastBall(shot, shot == 1 && firstReady)) {
                        warnStep("SHOT " + shot + " incomplete or skipped: " + shooterState());
                    } else autoLog("SHOT " + shot + " gate cycle completed");
                }
            } else if (canRun()) {
                warnStep("SHOOTING skipped: NO VERIFIED V2 MODEL");
            }

            // Turn launcher wheel OFF after first 4 shots before driving to the Flower.
            stopShooter();

            // Extended sequence: visit own-half Flower, drive via safe corridor to opposite shooting spot,
            // shoot 2nd volley, optionally collect 2nd Flower (D1/E1 BLUE, B6/C6 RED), then park diagonally.
            boolean parkedFromOppositeSide = false;
            boolean tookSecondFlower = false;
            if (canRun() && (AUTO_LIMIT_SEC - matchTimer.seconds()) >= MIN_TIME_FOR_FLOWER_SEC) {
                boolean reachedOpposite = visitFlowerAndGoOpposite();
                if (reachedOpposite && canRun()) {
                    branchTaken = "DIRECT FLOWER -> OPPOSITE SIDE SHOOT";
                    autoLog(branchTaken);
                    if (modelLoaded && !shooterFault && canRun()) {
                        // Already started before the RIGHT 26.5 in strafe; only start if not yet enabled.
                        if (!shooterEnabled) startShooter();
                        shootSecondVolley("OPPOSITE-SIDE VOLLEY", PARK_RESERVE_OPPOSITE_SIDE_SEC);
                    }
                    double timeLeftForSecondFlower = AUTO_LIMIT_SEC - matchTimer.seconds();
                    if (canRun() && timeLeftForSecondFlower >= MIN_TIME_FOR_SECOND_FLOWER_SEC) {
                        tookSecondFlower = visitSecondFlower();
                        if (tookSecondFlower) {
                            branchTaken = "2ND FLOWER -> DIAGONAL PARK";
                            autoLog(branchTaken);
                        }
                    } else if (canRun()) {
                        autoLog(String.format(Locale.US,
                                "SKIPPING 2ND FLOWER (timeLeft=%.1fs < %.1fs)",
                                timeLeftForSecondFlower, MIN_TIME_FOR_SECOND_FLOWER_SEC));
                    }
                    parkedFromOppositeSide = true;
                } else if (canRun()) {
                    branchTaken = "FLOWER TURN FAILED -> NORMAL PARK";
                    warnStep(branchTaken);
                }
            } else if (canRun()) {
                branchTaken = "SKIPPED FLOWER (LOW TIME)";
                warnStep(branchTaken);
            }

            // Shooter faults never prevent independent drivetrain parking steps.
            stopShooter();
            ballPusher.setPower(0);
            setFlowersDown(false);
            v2.commandGate(false);
            if (parkedFromOppositeSide) {
                // Proportional diagonal park stays >=4.5 in clear of Hive South/North edge (y=52.5 BLUE / 91.5 RED).
                double parkLeft = tookSecondFlower
                        ? (LEFT_FIRST_IN + LEFT_LAST_IN) - SECOND_FLOWER_LEFT_IN
                        : (LEFT_FIRST_IN + LEFT_LAST_IN);
                double parkBack = oppositeParkBackIn();
                runDriveStep(parkBack, parkLeft, REPOSITION_POWER,
                        tookSecondFlower
                                ? "Park diagonal from 2nd Flower to Loading Zone"
                                : "Park diagonal opposite to Loading Zone");
            } else {
                // Fallback park path from primary shooting spot (open-loop + IMU strafes match TeleOp).
                strafeOpenLoopWithImu(-LEFT_FIRST_IN, 0.65, 0.0,
                        String.format(Locale.US, "RIGHT %.0f (clear Hive)", LEFT_FIRST_IN));
                runDriveStep(remainingForward() + PARK_SHIFT_TOWARD_WALL_IN, 0, REPOSITION_POWER, "Backward remaining");
                strafeOpenLoopWithImu(-LEFT_LAST_IN, 0.65, 0.0,
                        String.format(Locale.US, "RIGHT %.0f (enter Loading Zone)", LEFT_LAST_IN));
            }

            // Once the path is done, do not repeat it or keep motors running.
            stopAllMotors();
            autoLog("PATH FINISHED | branch=" + branchTaken + " | warnings=" + stepWarnings
                    + " | gates=" + gateCycles);
            while (canRun()) {
                telemetry.addData("Status", "Path finished - waiting for 30s");
                telemetry.addData("Branch", branchTaken);
                telemetry.addData("AprilTag", aprilTagCheckStatus);
                telemetry.addData("Gate cycles", gateCycles);
                telemetry.addData("Warnings", stepWarnings);
                telemetry.addData("Last warning", lastWarning);
                telemetry.addData("Shooter fault", v2.faultText());
                telemetry.addData("Elapsed", "%.1f / %.1f sec", matchTimer.seconds(), AUTO_LIMIT_SEC);
                telemetry.update();
                sleep(50);
            }
            outcome = isStopRequested() ? "STOP REQUESTED" : "30 SECOND LIMIT";
        } finally {
            stopAllMotors();
            autoLog("END | " + outcome + " | branch=" + branchTaken + " | tag=" + aprilTagCheckStatus
                    + " | warnings=" + stepWarnings + " | gates=" + gateCycles
                    + " | shake=" + shakeStatus + " | shooterFault=" + v2.faultText());
            telemetry.addData("Result", outcome);
            telemetry.addData("Branch", branchTaken);
            telemetry.addData("AprilTag", aprilTagCheckStatus);
            telemetry.addData("Warnings", stepWarnings);
            telemetry.addData("Last warning", lastWarning);
            telemetry.addData("Gate cycles", gateCycles);
            telemetry.addData("Last-ball shake", shakeStatus);
            telemetry.addData("Predictive V2", v2.status());
            telemetry.addData("Shooter fault", v2.faultText());
            for (int i = 0; i < SHOTS; i++) {
                if (Double.isFinite(shotOpenMs[i])) {
                    telemetry.addData("Gate " + (i + 1), "%.0f ms | start %.0f | min %.0f RPM",
                            shotOpenMs[i], shotStartRPM[i], shotMinRPM[i]);
                }
            }
            if (Double.isFinite(shotOpenMs[1])) telemetry.addData("1->2", "%.0f ms", shotOpenMs[1] - shotOpenMs[0]);
            if (Double.isFinite(shotOpenMs[2])) telemetry.addData("2->3", "%.0f ms", shotOpenMs[2] - shotOpenMs[1]);
            if (Double.isFinite(shotOpenMs[3]) && Double.isFinite(shakeCompleteMs))
                telemetry.addData("Shake->4", "%.0f ms", shotOpenMs[3] - shakeCompleteMs);
            else if (Double.isFinite(shotOpenMs[3]) && Double.isFinite(shotOpenMs[2]))
                telemetry.addData("3->4", "%.0f ms", shotOpenMs[3] - shotOpenMs[2]);
            telemetry.addLine("Gate cycles and RPM dips do NOT confirm balls exited.");
            telemetry.addData("Elapsed", "%.1f sec", matchTimer.seconds());
            telemetry.update();
        }
    }

    private void autoLog(String message) {
        RobotLog.ii(LOG_TAG, String.format(java.util.Locale.US, "%.3fs | %s", matchTimer.seconds(), message));
    }

    private void warnStep(String message) {
        stepWarnings++;
        lastWarning = message;
        RobotLog.ww(LOG_TAG, String.format(java.util.Locale.US, "%.3fs | %s", matchTimer.seconds(), message));
        telemetry.addData("Warning", message);
        telemetry.update();
    }

    private String shooterState() {
        return shooterFault ? v2.faultText() : !canRun() ? "STOP / TIME LIMIT" : "GATE INHIBITED (e.g. overspeed)";
    }

    private void runDriveStep(double forward, double strafe, double speed, String label) {
        if (!canRun()) return;
        autoLog("DRIVE START: " + label);
        if (!move(forward, strafe, speed, label)) warnStep("DRIVE incomplete: " + label);
        else autoLog("DRIVE FINISHED: " + label);
    }

    /** Three timed gate pulses; balls self-feed while gate is closed. */
    private boolean shootFastBall(int shot, boolean rpmReady) {
        if (!canRun() || shooterFault) return false;
        if (shot == 1) {
            telemetry.addData("First shot RPM", rpmReady ? "IN BAND (+/-10)" : "TIMEOUT - SKIPPED");
            telemetry.update();
            if (!rpmReady) {
                autoLog(String.format(Locale.US,
                        "SHOT 1 skipped: RPM %.0f outside %.0f +/- %.0f",
                        currentShooterRPM(), targetRPM, SHOOT_RPM_TOLERANCE));
                return false;
            }
        } else if (!waitForRPM(PER_SHOT_RPM_WAIT_SEC, shot, SHOTS)) {
            autoLog(String.format(Locale.US,
                    "SHOT %d skipped: RPM %.0f outside %.0f +/- %.0f",
                    shot, currentShooterRPM(), targetRPM, SHOOT_RPM_TOLERANCE));
            return false;
        }
        if (!waitForGateAvailable() || !openShot(shot)) return false;
        try {
            if (!pauseAndControlShooter(GATE_OPEN_MS)) return false;
            v2.commandGate(false);
            gateCycles++;
            // Allow the gate to close fully. No intake power is required.
            if (!pauseAndControlShooter(GATE_CLOSE_MS)) return false;
            // Wait for the next FAST_SHOT_INTERVAL_MS opening between shots 1->2, 2->3, and 3->4.
            if (shot < SHOTS && !pauseUntilMatchMs(shotOpenMs[shot - 1] + FAST_SHOT_INTERVAL_MS))
                return false;
            return canRun() && !shooterFault;
        } finally {
            if (v2.gatePushing) v2.commandGate(false); // close if a fault interrupts the pulse
            trackingShot = -1;
        }
    }

    // A temporary overspeed coast may clear; do not permanently lose a shot
    // due to a single sample. Hard faults remain latched and are not overridden.
    private boolean waitForGateAvailable() {
        ElapsedTime wait = new ElapsedTime();
        while (canRun() && !shooterFault && !v2.canFire() && wait.milliseconds() < 300) {
            updateShooter();
            sleep(5);
        }
        return canRun() && !shooterFault && v2.canFire();
    }

    private boolean openShot(int shot) {
        if (!canRun() || shooterFault || !v2.canFire()) return false;
        int i = shot - 1;
        shotStartRPM[i] = v2.fastRPM();
        shotMinRPM[i] = shotStartRPM[i];
        v2.commandGate(true);
        shotOpenMs[i] = matchTimer.milliseconds();
        trackingShot = i;
        return true;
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
            while (canRun() && !shooterFault && phase.milliseconds() < SHAKE_CAPTURE_TIMEOUT_MS) {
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
                while (canRun() && !shooterFault && phase.milliseconds() < SHAKE_SWEEP_TIMEOUT_MS) {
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
            while (canRun() && !shooterFault && phase.milliseconds() < SHAKE_RETURN_TIMEOUT_MS) {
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
                            shakeCompleteMs = matchTimer.milliseconds();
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
        initializeFlowerServos();
        initializeImu();
        initializeVision();
        v2 = new PredictiveV2(hardwareMap, shooter, gate);
        modelLoaded = v2.load();
    }

    private void initializeFlowerServos() {
        try { flower1 = hardwareMap.get(Servo.class, "flower1"); }
        catch (RuntimeException e) { flower1 = null; }
        try { flower2 = hardwareMap.get(Servo.class, "flower2"); }
        catch (RuntimeException e) { flower2 = null; }
        if (flower1 != null && flower1 == flower2) {
            flower1 = flower2 = null;
            flowerServosReady = false;
            flowerStatus = "CHECK TWO DISTINCT SERVOS";
            return;
        }
        flowerServosReady = (flower1 != null && flower2 != null);
        setFlowersDown(false);
    }

    private void setFlowersDown(boolean down) {
        if (flower1 == null && flower2 == null) {
            flowerStatus = "NOT CONFIGURED";
            return;
        }
        boolean ok1 = commandFlowerServo(flower1,
                down ? FLOWER1_DOWN_POSITION : FLOWER1_STANDING_POSITION);
        double f2Logical = down ? FLOWER2_DOWN_POSITION : FLOWER2_STANDING_POSITION;
        boolean ok2 = commandFlowerServo(flower2,
                FLOWER2_REVERSED ? 1.0 - f2Logical : f2Logical);
        flowerServosReady = ok1 && ok2;
        flowerStatus = flowerServosReady
                ? (down ? "BOTH DOWN" : "BOTH UP")
                : "PARTIAL / CHECK CONFIG";
    }

    private boolean commandFlowerServo(Servo servo, double position) {
        if (servo == null) return false;
        try {
            servo.setPosition(Range.clip(position, 0.0, 1.0));
            if (servo instanceof PwmControl) {
                PwmControl pwm = (PwmControl) servo;
                if (!pwm.isPwmEnabled()) pwm.setPwmEnable();
            }
            return true;
        } catch (RuntimeException e) {
            return false;
        }
    }

    private void initializeVision() {
        // Skip opening the webcam when VISION_ENABLED is false (flip flag to true to restore).
        if (!VISION_ENABLED) {
            cameraStatus = "DISABLED (VISION_ENABLED=false)";
            initTagPreview = "DISABLED";
            return;
        }
        try {
            List<WebcamName> webcams = hardwareMap.getAll(WebcamName.class);
            if (webcams.isEmpty()) {
                cameraStatus = "NO WEBCAM CONFIGURED";
                return;
            }
            aprilTags = new AprilTagProcessor.Builder()
                    .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                    .setDrawTagOutline(false)
                    .setDrawTagID(false)
                    .build();
            aprilTags.setDecimation(1);
            visionPortal = new VisionPortal.Builder()
                    .setCamera(webcams.get(0))
                    .setCameraResolution(new Size(640, 480))
                    .addProcessor(aprilTags)
                    .enableLiveView(false)
                    .build();
            cameraStatus = "OPENING";
        } catch (RuntimeException e) {
            cameraStatus = "INIT FAILED: " + e.getClass().getSimpleName();
            aprilTags = null;
            visionPortal = null;
        }
    }

    private boolean allianceMatchesCluster(String name) {
        if (name == null) return false;
        String upper = name.toUpperCase(Locale.US);
        if (allianceFilter == AllianceFilter.RED) return upper.startsWith("R");
        if (allianceFilter == AllianceFilter.BLUE) return upper.startsWith("B");
        return upper.startsWith("R") || upper.startsWith("B");
    }

    private void updateInitCameraPreview() {
        if (!VISION_ENABLED) return;
        if (visionPortal == null || aprilTags == null) {
            initTagPreview = "NO CAMERA";
            return;
        }
        try {
            VisionPortal.CameraState state = visionPortal.getCameraState();
            cameraStatus = state.toString();
            if (state != VisionPortal.CameraState.STREAMING) {
                initTagPreview = "WAIT (" + cameraStatus + ")";
                return;
            }
            long now = System.nanoTime();
            List<AprilTagDetection> fresh = aprilTags.getFreshDetections();
            if (fresh != null) {
                String found = null;
                for (AprilTagDetection det : fresh) {
                    if (det instanceof AprilTagClusterDetection) {
                        AprilTagClusterDetection cluster = (AprilTagClusterDetection) det;
                        if (cluster.metadata != null && cluster.metadata.name != null) {
                            boolean match = allianceMatchesCluster(cluster.metadata.name);
                            found = cluster.metadata.name + " (" + cluster.percentClusterFound + "%)"
                                    + (match ? " [MATCH]" : " [FILTERED]");
                            if (match) break;
                        }
                    }
                }
                if (found != null) {
                    initTagPreview = found;
                    initTagSeenNs = now;
                } else {
                    initTagPreview = "NO HIVE CLUSTER";
                    initTagSeenNs = 0;
                }
            } else if (initTagSeenNs != 0 && (now - initTagSeenNs) > 400_000_000L) {
                initTagPreview = "NO HIVE CLUSTER";
                initTagSeenNs = 0;
            }
        } catch (RuntimeException e) {
            cameraStatus = "ERROR: " + e.getClass().getSimpleName();
            initTagPreview = "VISION ERROR";
        }
    }

    private boolean checkAprilTagVisible(long timeoutMs) {
        if (visionPortal == null || aprilTags == null) {
            aprilTagCheckStatus = "NO CAMERA (" + cameraStatus + ")";
            return false;
        }
        ElapsedTime timer = new ElapsedTime();
        while (canRun() && timer.milliseconds() < timeoutMs) {
            updateShooter();
            try {
                VisionPortal.CameraState state = visionPortal.getCameraState();
                cameraStatus = state.toString();
                if (state == VisionPortal.CameraState.STREAMING) {
                    List<AprilTagDetection> detections = aprilTags.getFreshDetections();
                    if (detections != null) {
                        for (AprilTagDetection det : detections) {
                            if (det instanceof AprilTagClusterDetection) {
                                AprilTagClusterDetection cluster = (AprilTagClusterDetection) det;
                                if (cluster.metadata != null
                                        && allianceMatchesCluster(cluster.metadata.name)) {
                                    aprilTagCheckStatus = "FOUND: " + cluster.metadata.name
                                            + " (" + cluster.percentClusterFound + "%)";
                                    return true;
                                }
                            }
                        }
                    }
                }
            } catch (RuntimeException e) {
                aprilTagCheckStatus = "VISION ERROR: " + e.getClass().getSimpleName();
                return false;
            }
            sleep(20);
        }
        aprilTagCheckStatus = "NOT FOUND (" + cameraStatus + ")";
        return false;
    }

    /**
     * Drives from primary shooting spot diagonally to the own-half Flower near the Loading Zone
     * (BLUE: East wall F4/F5 at (144, 96); RED: West wall A2/A3 at (0, 48)),
     * turns 90° CW to face it, collects Pollen, turns another 90° CW (shooter now faces Hive),
     * and drives directly to the opposite shooting spot (skipping the return and AprilTag stop).
     * Returns true if the robot reached the opposite shooting spot with shooter aimed at the Hive.
     */
    private boolean visitFlowerAndGoOpposite() {
        double flowerBack = flowerBackIn();
        double diagBackIn = Math.max(0.0, flowerBack + FLOWER_DIAG_BACK_ADJUST_IN);
        double oppositeRunIn = Math.max(0.0, underHiveCrossIn() - flowerBack + OPPOSITE_RUN_EXTRA_IN);
        double diagRightIn = FLOWER_STRAFE_RIGHT_IN + FLOWER_DIAG_EXTRA_RIGHT_IN;
        double finalRightIn = OPPOSITE_LANE_TO_SHOOT2_IN;
        double backOutToSafeLaneIn = FLOWER_APPROACH_FORWARD_IN + OPPOSITE_LANE_SHIFT_IN;
        autoLog("FLOWER TRIP START (DIRECT->OPPOSITE): DIAG (" + diagBackIn + ", -" + diagRightIn
                + "), TURN -90, FWD " + FLOWER_APPROACH_FORWARD_IN + ", BACK " + backOutToSafeLaneIn
                + ", TURN -180, FWD " + oppositeRunIn + ", RIGHT " + finalRightIn);
        // Start intake, reverse shooter (-300 RPM), and lower flower arms IN PARALLEL with the diagonal move
        // so there is zero setup pause between finishing the diagonal and starting the -90 deg turn.
        ballPusher.setPower(FLOWER_INTAKE_POWER);
        startShooterReverseIntake();
        setFlowersDown(true);
        runDriveStep(diagBackIn, -diagRightIn, FLOWER_DRIVE_POWER, "Diagonal to own-side Flower (arms lowering)");
        if (!canRun()) return false;

        // Turn immediately to absolute startYaw - 90 deg (RIGHT / CW) so any diagonal twist is cancelled.
        if (!turnToOffsetFromStart(-90.0)) {
            ballPusher.setPower(0);
            stopShooterReverseIntake();
            setFlowersDown(false);
            warnStep("FLOWER TURN -90 incomplete; skipping intake & direct route");
            return false;
        }
        if (!canRun()) return false;

        runDriveStep(-FLOWER_APPROACH_FORWARD_IN, 0, FLOWER_DRIVE_POWER, "Approach Flower (intake ON)");
        autoLog("FLOWER INTAKE PUMP START (" + FLOWER_INTAKE_PHASE_MS + " ms x2, shake=" + FLOWER_SHAKE_BACK_IN + " in)");
        pauseForFlower(FLOWER_INTAKE_PHASE_MS);
        // Quick back/forward pump to break up bridged/stuck Pollen inside the Flower chute.
        // Gentle brief reverse nudge to unpinch wedged balls without spinning multiple turns,
        // then immediately resume forward intake during the back/forward pump.
        intakeUnjamming = false;
        intakeJamSinceNs = 0;
        ballPusher.setPower(FLOWER_INTAKE_BURP_POWER);
        pauseForFlower(FLOWER_INTAKE_BURP_MS);
        ballPusher.setPower(FLOWER_INTAKE_POWER);
        runDriveStep(FLOWER_SHAKE_BACK_IN, 0, FLOWER_DRIVE_POWER, "Flower shake BACK");
        runDriveStep(-FLOWER_SHAKE_BACK_IN, 0, FLOWER_DRIVE_POWER, "Flower shake FWD");
        pauseForFlower(FLOWER_INTAKE_PHASE_MS);
        autoLog("FLOWER INTAKE WAIT DONE");

        // Back straight out to the safe lane (12 + 5 = 17 in) in one move, removing the post-turn RIGHT 5 in jog
        // and giving +5 in more clearance from the Flower during the -180 deg turn.
        // Keep intake, reverse shooter (-300 RPM), and flower arms DOWN until halfway to the 2nd shooting spot.
        runDriveStep(backOutToSafeLaneIn, 0, FLOWER_DRIVE_POWER,
                String.format(Locale.US, "Back away %.0f in to safe corridor", backOutToSafeLaneIn));
        if (!canRun()) {
            ballPusher.setPower(0);
            stopShooterReverseIntake();
            setFlowersDown(false);
            return false;
        }

        // Turn to absolute startYaw - 180 deg (BLUE faces South, RED faces North; shooter aimed straight at Hive).
        if (!turnToOffsetFromStart(-180.0)) {
            ballPusher.setPower(0);
            stopShooterReverseIntake();
            setFlowersDown(false);
            warnStep("DIRECT ROUTE TURN -180 incomplete; skipping opposite drive");
            return false;
        }
        if (!canRun()) {
            ballPusher.setPower(0);
            stopShooterReverseIntake();
            setFlowersDown(false);
            return false;
        }

        // Single continuous safe-lane run; stop intake, reverse shooter, and raise flower arms at midpoint.
        stopIntakeAtMidpoint = true;
        try {
            runDriveStep(-oppositeRunIn, 0, UNDER_HIVE_DRIVE_POWER,
                    String.format(Locale.US, "Direct FWD %.0f in (intake & arms stop/up at midpoint)", oppositeRunIn));
        } finally {
            stopIntakeAtMidpoint = false;
            ballPusher.setPower(0);
            stopShooterReverseIntake();
            setFlowersDown(false);
        }
        if (!canRun()) return false;

        // Start launcher spin-up before the RIGHT strafe (intake & reverse shooter are already stopped at midpoint)
        // so the wheel gains ~1.2s of head start before Shoot 2.
        if (modelLoaded && !shooterFault && canRun()) {
            startShooter();
            updateShooter();
        }
        // Brief settle after FWD 84 in, then strafe RIGHT using RUN_WITHOUT_ENCODER (same mode as TeleOp)
        // with IMU heading hold locked to startYaw - 180 deg and slight forward bias to cancel the 4 in drift.
        pauseForFlower(120);
        boolean strafed = strafeOpenLoopWithImu(-finalRightIn, 0.65, -180.0, OPPOSITE_STRAFE_FWD_BIAS,
                String.format(Locale.US, "RIGHT %.1f in (open-loop + IMU, shooter spinning up)", finalRightIn));
        if (!strafed && canRun()) {
            warnStep("DRIVE incomplete: RIGHT to opposite shooting spot");
        }
        autoLog("FLOWER -> OPPOSITE SHOOT FINISHED");
        return canRun();
    }

    /**
     * Pure sideways strafe in RUN_WITHOUT_ENCODER (matches TeleOp DualV31) with IMU heading hold.
     * Negative strafeRightIn = RIGHT, positive = LEFT (same convention as move()).
     */
    private boolean strafeOpenLoopWithImu(double strafeRightIn, double speed,
                                          double targetHeadingOffsetDeg, String label) {
        return strafeOpenLoopWithImu(strafeRightIn, speed, targetHeadingOffsetDeg, 0.0, label);
    }

    /**
     * Sideways strafe in RUN_WITHOUT_ENCODER with IMU heading hold and optional forward trim
     * (positive fwdBias pulls gently toward chassis-forward to cancel backward mecanum drift).
     */
    private boolean strafeOpenLoopWithImu(double strafeRightIn, double speed,
                                          double targetHeadingOffsetDeg, double fwdBias, String label) {
        if (!canRun()) return false;
        double targetTicks = Math.abs(strafeRightIn) * DRIVE_TICKS_PER_INCH * STRAFE_MULTIPLIER;
        double strafeSign = -Math.signum(strafeRightIn); // -24 (RIGHT) -> +1: FL+, BL-, FR-, BR+
        double baseSpeed = Math.abs(speed);
        DcMotor[] motors = driveMotors();
        int[] starts = new int[4];
        for (int i = 0; i < 4; i++) {
            starts[i] = motors[i].getCurrentPosition();
            motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        boolean useImu = imuInitialized && readShakeImu();
        double yawBefore = useImu ? imuYaw : Double.NaN;
        double targetYaw = useImu && hasInitialYaw
                ? AngleUnit.normalizeDegrees(initialImuYaw + targetHeadingOffsetDeg)
                : (useImu ? imuYaw : 0.0);

        autoLog("DRIVE START: " + label);
        autoMotion = true;
        ElapsedTime timer = new ElapsedTime();
        double timeout = Math.max(2.0, Math.abs(strafeRightIn) / (10.0 * Math.max(0.10, baseSpeed)) + 2.0);
        boolean arrived = false;
        try {
            while (canRun() && timer.seconds() < timeout) {
                updateShooter();
                double sumTravel = 0;
                for (int i = 0; i < 4; i++) {
                    sumTravel += Math.abs(motors[i].getCurrentPosition() - starts[i]);
                }
                if (sumTravel / 4.0 >= targetTicks) {
                    arrived = true;
                    break;
                }
                double turn = 0.0;
                if (useImu && readShakeImu()) {
                    double error = headingDelta(targetYaw, imuYaw);
                    turn = SHAKE_TURN_SIGN * Range.clip(0.03 * error, -0.25, 0.25);
                }
                double fl = fwdBias + strafeSign * baseSpeed + turn;
                double bl = fwdBias - strafeSign * baseSpeed + turn;
                double fr = fwdBias - strafeSign * baseSpeed - turn;
                double br = fwdBias + strafeSign * baseSpeed - turn;
                double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(bl)),
                        Math.max(Math.abs(fr), Math.abs(br))));
                frontLeft.setPower(fl / max);
                backLeft.setPower(bl / max);
                frontRight.setPower(fr / max);
                backRight.setPower(br / max);
                sleep(5);
            }
        } finally {
            stopDrive();
            autoMotion = false;
        }
        boolean yawAfterOk = imuInitialized && readShakeImu();
        autoLog(String.format(Locale.US,
                "SHOOT2 STRAFE DIAG: yaw %.1f -> %.1f | travel FL=%d BL=%d FR=%d BR=%d | arrived=%s",
                yawBefore, yawAfterOk ? imuYaw : Double.NaN,
                motors[0].getCurrentPosition() - starts[0],
                motors[1].getCurrentPosition() - starts[1],
                motors[2].getCurrentPosition() - starts[2],
                motors[3].getCurrentPosition() - starts[3],
                arrived));
        if (arrived) autoLog("DRIVE FINISHED: " + label);
        return arrived;
    }

    /**
     * Collects Pollen from the 2nd Flower right beside the opposite shooting spot (no turns needed):
     *   BLUE: D1/E1 at (96, 0)   -> LEFT 9 in, FWD firstForwardIn (12 in), dwell, BACK firstForwardIn
     *   RED:  B6/C6 at (48, 144) -> LEFT 9 in, FWD firstForwardIn (12 in), dwell, BACK firstForwardIn
     * Leaves the robot 9 in closer to Loading Zone F2 / A5 for the diagonal park.
     */
    private boolean visitSecondFlower() {
        autoLog("2ND FLOWER START: LEFT " + SECOND_FLOWER_LEFT_IN + " in, FWD " + firstForwardIn
                + " in, dwell=" + SECOND_FLOWER_INTAKE_MS + " ms");
        // Stop shooting wheel and spin intake + reverse shooter (-300 RPM) while lowering arms on the move.
        stopShooter();
        ballPusher.setPower(FLOWER_INTAKE_POWER);
        startShooterReverseIntake();
        setFlowersDown(true);

        // Strafe LEFT 9 in using open-loop + IMU heading hold (matches TeleOp) to line up squarely.
        if (!strafeOpenLoopWithImu(SECOND_FLOWER_LEFT_IN, 0.65, -180.0,
                String.format(Locale.US, "LEFT %.0f to 2nd Flower (arms lowering)", SECOND_FLOWER_LEFT_IN))
                && canRun()) {
            warnStep("DRIVE incomplete: LEFT to 2nd Flower");
        }
        if (!canRun()) return false;

        // Push straight in to collect Pollen, dwell, then back straight out.
        runDriveStep(-firstForwardIn, 0, FLOWER_DRIVE_POWER, "Approach 2nd Flower (intake ON)");
        autoLog("2ND FLOWER INTAKE WAIT START (" + SECOND_FLOWER_INTAKE_MS + " ms)");
        pauseForFlower(SECOND_FLOWER_INTAKE_MS);
        autoLog("2ND FLOWER INTAKE WAIT DONE");

        runDriveStep(firstForwardIn, 0, FLOWER_DRIVE_POWER, "Back away from 2nd Flower");
        ballPusher.setPower(0);
        stopShooterReverseIntake();
        setFlowersDown(false);
        autoLog("2ND FLOWER FINISHED");
        return canRun();
    }

    /** In-place IMU turn to an absolute offset from the START heading (+ = LEFT / CCW, - = RIGHT / CW). */
    private boolean turnToOffsetFromStart(double offsetDeg) {
        if (!canRun()) return false;
        if (!imuInitialized) {
            warnStep("TURN skipped: IMU not available");
            return false;
        }
        if (!readShakeImu()) {
            warnStep("TURN skipped: IMU read failed");
            return false;
        }
        double targetYaw = hasInitialYaw
                ? AngleUnit.normalizeDegrees(initialImuYaw + offsetDeg)
                : AngleUnit.normalizeDegrees(imuYaw + offsetDeg);
        autoLog(String.format(Locale.US, "TURN START: offset=%.1f | curYaw=%.1f | targetYaw=%.1f",
                offsetDeg, imuYaw, targetYaw));
        for (DcMotor motor : driveMotors()) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        autoMotion = true;
        ElapsedTime timer = new ElapsedTime();
        long lastSample = 0;
        boolean firstIter = true;
        try {
            while (canRun() && timer.milliseconds() < TURN_180_TIMEOUT_MS) {
                updateShooter();
                if (firstIter) {
                    firstIter = false;
                } else if (!readShakeImu()) {
                    return false;
                }
                double error = headingDelta(targetYaw, imuYaw);
                boolean inBand = Math.abs(error) <= TURN_180_TOLERANCE_DEG;
                if (inBand) {
                    // Exit immediately on entering the target band (no post-turn hover).
                    autoLog(String.format(Locale.US, "TURN DONE: yaw=%.1f | err=%.1f", imuYaw, error));
                    return true;
                }
                if (imuSampleNs != lastSample) {
                    lastSample = imuSampleNs;
                }
                double direction = Math.signum(error);
                double alongRate = direction * imuRate;
                double power = Range.clip(
                        TURN_180_KP * Math.abs(error) - TURN_180_KD * alongRate,
                        TURN_180_MIN_POWER, TURN_180_MAX_POWER);
                setShakeTurn(direction * power);
                sleep(10);
            }
            return false;
        } finally {
            stopDrive();
            autoMotion = false;
        }
    }

    /** Fires up to SECOND_VOLLEY_SHOTS balls while preserving enough time to Park before AUTO_LIMIT_SEC. */
    private void shootSecondVolley(String label, double parkReserveSec) {
        if (!canRun() || shooterFault) return;
        double hardDeadlineSec = AUTO_LIMIT_SEC - parkReserveSec;
        if (matchTimer.seconds() >= hardDeadlineSec) {
            warnStep(label + " skipped to reserve parking time");
            return;
        }
        autoLog(label + " START | reserve=" + parkReserveSec + "s");
        for (int shot = 1; shot <= SECOND_VOLLEY_SHOTS && canRun() && !shooterFault; shot++) {
            double remaining = hardDeadlineSec - matchTimer.seconds();
            if (remaining <= 0.0) {
                warnStep(label + " stopped early at shot " + shot + " to park");
                break;
            }
            double rpmWaitBudget = Math.min(
                    shot == 1 ? SECOND_VOLLEY_RPM_WAIT_SEC : PER_SHOT_RPM_WAIT_SEC,
                    remaining);
            if (!waitForRPM(rpmWaitBudget, shot, SECOND_VOLLEY_SHOTS)) {
                warnStep(String.format(Locale.US,
                        "%s shot %d skipped: RPM %.0f outside %.0f +/- %.0f",
                        label, shot, currentShooterRPM(), targetRPM, SHOOT_RPM_TOLERANCE));
                continue;
            }
            if (matchTimer.seconds() >= hardDeadlineSec) {
                warnStep(label + " stopped early at shot " + shot + " to park");
                break;
            }
            if (!waitForGateAvailable()) {
                warnStep(label + " shot " + shot + " skipped: " + shooterState());
                continue;
            }
            v2.commandGate(true);
            try {
                if (!pauseAndControlShooter(GATE_OPEN_MS)) break;
                v2.commandGate(false);
                gateCycles++;
                if (!pauseAndControlShooter(GATE_CLOSE_MS)) break;
            } finally {
                if (v2.gatePushing) v2.commandGate(false);
            }
            if (shot < SECOND_VOLLEY_SHOTS) {
                double postRemaining = hardDeadlineSec - matchTimer.seconds();
                long gapMs = Math.max(0, FAST_SHOT_INTERVAL_MS - (GATE_OPEN_MS + GATE_CLOSE_MS));
                if (postRemaining * 1000.0 > gapMs) pauseAndControlShooter(gapMs);
            }
        }
        autoLog(label + " DONE | gates=" + gateCycles);
    }

    /** Dynamic backward distance from primary shooting spot to the fixed Flower row (y=96 BLUE / y=48 RED). */
    private double flowerBackIn() {
        return Math.max(0.0, FLOWER_WALL_ROW_IN - ROBOT_HALF_IN - firstForwardIn);
    }

    /** Straight distance from primary shooting spot under Hive to opposite shooting spot. */
    private double underHiveCrossIn() {
        return Math.max(0.0, FIELD_SIZE_IN - 2.0 * ROBOT_HALF_IN - 2.0 * firstForwardIn);
    }

    /** Backward distance from opposite shooting spot to the Loading Zone half nearest the perpendicular wall. */
    private double oppositeParkBackIn() {
        double oppositeY = FIELD_SIZE_IN - ROBOT_HALF_IN - firstForwardIn;
        double parkY = ROBOT_HALF_IN + firstForwardIn + remainingForward();
        return Math.max(0.0, oppositeY - parkY - PARK_SHIFT_TOWARD_WALL_IN);
    }

    /** Brief chassis-forward motion followed immediately by a return to the starting counts. */
    private void postShakeJog() {
        if (!canRun()) return;
        DcMotor[] motors = driveMotors();
        int[] origin = new int[4];
        int[] forwardTargets = new int[4];
        // The reversed drive convention uses negative ticks for chassis-forward.
        int ticks = (int)Math.round(POST_SHAKE_JOG_IN * DRIVE_TICKS_PER_INCH);
        for (int i = 0; i < 4; i++) {
            origin[i] = motors[i].getCurrentPosition();
            forwardTargets[i] = origin[i] - ticks;
        }
        autoMotion = true;
        try {
            autoLog("JOG START: forward " + POST_SHAKE_JOG_IN + " inch");
            boolean forwardDone = jogToTargets(motors, forwardTargets);
            // Return to the original counts even if the first leg was incomplete.
            // No deliberate pause between legs; no change to the field path.
            if (canRun()) {
                autoLog("JOG START: backward to original position");
                boolean returnDone = jogToTargets(motors, origin);
                if (!forwardDone) warnStep("JOG forward incomplete");
                if (!returnDone) warnStep("JOG backward incomplete");
                else autoLog("JOG FINISHED: original encoder position restored");
            } else if (!forwardDone) warnStep("JOG forward incomplete");
        } finally {
            stopDrive();
            autoMotion = false;
            for (DcMotor motor : motors) motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }

    private boolean jogToTargets(DcMotor[] motors, int[] targets) {
        if (!canRun()) return false;
        try {
            for (int i = 0; i < 4; i++) {
                motors[i].setTargetPosition(targets[i]);
                motors[i].setMode(DcMotor.RunMode.RUN_TO_POSITION);
            }
            for (DcMotor motor : motors) motor.setPower(POST_SHAKE_JOG_POWER);
            ElapsedTime timer = new ElapsedTime();
            while (canRun() && timer.milliseconds() < POST_SHAKE_JOG_LEG_TIMEOUT_MS) {
                updateShooter();
                int maxError = 0;
                for (int i = 0; i < 4; i++) {
                    maxError = Math.max(maxError, Math.abs(targets[i] - motors[i].getCurrentPosition()));
                }
                if (maxError <= POST_SHAKE_JOG_TOLERANCE_TICKS) return true;
                sleep(5);
            }
            return false;
        } finally {
            stopDrive();
        }
    }

    private double remainingForward() {
        return baseDistanceIn + (DISTANCE_REFERENCE_IN - firstForwardIn)+5;
    }

    private DcMotor[] driveMotors() {
        return new DcMotor[]{frontLeft, backLeft, frontRight, backRight};
    }

    /** Original field coordinates: positive longitudinal = chassis backward; negative strafe = chassis right. */
    private boolean move(double forwardIn, double strafeRightIn,
                         double speed, String label) {
        if (!canRun()) return false;
        int fTicks = -(int)Math.round(forwardIn * DRIVE_TICKS_PER_INCH); // Inverted so +forwardIn moves backward
        int sTicks = -(int)Math.round(strafeRightIn * DRIVE_TICKS_PER_INCH * STRAFE_MULTIPLIER); // Inverted so +strafeRightIn moves left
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
        }
        double baseSpeed = Math.abs(speed);
        for (int i = 0; i < 4; i++) {
            // Scale power proportionally to |delta| so diagonal moves stay straight and all wheels finish together.
            double motorSpeed = largestDelta > 0
                    ? baseSpeed * (Math.abs(deltas[i]) / (double) largestDelta)
                    : baseSpeed;
            motors[i].setPower(motorSpeed);
        }

        autoMotion = true;
        ElapsedTime moveTimer = new ElapsedTime();
        double distance = Math.max(Math.abs(forwardIn), Math.abs(strafeRightIn));
        double timeout = Math.max(2.0, distance / (10.0 * Math.max(0.10, speed)) + 2.0);
        boolean encoderMoved = largestDelta <= POSITION_TOLERANCE_TICKS;
        boolean arrived = false;
        int bestMaxError = Integer.MAX_VALUE;
        long lastProgressNs = System.nanoTime();
        String driveReason = "TIMEOUT / STOP";
        ElapsedTime driveTelemetryTimer = new ElapsedTime();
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
            if (stopIntakeAtMidpoint && largestDelta > 0 && minTravel >= largestDelta / 2) {
                stopIntakeAtMidpoint = false;
                ballPusher.setPower(0);
                stopShooterReverseIntake();
                setFlowersDown(false);
                autoLog("MIDPOINT: intake & reverse shooter stopped, flower arms raised");
            }
            if (maxError <= POSITION_TOLERANCE_TICKS) {
                arrived = true;
                break;
            }
            long nowNs = System.nanoTime();
            if (maxError + 8 < bestMaxError) {
                bestMaxError = maxError;
                lastProgressNs = nowNs;
            } else if (maxError <= 60 && (nowNs - lastProgressNs) >= 120_000_000L) {
                // Exit instead of hanging when low-power diagonal wheels stall on tile friction near target.
                autoLog(String.format(Locale.US, "DRIVE SETTLED EARLY: %s | maxError=%d ticks", label, maxError));
                arrived = true;
                break;
            }
            if (moveTimer.seconds() > 0.7 && !encoderMoved) {
                driveReason = "ENCODER NO MOVEMENT (at least one wheel)";
                break;
            }
            if (driveTelemetryTimer.milliseconds() >= 150) {
                telemetry.addData("Step", label);
                telemetry.addData("Drive error", "%d ticks", maxError);
                telemetry.addData("Shooter RPM", "%.0f / %.0f", actualRPM, targetRPM);
                telemetry.addData("Shooter power", "%.1f%%", shooterPower * 100);
                telemetry.addData("Match elapsed", "%.1f sec", matchTimer.seconds());
                telemetry.update();
                driveTelemetryTimer.reset();
            }
            sleep(5);
        }
        stopDrive();
        autoMotion = false;
        if (!arrived) {
            StringBuilder details = new StringBuilder(driveReason);
            String[] names = {"FL", "BL", "FR", "BR"};
            for (int i = 0; i < 4; i++) {
                int now = motors[i].getCurrentPosition();
                details.append(" | ").append(names[i]).append(" travel=").append(now - starts[i])
                        .append(" targetDelta=").append(deltas[i]).append(" error=").append(targets[i] - now);
            }
            autoLog("DRIVE DIAGNOSTIC: " + label + " | " + details);
        }
        return arrived;
    }

    private void startShooter() {
        intakeReverseActive = false;
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        v2.start(targetRPM);
        shooterEnabled = true;
        shooterFault = false;
    }

    private void startShooterReverseIntake() {
        stopShooter();
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        revLastPos = shooter.getCurrentPosition();
        revLastNs = System.nanoTime();
        lastIntakeAmpLogNs = 0;
        intakePeakAmps = 0.0;
        resetIntakeJamState();
        try { lastIntakeLogPos = ballPusher.getCurrentPosition(); } catch (RuntimeException ignored) { lastIntakeLogPos = 0; }
        intakeReverseActive = true;
        shooter.setPower(-0.18);
    }

    private void resetIntakeJamState() {
        intakeJamSinceNs = 0;
        intakeUnjamUntilNs = 0;
        intakeUnjamCooldownUntilNs = 0;
        intakeUnjamCount = 0;
        intakeUnjamming = false;
    }

    /** Logs ballPusher current (amps) & encoder delta every ~150 ms, and triggers a non-blocking unjam pulse on sustained stall. */
    private void logIntakeAmpsIfDue(long now) {
        if (lastIntakeAmpLogNs != 0 && now - lastIntakeAmpLogNs < 150_000_000L) return;
        lastIntakeAmpLogNs = now;
        double amps = Double.NaN;
        if (ballPusher instanceof DcMotorEx) {
            try { amps = ((DcMotorEx) ballPusher).getCurrent(CurrentUnit.AMPS); }
            catch (RuntimeException ignored) { amps = Double.NaN; }
        }
        if (Double.isFinite(amps) && amps > intakePeakAmps) intakePeakAmps = amps;
        int pos = 0;
        try { pos = ballPusher.getCurrentPosition(); } catch (RuntimeException ignored) {}
        int dPos = pos - lastIntakeLogPos;
        lastIntakeLogPos = pos;
        double pwr = ballPusher.getPower();
        autoLog(String.format(Locale.US,
                "INTAKE AMPS: pwr=%+.2f | amps=%.2f | peak=%.2f | pos=%d | dPos=%d",
                pwr, amps, intakePeakAmps, pos, dPos));

        if (!intakeUnjamming
                && now >= intakeUnjamCooldownUntilNs
                && intakeUnjamCount < INTAKE_UNJAM_MAX_RETRIES
                && pwr > 0.5) {
            if (Double.isFinite(amps) && amps >= INTAKE_JAM_AMPS && Math.abs(dPos) <= INTAKE_JAM_MAX_TICKS) {
                if (intakeJamSinceNs == 0) {
                    intakeJamSinceNs = now;
                } else if (now - intakeJamSinceNs >= INTAKE_JAM_CONFIRM_NS) {
                    intakeUnjamCount++;
                    intakeUnjamming = true;
                    intakeJamSinceNs = 0;
                    intakeUnjamUntilNs = now + INTAKE_UNJAM_MS * 1_000_000L;
                    ballPusher.setPower(INTAKE_UNJAM_POWER);
                    autoLog(String.format(Locale.US,
                            "INTAKE JAM DETECTED: amps=%.2f | dPos=%d -> unjam #%d (%.2f for %dms)",
                            amps, dPos, intakeUnjamCount, INTAKE_UNJAM_POWER, INTAKE_UNJAM_MS));
                }
            } else {
                intakeJamSinceNs = 0;
            }
        }
    }

    private void updateShooterReverseIntake() {
        long now = System.nanoTime();
        if (intakeUnjamming && now >= intakeUnjamUntilNs) {
            ballPusher.setPower(FLOWER_INTAKE_POWER);
            intakeUnjamming = false;
            intakeJamSinceNs = 0;
            intakeUnjamCooldownUntilNs = now + INTAKE_UNJAM_COOLDOWN_MS * 1_000_000L;
            autoLog(String.format(Locale.US,
                    "INTAKE UNJAM #%d DONE -> resumed %+.2f", intakeUnjamCount, FLOWER_INTAKE_POWER));
        }
        double dt = (now - revLastNs) / 1e9;
        if (dt < 0.020) return;
        int pos = shooter.getCurrentPosition();
        double signedRPM = ((pos - revLastPos) / dt) * 60.0 / 28.0;
        revLastPos = pos;
        revLastNs = now;
        // Negative target = reverse at INTAKE_REVERSE_SHOOTER_RPM (300 RPM), gentle proportional control.
        double error = (-INTAKE_REVERSE_SHOOTER_RPM) - signedRPM;
        double cmd = Range.clip(-0.18 + 0.0008 * error, -INTAKE_REVERSE_MAX_DUTY, 0.0);
        shooterPower = cmd;
        actualRPM = Math.abs(signedRPM);
        shooter.setPower(cmd);
        logIntakeAmpsIfDue(now);
    }

    private void stopShooterReverseIntake() {
        if (intakeReverseActive) {
            autoLog(String.format(Locale.US, "INTAKE AMPS END: peak=%.2f A | unjams=%d",
                    intakePeakAmps, intakeUnjamCount));
        }
        resetIntakeJamState();
        intakeReverseActive = false;
        shooterPower = 0;
        shooter.setPower(0);
    }

    private void updateShooter() {
        if (intakeReverseActive) {
            updateShooterReverseIntake();
            return;
        }
        if (!shooterEnabled || shooterFault) return;
        v2.step(autoMotion);
        actualRPM = v2.rawRPM();
        shooterPower = v2.power();
        shooterFault = v2.fault();
        if (shooterFault) {
            warnStep("SHOOTER PROTECTION: " + v2.faultText() + " | drive will continue");
            v2.commandGate(false);
        }
        if (trackingShot >= 0) {
            double rpm = v2.fastRPM();
            if (Double.isFinite(rpm)) {
                double old = shotMinRPM[trackingShot];
                shotMinRPM[trackingShot] = Double.isFinite(old) ? Math.min(old, rpm) : rpm;
            }
        }
    }

    private double currentShooterRPM() {
        double measured = v2.fastRPM();
        return Double.isFinite(measured) ? measured : actualRPM;
    }

    private boolean isRpmInBand(double measured) {
        return Double.isFinite(measured) && Math.abs(measured - targetRPM) <= SHOOT_RPM_TOLERANCE;
    }

    private boolean waitForRPM(double seconds, int shotNumber) {
        return waitForRPM(seconds, shotNumber, SHOTS);
    }

    /** Shoot only when measured RPM is within targetRPM +/- SHOOT_RPM_TOLERANCE (with bounded timeout). */
    private boolean waitForRPM(double seconds, int shotNumber, int totalShots) {
        ElapsedTime wait = new ElapsedTime();
        ElapsedTime rpmTelemetryTimer = new ElapsedTime();
        double measured = currentShooterRPM();
        while (canRun() && wait.seconds() < seconds) {
            updateShooter();
            if (shooterFault) return false;
            measured = currentShooterRPM();
            if (isRpmInBand(measured)) {
                autoLog(String.format(Locale.US,
                        "RPM IN BAND: %.0f / %.0f (+/-%.0f) RPM after %.2fs wait (shot %d/%d)",
                        measured, targetRPM, SHOOT_RPM_TOLERANCE, wait.seconds(), shotNumber, totalShots));
                return true;
            }
            if (rpmTelemetryTimer.milliseconds() >= 150) {
                telemetry.addData("Shot", "%d / %d", shotNumber, totalShots);
                telemetry.addData("Predictive V2", v2.status());
                telemetry.addData("RPM", "%.0f / %.0f (+/-%.0f)", measured, targetRPM, SHOOT_RPM_TOLERANCE);
                telemetry.addData("RPM wait", "%.1f / %.1f sec", wait.seconds(), seconds);
                telemetry.update();
                rpmTelemetryTimer.reset();
            }
            sleep(5);
        }
        measured = currentShooterRPM();
        if (isRpmInBand(measured)) {
            autoLog(String.format(Locale.US,
                    "RPM IN BAND: %.0f / %.0f (+/-%.0f) RPM after %.2fs wait (shot %d/%d)",
                    measured, targetRPM, SHOOT_RPM_TOLERANCE, wait.seconds(), shotNumber, totalShots));
            return true;
        }
        autoLog(String.format(Locale.US,
                "RPM WAIT TIMEOUT: %.0f / %.0f (+/-%.0f) RPM after %.2fs (shot %d/%d)",
                measured, targetRPM, SHOOT_RPM_TOLERANCE, wait.seconds(), shotNumber, totalShots));
        return false;
    }

    private boolean shootBall(int shot) {
        if (shot != 4 || !waitForGateAvailable() || !openShot(shot)) return false;
        try {
            if (!pauseAndControlShooter(GATE_OPEN_MS)) return false;
            v2.commandGate(false);
            gateCycles++;
            return pauseAndControlShooter(GATE_CLOSE_MS);
        } finally {
            if (v2.gatePushing) v2.commandGate(false);
            trackingShot = -1;
        }
    }

    private boolean pauseUntilMatchMs(double deadline) {
        if (!Double.isFinite(deadline)) return false;
        while (canRun() && !shooterFault && matchTimer.milliseconds() < deadline) {
            updateShooter();
            sleep(5);
        }
        return canRun() && !shooterFault;
    }

    private boolean pauseAndControlShooter(long milliseconds) {
        ElapsedTime time = new ElapsedTime();
        while (canRun() && !shooterFault && time.milliseconds() < milliseconds) {
            updateShooter();
            sleep(5);
        }
        return canRun() && !shooterFault;
    }

    /** Waits for flower servo/intake steps even if the shooter has faulted. */
    private void pauseForFlower(long milliseconds) {
        ElapsedTime time = new ElapsedTime();
        while (canRun() && time.milliseconds() < milliseconds) {
            updateShooter();
            sleep(5);
        }
    }

    private void stopShooter() {
        resetIntakeJamState();
        intakeReverseActive = false;
        shooterEnabled = false;
        v2.stop();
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
        setFlowersDown(false);
        v2.commandGate(false);
        gate.setPosition(GATE_CLOSED);
    }

    private boolean canRun() {
        return opModeIsActive() && matchTimer.seconds() < AUTO_LIMIT_SEC;
    }

    // ===== Self-contained Predictive V2 runtime (R25 forward control only) =====
    private static final class PredictiveV2 {
        private static final int STRENGTH_DEFAULT = 2;
        private static final double MODEL_INITIAL_KV = 7.10 / 2550.0; // V/RPM, fallback
        private static final double MODEL_INITIAL_TAU = 0.55; // seconds, unverified
        private static final double MODEL_MIN_TAU = 0.035;
        private static final double MODEL_MAX_TAU = 2.5;
        private static final double MODEL_CONTROL_HORIZON_S = 0.060;
        private static final double MODEL_MIN_RESPONSE_S = 0.12; // delay/encoder protection
        private static final double MODEL_MAX_GAIN_V_PER_RPM = 0.018;
        private static final double[] RESPONSE_RATIOS = {0.78, 0.55, 0.40, 0.30, 0.22};
        private static final double MODEL_PREDICT_DELAY_S = 0.020; // app/HUB command delay estimate
        // R15: extra acceleration only after an encoder-confirmed shot.
        // Student tuning: smaller response scale = faster, more aggressive recovery.
        // Leave the normal recovery strength (1..5) unchanged for steady speed.
        private static final boolean SHOT_ASSIST_ENABLED = true;
        private static final double SHOT_ASSIST_RESPONSE_SCALE = 0.42;
        private static final double SHOT_ASSIST_MAX_V = 0.65; // additional motor volts
        private static final double SHOT_ASSIST_MIN_DROP_RPM = 35.0;
        private static final double SHOT_ASSIST_TAPER_RPM = 4.0; // stop extra boost near target
        private static final long SHOT_ASSIST_CONFIRM_NS = 650_000_000L;
        private static final long SHOT_ASSIST_MAX_NS = 3_500_000_000L;
        private final ShotRecoveryAssist shotAssist = new ShotRecoveryAssist();
        // V2 SAFETY / DIAGNOSTIC KNOBS. Start with these conservative, UNVALIDATED
        // values. Use empty-wheel logs to tune; never change them just to hide a fault.
        private static final double HEALTH_EWMA_S = 0.50; // smooth error over half a second
        private static final double HEALTH_NIS_LIMIT = 4.0; // empirical, not a formal statistical test
        private static final double HEALTH_BIAS_LIMIT_TICKS = 0.8;
        private static final double HEALTH_WARN_S = 1.0;
        private static final double HEALTH_FALLBACK_S = 3.0;
        private static final double HEALTH_SLOW_SAMPLE_MS = 60.0;
        private static final double HEALTH_GAIN_SCALE = 0.50;
        private final ModelHealth modelHealth = new ModelHealth();
        private double encoderReadMs = Double.NaN, sampleGapMs = Double.NaN;
        private double sampleToCommandMs = Double.NaN, powerWriteMs = Double.NaN;
        private double loopIntervalMs = Double.NaN;
        private long priorEncoderSampleNs;
        private boolean timingSlow, modelDisturbance;
        private static final double KF_COUNT_VAR = 0.55; // ticks^2; includes timing noise
        private static final double KF_QUIET_ACCEL_STD = 380.0; // RPM/s
        private static final double KF_SHOT_ACCEL_STD = 4500.0; // RPM/s
        private static final double SHOOTER_CURRENT_SOFT_A = 5.0; // NOT a hard hardware limit
        private static final long SHOOTER_CURRENT_TRIP_NS = 300_000_000L;
        private static final double SHOOTER_LOW_BATTERY_STOP_V = 9.0;
        private static final long SHOOTER_LOW_BATTERY_TRIP_NS = 500_000_000L;
        // Characterization near 2550 only; mentor may increase this after validation.
        private static final double TESTED_TARGET_MAX_RPM = 3000.0;
        private static final double FALLBACK_KP_V_PER_RPM = 0.0024;
        private int recoveryStrength = STRENGTH_DEFAULT;
        private double modelKv = MODEL_INITIAL_KV, modelTau = MODEL_INITIAL_TAU;
        private boolean modelVerified = false;
        private final VoltageAudit voltageAudit = new VoltageAudit();
        private double predictedRPM = Double.NaN, modelGainV = 0.0;
        private double fastMeasuredRPM = Double.NaN;
        private long overCurrentSinceNs;
        private boolean currentLimited;
        private double currentDutyCap = 1.0;
        private long lastLimitSampleNs;
        private final FlywheelObserver speedObserver = new FlywheelObserver();
        private static final double DEFAULT_TARGET_RPM = 2550.0;
        private static final double RPM_STEP = 10.0;
        private static final double MIN_TARGET_RPM = 0.0;
        private static final double MAX_TARGET_RPM = TESTED_TARGET_MAX_RPM;
        private static final double TICKS_PER_MOTOR_REV = 28.0;
        private static final double REFERENCE_VOLTAGE = 12.0;
        private static final double DEFAULT_HOLDING_VOLTAGE = 7.10; // estimate, not a verified calibration
        private static final double KP_DEFAULT = 0.00020; // power/RPM at 12V
        private static final double CONTROL_PERIOD_S = 0.020; // target 50 Hz, actual dt logged
        private static final long RPM_FAST_NS = 150_000_000L;
        // Dashboard only: smooth the measured RPM without changing control,
        // readiness, calibration, model identification, or raw CSV evidence.
        private static final long RPM_DISPLAY_NS = 200_000_000L;
        private static final long RPM_AVERAGE_NS = 500_000_000L;
        private static final long RPM_HISTORY_MAX_GAP_NS = 300_000_000L;
        private static final long VOLTAGE_READ_NS = 100_000_000L;
        private static final long VOLTAGE_MAX_AGE_NS = 500_000_000L;
        // Gentle spin-up ramp to avoid tripping SHOOTER OVER CURRENT (>5 A for 300 ms) on dead-stop launch.
        private static final double START_POWER = 0.70;
        private static final double STARTUP_POWER_RAMP_PER_S = 0.80;
        private static final double OVERSPEED_SAFETY_RPM = 300.0; // exceptional coast only
        private static final double RPM_READY_BAND = 10.0;
        private static final double RPM_FAST_READY_BAND = 25.0;
        private static final double RPM_READY_TIME_MS = 350.0; // strict shot-scoring test unchanged
        private static final double CAL_MIN_V = 2.0;
        private static final double CAL_MAX_V = 10.0;
        private static final long EVIDENCE_MAX_GAP_NS = 150_000_000L;
        private static final double EVIDENCE_MIN_BATTERY_V = 11.0;
        private static final double EVIDENCE_MAX_BATTERY_RANGE_V = 0.25;
        private static final double EVIDENCE_MAX_CURRENT_A = 3.0;
        private static final boolean LIVE_TRIM_ENABLED = true;
        // R14: estimate changing load from TWO independent encoder-count blocks,
        // including acceleration. No waiting for the wheel to settle after a trim.
        // Student tuning: shorter blocks = faster but noisier; keep >= 0.65 s
        // with this 28-count encoder. Gain determines how much correction we use.
        private static final long LIVE_QUIET_NS = 150_000_000L;
        private static final long LIVE_WINDOW_NS = 650_000_000L; // EACH of two blocks
        // Only permit a new independent load estimate after the gate has closed
        // and the ball-impact period has passed. Two complete count blocks are
        // still required; a new shot or intake/motion invalidates both.
        private static final long LIVE_POST_SHOT_FREEZE_NS = 750_000_000L;
        private static final double LIVE_MIN_SPINUP_S = 1.5;
        private static final double LIVE_TRIM_DEADBAND_RPM = 5.0;
        private static final double LIVE_CAPTURE_BAND_RPM = 300.0;
        private static final double LIVE_FAST_DIFF_RPM = 90.0;
        private static final double LIVE_TRIM_GAIN = 0.80;
        private static final double LIVE_FINE_GAIN = 0.45;
        private static final double LIVE_FINE_THRESHOLD_V = 0.080;
        private static final double LIVE_VOLTAGE_DEADBAND_V = 0.018;
        private static final double LIVE_MAX_STEP_V = 0.20;
        private static final double LIVE_MAX_TOTAL_V = 0.60; // unchanged safety envelope
        private static final double LIVE_MAX_ESTIMATE_ERROR_V = 0.85;
        private static final double LIVE_MAX_CURRENT_RANGE_A = 0.65; // runtime only; calibration unchanged
        private static final double LIVE_MIN_TARGET_RPM = 2000.0;
        private static final double LIVE_MAX_TARGET_RPM = 3000.0;
        private double targetRPM = DEFAULT_TARGET_RPM;
        private double shooterKP = KP_DEFAULT; // actual model gain/12 for legacy CSV fields
        private double holdingVoltage = DEFAULT_HOLDING_VOLTAGE;
        // Live trim belongs only to the current target, and only to this OpMode.
        private double liveTrimV, liveTrimTarget = DEFAULT_TARGET_RPM;
        private double liveMeasuredRPM = Double.NaN;
        private double liveWindowAppliedV = Double.NaN, liveWindowTrend = Double.NaN;
        private double liveEstimatedTargetV = Double.NaN, liveCorrectionV = Double.NaN;
        private double liveFirstBlockRPM = Double.NaN, liveResidual1 = Double.NaN, liveResidual2 = Double.NaN;
        private double liveDecayFactor = Double.NaN, liveEstimateSpan = Double.NaN;
        private int liveTrimSteps;
        private long liveQuietSinceNs, liveLastAdjustmentNs;
        // Latched at full OpMode loop rate, including button taps shorter than
        // one 20 ms shooter sample. Cleared only after a control sample consumes it.
        private boolean interferenceSinceSample;
        private final LiveHoldEvidence liveEvidence = new LiveHoldEvidence(voltageAudit);
        private String liveStatus = LIVE_TRIM_ENABLED ? "WAITING" : "DISABLED";
        private String liveEvent = "NONE";
        private double actualRPM = 0;
        private double filteredRPM = 0;
        private double averageRPM = Double.NaN;
        private double shooterPower = 0;
        private double shooterBatteryV = Double.NaN;
        private double shooterCurrentA = Double.NaN;
        private double requestedShooterV = 0;
        private long lastVoltageReadNs, lastValidVoltageNs;
        // Raw values are saved even when the existing filter rejects them.
        private long batteryReadId, batteryReadFinishedNs;
        private double batteryRawSelectedV = Double.NaN, batteryBeforeReadV = Double.NaN;
        private String batteryReadStatus = "NOT READ";
        private final StringBuilder batteryRawSensors = new StringBuilder(128);
        private boolean filterInitialized = false;
        private boolean shooterOn = false;
        private boolean shooterFault = false;
        private String shooterFaultReason = "";
        private long lowBatterySinceNs;
        private boolean overspeedCoasting = false;
        private boolean rpmInRange = false;
        private boolean rpmReady = false; // strict test eligibility
        private final ElapsedTime controlTimer = new ElapsedTime();
        private final ElapsedTime spinupTimer = new ElapsedTime();
        private final ElapsedTime stableTimer = new ElapsedTime();
        // Timestamped position history; shared by the short and long RPM estimators.
        // Using all samples in each window reduces encoder quantization and time jitter.
        private final long[] rpmHistoryTime = new long[64];
        private final int[] rpmHistoryPosition = new int[64];
        private int rpmHistoryHead, rpmHistorySize;
        // Original fixed gate positions/timing. No INIT or match adjustments.
        private static final double GATE_CLOSED = 0.170; // matched to DualV31
        private static final double GATE_DEFAULT_OPEN = 0.349;
        private static final long GATE_OPEN_MS = 150;
        private static final long GATE_RESET_MS = 250;
        private boolean gatePushing = false;
        private long gateOpenCommandNs, gateClosedCommandNs;
        private double gateCommandPosition = Double.NaN;
        private final HardwareMap hardwareMap;
        private final DcMotorEx shooter;
        private final Servo gate;
        private String storageStatus = "NO SAVED MODEL - RUN EMPTY CALIBRATION";
        private boolean externalDisturbance;
        PredictiveV2(HardwareMap hardwareMap, DcMotorEx shooter, Servo gate) {
            this.hardwareMap = hardwareMap; this.shooter = shooter; this.gate = gate;
        }
        boolean load() {
            modelVerified = false;
            try {
                SharedPreferences prefs = hardwareMap.appContext.getSharedPreferences("helix_shooter_predictive_v2", 0);
                recoveryStrength = Math.max(1, Math.min(5, prefs.getInt("strength", STRENGTH_DEFAULT)));
                if (!prefs.getBoolean("verified", false)) return false;
                double v = prefs.getFloat("hold2550", -1f);
                double kv = prefs.getFloat("modelKv", -1f);
                double tau = prefs.getFloat("modelTau", -1f);
                if (!finite(v) || v < CAL_MIN_V || v > CAL_MAX_V || !validModel(kv,tau)) {
                    storageStatus = "SAVED VALUES INVALID - RECALIBRATE";
                    return false;
                }
                holdingVoltage = v; modelKv = kv; modelTau = tau;
                modelVerified = true; storageStatus = "SAVED MODEL LOADED";
            } catch (RuntimeException e) { storageStatus = "MODEL READ ERROR - " + e.getClass().getSimpleName(); }
            return modelVerified;
        }
        void start(double rpm) {
            if (!modelVerified) throw new IllegalStateException("No verified V2 model");
            targetRPM = Range.clip(rpm, MIN_TARGET_RPM, MAX_TARGET_RPM);
            gatePushing = false; gateOpenCommandNs = gateClosedCommandNs = 0;
            externalDisturbance = false;
            rpmInRange = rpmReady = false;
            filterInitialized = false; speedObserver.reset(); modelHealth.pause();
            priorEncoderSampleNs = 0; timingSlow = false;
            overCurrentSinceNs = 0; currentLimited = false; currentDutyCap = 1;
            lowBatterySinceNs = 0;
            lastLimitSampleNs = 0; rpmHistoryHead = rpmHistorySize = 0;
            averageRPM = filteredRPM = fastMeasuredRPM = Double.NaN;
            overspeedCoasting = false; shooterFault = false; shooterFaultReason = "";
            controlTimer.reset(); spinupTimer.reset(); stableTimer.reset();
            requestedShooterV = shooterPower = 0;
            liveQuietSinceNs = 0; interferenceSinceSample = true;
            liveEvidence.reset("SHOOTER STARTED"); shotAssist.reset(0, "SHOOTER STARTED");
            shooter.setPower(0); shooterOn = true;
        }
        void step(boolean disturbance) {
            externalDisturbance = disturbance;
            updateShooter();
            updateReadiness();
        }
        void commandGate(boolean open) {
            commandGatePosition(open ? GATE_DEFAULT_OPEN : GATE_CLOSED);
            if (open) gateOpenCommandNs = System.nanoTime();
            else gateClosedCommandNs = System.nanoTime();
            gatePushing = open; interferenceSinceSample = true;
        }
        private boolean shooterInterference() {
            long now = System.nanoTime();
            return externalDisturbance || gatePushing || (gateClosedCommandNs != 0 && now - gateClosedCommandNs < GATE_RESET_MS * 1_000_000L);
        }
        boolean canFire() { return shooterOn && !shooterFault && !overspeedCoasting; }
        boolean fault() { return shooterFault; }
        String faultText() { return shooterFaultReason; }
        double rawRPM() { return actualRPM; }
        double fastRPM() { return fastMeasuredRPM; }
        double power() { return shooterPower; }
        boolean ready() { return rpmReady; }
        String status() {
            if (!modelVerified) return storageStatus;
            if (modelHealth.latched) return "V2 FALLBACK - RECALIBRATE";
            if (timingSlow) return "V2 SLOW TIMING";
            if (modelHealth.warning()) return "V2 DEGRADED";
            return storageStatus + " | strength " + recoveryStrength;
        }
        void stop() { shooterOn = false; externalDisturbance = false; shooterPower = requestedShooterV = 0; shooter.setPower(0); }
        private void updateReadiness() {
            boolean inBandNow = shooterOn && !shooterFault && !overspeedCoasting
                    && !currentLimited && currentDutyCap >= 0.99
                    && filterInitialized && finite(averageRPM)
                    && Math.abs(averageRPM - targetRPM) <= RPM_READY_BAND
                    && finite(fastMeasuredRPM) && Math.abs(fastMeasuredRPM - targetRPM) <= 35
                    && Math.abs(filteredRPM - targetRPM) <= RPM_FAST_READY_BAND;
            if (inBandNow && !rpmInRange) stableTimer.reset();
            rpmInRange = inBandNow;
            rpmReady = inBandNow && stableTimer.milliseconds() >= RPM_READY_TIME_MS;
        }
        private void failShooter(String reason) {
            shooterFault = true; shooterFaultReason = reason;
            shooterPower = requestedShooterV = 0; shooter.setPower(0);
            rpmInRange = rpmReady = false;
        }
        private void commandGatePosition(double position) {
            if (Double.isNaN(gateCommandPosition) || Math.abs(position - gateCommandPosition) > 0.000001) {
                gate.setPosition(position);
                gateCommandPosition = position;
            }
        }
        // Feedforward uses the persisted 2550 RPM point plus a temporary trim
        // specific to the CURRENT target (reset when target changes).
        private double effectiveHoldingVoltage() {
            // Offset is temporary and local to the current target. Both the
            // predictor and feedforward must use the SAME adapted plant intercept.
            return holdingVoltage + (targetRPM == liveTrimTarget ? liveTrimV : 0.0);
        }

        private double feedforwardVoltage() {
            return Math.max(0, effectiveHoldingVoltage() + modelKv * (targetRPM - DEFAULT_TARGET_RPM));
        }

        // A temporary, model-based faster response after a real ball disturbance.
        // No integrator, no guessing on a dry gate pulse, no stored calibration
        // changes. Two independent speed estimates must agree on the deficit.
        private static final class ShotRecoveryAssist {
            long seenGateNs;
            double previousFast = Double.NaN, shotBaseline = Double.NaN, shotTarget = Double.NaN;
            double peakDrop, boostV, deficitRPM, extraGain;
            boolean confirmed, armed;
            String status = "IDLE";

            void reset(long gateNs, String reason) {
                seenGateNs = gateNs;
                previousFast = shotBaseline = shotTarget = Double.NaN;
                peakDrop = boostV = deficitRPM = extraGain = 0.0;
                confirmed = armed = false;
                status = reason;
            }

            double update(long now, long gateNs, boolean allowed, double target,
                          double fast, double predicted, double kv, double tau,
                          int strength, double normalGain) {
                boostV = deficitRPM = extraGain = 0.0;
                if (!SHOT_ASSIST_ENABLED || !allowed || !finite(fast) || !finite(predicted)
                        || !validModel(kv, tau) || !finite(normalGain) || normalGain < 0
                        || strength < 1 || strength > RESPONSE_RATIOS.length) {
                    reset(gateNs, "PAUSED");
                    return 0;
                }
                if (armed && shotTarget != target) reset(gateNs, "TARGET CHANGED");
                if (gateNs != 0 && gateNs != seenGateNs) {
                    seenGateNs = gateNs;
                    shotBaseline = finite(previousFast) ? previousFast : fast;
                    shotTarget = target;
                    peakDrop = 0;
                    confirmed = false;
                    // Not an old gate command from before shooter startup.
                    armed = now >= gateNs && now - gateNs <= SHOT_ASSIST_CONFIRM_NS;
                    status = armed ? "WAIT FOR COUNT DROP" : "OLD GATE";
                }
                previousFast = fast;
                if (!armed) return 0;
                long age = now - seenGateNs;
                if (age < 0 || age > SHOT_ASSIST_MAX_NS) {
                    armed = false;
                    status = "TIMEOUT";
                    return 0;
                }
                // Drop is relative to pre-shot speed, so a second ball fired before
                // recovery can still be detected. Raw SDK RPM quantization is not used.
                peakDrop = Math.max(peakDrop, shotBaseline - fast);
                if (!confirmed) {
                    if (age > SHOT_ASSIST_CONFIRM_NS) {
                        armed = false;
                        status = "NO COUNT DROP";
                        return 0;
                    }
                    if (peakDrop < SHOT_ASSIST_MIN_DROP_RPM) return 0;
                    confirmed = true;
                }
                // Model-based pole placement, same math as normalShooterVoltage,
                // but faster only during recovery. Use the LESS pessimistic of
                // independent count speed and predicted speed; no boost on overshoot.
                double response = Math.max(MODEL_MIN_RESPONSE_S,
                        tau * RESPONSE_RATIOS[strength - 1] * SHOT_ASSIST_RESPONSE_SCALE);
                double a = Math.exp(-MODEL_CONTROL_HORIZON_S / tau);
                double desired = Math.exp(-MODEL_CONTROL_HORIZON_S / response);
                double fastGain = Math.max(0, Math.min(MODEL_MAX_GAIN_V_PER_RPM,
                        kv * (a - desired) / Math.max(1e-6, 1 - a)));
                extraGain = Math.max(0, fastGain - normalGain);
                deficitRPM = Math.max(0, Math.min(target - fast, target - predicted));
                boostV = Math.min(SHOT_ASSIST_MAX_V,
                        extraGain * Math.max(0, deficitRPM - SHOT_ASSIST_TAPER_RPM));
                status = boostV > 0 ? "RECOVERY ASSIST" : "TAPERED OFF";
                return boostV;
            }
        }
        private double normalShooterVoltage(double referenceV) {
            // First-order plant: w'=(w_ss(V)-w)/tau. Pole placement selects
            // a desired response time automatically, rather than tuning P/I/D.
            // The one-sample prediction accounts for the motor command pipeline.
            double tau = modelTau;
            double kv = modelKv;
            double rpm = filterInitialized && finite(filteredRPM) ? filteredRPM : actualRPM;
            if (!finite(rpm)) return 0;
            double response = Math.max(MODEL_MIN_RESPONSE_S, tau * RESPONSE_RATIOS[recoveryStrength - 1]);
            double a = Math.exp(-MODEL_CONTROL_HORIZON_S / tau);
            double desired = Math.exp(-MODEL_CONTROL_HORIZON_S / response);
            modelGainV = Math.max(0, Math.min(MODEL_MAX_GAIN_V_PER_RPM,
                    kv * (a - desired) / Math.max(1e-6, 1 - a)));
            // Before automatic identification is verified, do not trust a guessed
            // dynamics model in the controller. Safe standard P+FF is the fallback.
            boolean advanced = modelVerified;
            if (!advanced || !speedObserver.valid || modelHealth.latched) {
                // When the model is untrusted, use measured speed (not the model estimate).
                rpm = finite(fastMeasuredRPM) ? fastMeasuredRPM : actualRPM;
                predictedRPM = rpm;
                modelGainV = FALLBACK_KP_V_PER_RPM;
            } else {
                double lastV = shooterPower * shooterBatteryV;
                double steady = steadyRPM(lastV, effectiveHoldingVoltage(), kv);
                predictedRPM = speedPrediction(rpm, steady, tau, MODEL_PREDICT_DELAY_S);
            }
            // Longer or irregular sample/command timing reduces feedback gain, not
            // the holding voltage. Never pretend software timing is actual motor delay.
            if (timingSlow || modelHealth.warning())
                modelGainV *= HEALTH_GAIN_SCALE;
            shooterKP = modelGainV / REFERENCE_VOLTAGE;
            return referenceV + modelGainV * (targetRPM - predictedRPM);
        }
        private void updateRPMEstimates(long sampleNs, int position) {
            if (rpmHistorySize > 0) {
                int newest = (rpmHistoryHead + rpmHistorySize - 1) % rpmHistoryTime.length;
                long gap = sampleNs - rpmHistoryTime[newest];
                if (gap <= 0 || gap > RPM_HISTORY_MAX_GAP_NS) {
                    rpmHistoryHead = rpmHistorySize = 0;
                }
            }
            if (rpmHistorySize == rpmHistoryTime.length) {
                rpmHistoryHead = (rpmHistoryHead + 1) % rpmHistoryTime.length;
                rpmHistorySize--;
            }
            int tail = (rpmHistoryHead + rpmHistorySize) % rpmHistoryTime.length;
            rpmHistoryTime[tail] = sampleNs;
            rpmHistoryPosition[tail] = position;
            rpmHistorySize++;
            // Retain the sample immediately at/before the long-window start.
            while (rpmHistorySize > 1) {
                int next = (rpmHistoryHead + 1) % rpmHistoryTime.length;
                if (sampleNs - rpmHistoryTime[next] < RPM_AVERAGE_NS) break;
                rpmHistoryHead = next;
                rpmHistorySize--;
            }

            double fast = estimateRPM(RPM_FAST_NS);
            fastMeasuredRPM = fast;
            averageRPM = estimateRPM(RPM_AVERAGE_NS);
            filterInitialized = finite(fast);
            // Raw fallback is only for the initial short-window history fill.
            // It cannot qualify readiness; the long window must also be valid.
            filteredRPM = filterInitialized ? fast : actualRPM;
        }

        // Least-squares slope of cumulative encoder counts vs actual sample time.
        // No additional hardware reads; handles irregular loop timing, and the
        // position subtraction (int) also handles normal 32-bit encoder rollover.
        private double estimateRPM(long windowNs) {
            return Math.abs(estimateSignedRPM(windowNs));
        }

        private double estimateSignedRPM(long windowNs) {
            if (rpmHistorySize < 3) return Double.NaN;
            int newest = (rpmHistoryHead + rpmHistorySize - 1) % rpmHistoryTime.length;
            long newestNs = rpmHistoryTime[newest];
            int newestPos = rpmHistoryPosition[newest];
            int first = rpmHistorySize - 1;
            while (first > 0) {
                int index = (rpmHistoryHead + first) % rpmHistoryTime.length;
                if (newestNs - rpmHistoryTime[index] >= windowNs) break;
                first--;
            }
            int firstIndex = (rpmHistoryHead + first) % rpmHistoryTime.length;
            if (newestNs - rpmHistoryTime[firstIndex] < windowNs) return Double.NaN;
            int n = rpmHistorySize - first;
            if (n < 3) return Double.NaN;
            double sumT = 0, sumP = 0, sumTT = 0, sumTP = 0;
            for (int k = first; k < rpmHistorySize; k++) {
                int index = (rpmHistoryHead + k) % rpmHistoryTime.length;
                double t = (rpmHistoryTime[index] - newestNs) * 1e-9;
                double pos = (double) (rpmHistoryPosition[index] - newestPos);
                sumT += t;
                sumP += pos;
                sumTT += t * t;
                sumTP += t * pos;
            }
            double denominator = n * sumTT - sumT * sumT;
            if (denominator <= 0.0) return Double.NaN;
            return ((n * sumTP - sumT * sumP) / denominator)
                    * 60.0 / TICKS_PER_MOTOR_REV;
        }

        private boolean validShooterVoltage(double volts) {
            return finite(volts) && volts >= 6.0 && volts <= 16.0;
        }

        private void updateShooterVoltage(long now) {
            if (lastVoltageReadNs != 0 && now - lastVoltageReadNs < VOLTAGE_READ_NS) return;
            lastVoltageReadNs = now;
            batteryReadId++;
            batteryBeforeReadV = shooterBatteryV;
            batteryRawSelectedV = Double.NaN;
            batteryRawSensors.setLength(0);
            try {
                double volts = readBatteryVoltage();
                batteryRawSelectedV = volts;
                if (voltageAudit.number("RAW_BATTERY_FINITE", volts)
                        && voltageAudit.atLeast("RAW_BATTERY_MIN", volts, 6.0)
                        && voltageAudit.atMost("RAW_BATTERY_MAX", volts, 16.0)) {
                    shooterBatteryV = volts;
                    lastValidVoltageNs = System.nanoTime();
                    batteryReadStatus = "ACCEPTED";
                } else batteryReadStatus = "REJECTED RAW SENSOR VALUE";
            } catch (RuntimeException e) {
                batteryReadStatus = "READ EXCEPTION " + e.getClass().getSimpleName();
            } finally {
                batteryReadFinishedNs = System.nanoTime();
            }
            // Auxiliary sample at 10 Hz; the velocity/count loop remains independent.
            shooterCurrentA = readShooterAmps();
        }
        private static final class LiveHoldEvidence {
            final VoltageAudit audit;
            long startNs, lastNs, blockStartNs;
            int startPosition, blocks, direction;
            double batteryMin, batteryMax, currentMin, currentMax;
            double voltSeconds, meanRPM, meanAppliedV, trendRPMs, spanS;
            double predictedSpeed, predictedRpmSeconds, firstRPM, firstResidual, firstSpan;
            double secondResidual, decayFactor, estimatedCorrectionV;
            String status = "WAITING";
            LiveHoldEvidence(VoltageAudit audit) { this.audit = audit; reset("WAITING"); }
            void reset(String reason) {
                startNs = lastNs = blockStartNs = 0;
                blocks = direction = 0;
                voltSeconds = predictedRpmSeconds = 0;
                meanRPM = meanAppliedV = trendRPMs = spanS = Double.NaN;
                firstRPM = firstResidual = firstSpan = secondResidual = decayFactor = estimatedCorrectionV = Double.NaN;
                batteryMin = currentMin = Double.POSITIVE_INFINITY;
                batteryMax = currentMax = Double.NEGATIVE_INFINITY;
                status = reason;
            }
            boolean add(long ns, int pos, double avg, double fast, double battery,
                        double amps, double appliedV, double target, double hold, double kv, double tau) {
                if (!finite(avg) || !finite(fast) || !finite(battery) || !finite(amps)
                        || !validModel(kv, tau) || !finite(hold)
                        || !audit.number("LIVE_APPLIED_VOLTAGE_FINITE", appliedV)
                        || audit.below("LIVE_APPLIED_VOLTAGE_MIN", appliedV, 0.0)
                        || audit.above("LIVE_APPLIED_VOLTAGE_MAX", appliedV, battery)
                        || audit.below("LIVE_EVIDENCE_BATTERY_MIN", battery, EVIDENCE_MIN_BATTERY_V)
                        || amps < 0 || amps > EVIDENCE_MAX_CURRENT_A
                        || Math.abs(avg - fast) > LIVE_FAST_DIFF_RPM) {
                    reset("REJECT LIVE MEASUREMENT"); return false;
                }
                if (lastNs != 0 && (ns <= lastNs || ns - lastNs > EVIDENCE_MAX_GAP_NS)) {
                    reset("REJECT LIVE SAMPLE GAP"); return false;
                }
                batteryMin = Math.min(batteryMin, battery); batteryMax = Math.max(batteryMax, battery);
                currentMin = Math.min(currentMin, amps); currentMax = Math.max(currentMax, amps);
                if (currentMax - currentMin > LIVE_MAX_CURRENT_RANGE_A
                        || audit.above("LIVE_WINDOW_BATTERY_SPAN", batteryMax - batteryMin,
                        EVIDENCE_MAX_BATTERY_RANGE_V)) {
                    reset("REJECT LIVE VOLTAGE / CURRENT CHANGE"); return false;
                }
                if (startNs == 0) {
                    startNs = lastNs = blockStartNs = ns;
                    startPosition = pos;
                    predictedSpeed = fast; // initial error mathematically cancels below
                    status = "COLLECTING COUNT BLOCK 1/2";
                    return false;
                }
                double dt = (ns - lastNs) * 1e-9;
                double steady = target + (appliedV - hold) / kv;
                if (!finite(steady) || steady <= 0) {
                    reset("REJECT LIVE MODEL OUTSIDE RANGE"); return false;
                }
                // Exact first-order integral for previous applied voltage over dt.
                double alpha = -Math.expm1(-dt / tau);
                predictedRpmSeconds += steady * dt + (predictedSpeed - steady) * tau * alpha;
                predictedSpeed += (steady - predictedSpeed) * alpha;
                voltSeconds += appliedV * dt;
                lastNs = ns;
                long duration = ns - blockStartNs;
                if (duration < LIVE_WINDOW_NS) return false;
                double blockS = duration * 1e-9;
                int ticks = pos - startPosition; // normal int wrap is intentional
                double measured = Math.abs((double)ticks) * 60.0 / (TICKS_PER_MOTOR_REV * blockS);
                int sign = Integer.signum(ticks);
                if (!finite(measured) || sign == 0 || (direction != 0 && sign != direction)
                        || Math.abs(measured - target) > LIVE_CAPTURE_BAND_RPM + 50.0
                        || Math.abs(measured - avg) > LIVE_FAST_DIFF_RPM) {
                    reset("REJECT LIVE COUNT BLOCK"); return false;
                }
                double residual = measured - predictedRpmSeconds / blockS;
                if (blocks == 0) {
                    firstRPM = measured;
                    firstResidual = residual;
                    firstSpan = blockS;
                    direction = sign;
                    blocks = 1;
                    blockStartNs = ns;
                    startPosition = pos;
                    predictedRpmSeconds = 0;
                    status = "COLLECTING COUNT BLOCK 2/2";
                    return false;
                }
                secondResidual = residual;
                spanS = (ns - startNs) * 1e-9;
                meanRPM = measured; // newest independent count block
                meanAppliedV = voltSeconds / spanS;
                trendRPMs = (measured - firstRPM) / ((firstSpan + blockS) * 0.5);
                // Allow unequal block lengths: average of exp(-t/tau) in a block.
                double f1 = -Math.expm1(-firstSpan / tau) * tau / firstSpan;
                double f2 = -Math.expm1(-blockS / tau) * tau / blockS;
                decayFactor = Math.exp(-firstSpan / tau) * f2 / f1;
                // r2 = decay*r1 - (1-decay)*loadVolts/kv.
                // The initial velocity error is eliminated, even while accelerating.
                estimatedCorrectionV = kv * (decayFactor * firstResidual - secondResidual) / (1.0 - decayFactor);
                if (!finite(estimatedCorrectionV) || decayFactor < 0 || decayFactor >= 0.85
                        || Math.abs(estimatedCorrectionV) > LIVE_MAX_ESTIMATE_ERROR_V) {
                    reset("REJECT LIVE MODEL RESIDUAL"); return false;
                }
                blocks = 2;
                status = "DYNAMIC LOAD ESTIMATED";
                return true;
            }
        }
        // Separate, bounded runtime feedforward learning. NEVER changes Kv, tau,
        // recovery strength, calibration storage or shot recovery settings.
        private void updateLiveTrim(long now, long encoderSampleNs, int position,
                                    double previousPower, boolean voltageValid,
                                    boolean interferenceLatched) {
            if (targetRPM != liveTrimTarget) {
                liveTrimTarget = targetRPM;
                liveTrimV = 0.0;
                liveTrimSteps = 0;
                liveWindowAppliedV = liveWindowTrend = liveEstimatedTargetV = liveCorrectionV = Double.NaN;
                liveFirstBlockRPM = liveResidual1 = liveResidual2 = liveDecayFactor = liveEstimateSpan = Double.NaN;
                liveMeasuredRPM = Double.NaN;
                liveLastAdjustmentNs = 0;
                liveQuietSinceNs = 0;
                liveEvidence.reset("TARGET CHANGED");
                liveEvent = "TARGET_RESET";
            }
            if (!LIVE_TRIM_ENABLED || !modelVerified || !shooterOn || shooterFault
                    || modelHealth.latched || modelHealth.warning() || timingSlow
                    || overspeedCoasting || targetRPM < LIVE_MIN_TARGET_RPM
                    || targetRPM > LIVE_MAX_TARGET_RPM) {
                liveQuietSinceNs = 0;
                liveEvidence.reset("DISABLED / OFF / CAL");
                liveStatus = !LIVE_TRIM_ENABLED ? "DISABLED" : "PAUSED";
                return;
            }
            // Discard everything on any commanded interference, including an
            // attempted dry fire. Uncommanded impacts are detected via speed/current.
            boolean disturbed = interferenceLatched || shooterInterference()
                    || (gateOpenCommandNs != 0 && (gateClosedCommandNs < gateOpenCommandNs
                    || now - gateClosedCommandNs < LIVE_POST_SHOT_FREEZE_NS))
                    || currentLimited || currentDutyCap < 0.99
                    || !voltageValid || voltageAudit.below("LIVE_LOADED_BATTERY_MIN", shooterBatteryV, EVIDENCE_MIN_BATTERY_V)
                    || !finite(shooterCurrentA) || shooterCurrentA < 0
                    || shooterCurrentA > EVIDENCE_MAX_CURRENT_A
                    || !filterInitialized || !finite(averageRPM) || !finite(fastMeasuredRPM)
                    || Math.abs(targetRPM - averageRPM) > LIVE_CAPTURE_BAND_RPM
                    || Math.abs(fastMeasuredRPM - averageRPM) > LIVE_FAST_DIFF_RPM
                    || !finite(actualRPM) || Math.abs(actualRPM - fastMeasuredRPM) > 90.0
                    || !finite(previousPower) || previousPower < 0.01 || previousPower >= 0.98;
            if (disturbed) {
                if (liveQuietSinceNs != 0 || liveEvidence.blocks > 0) liveEvent = "DISCARD_INTERFERENCE";
                liveQuietSinceNs = 0;
                liveEvidence.reset("INTERFERENCE");
                liveStatus = "PAUSED - INTERFERENCE / RECOVERY";
                return;
            }
            if (liveQuietSinceNs == 0) liveQuietSinceNs = now;
            if (spinupTimer.seconds() < LIVE_MIN_SPINUP_S
                    || now - liveQuietSinceNs < LIVE_QUIET_NS) {
                liveEvidence.reset("QUIET / SETTLING");
                liveStatus = "WAIT QUIET / SETTLE";
                return;
            }
            // Previous duty was physically commanded during the measured interval.
            // Use the actual applied-voltage estimate, not the requested voltage.
            double baseV = holdingVoltage + modelKv * (targetRPM - DEFAULT_TARGET_RPM);
            boolean complete = liveEvidence.add(encoderSampleNs, position, averageRPM,
                    fastMeasuredRPM, shooterBatteryV, shooterCurrentA, previousPower * shooterBatteryV,
                    targetRPM, baseV + liveTrimV, modelKv, modelTau);
            liveStatus = liveEvidence.status;
            if (!complete) {
                if (liveEvidence.status.startsWith("REJECT")) {
                    liveQuietSinceNs = 0;
                    liveEvent = "DISCARD_WINDOW";
                }
                return;
            }
            liveMeasuredRPM = liveEvidence.meanRPM;
            liveFirstBlockRPM = liveEvidence.firstRPM;
            liveResidual1 = liveEvidence.firstResidual;
            liveResidual2 = liveEvidence.secondResidual;
            liveDecayFactor = liveEvidence.decayFactor;
            liveEstimateSpan = liveEvidence.spanS;
            liveWindowAppliedV = liveEvidence.meanAppliedV;
            liveWindowTrend = liveEvidence.trendRPMs;
            double error = targetRPM - liveMeasuredRPM;
            double correction = liveEvidence.estimatedCorrectionV;
            liveEstimatedTargetV = baseV + liveTrimV + correction;
            liveCorrectionV = 0.0;
            // Near target, ignore residuals small enough to be encoder quantization.
            // Do not demand zero acceleration: an inaccurate hold estimate can
            // cause a real RPM error that is still growing or shrinking.
            if (Math.abs(correction) <= LIVE_VOLTAGE_DEADBAND_V
                    || (Math.abs(error) <= LIVE_TRIM_DEADBAND_RPM && Math.abs(liveWindowTrend) < 15.0)) {
                liveEvent = "ACCEPT_NO_CHANGE";
                liveStatus = "ON TARGET / SMALL RESIDUAL";
                liveEvidence.reset("NO CHANGE");
                return;
            }
            // When truly steady, the load estimate must agree with the RPM error.
            // During acceleration the speed can be below target even with excess
            // holding voltage, so this sign test applies ONLY to steady evidence.
            if (!finite(correction) || (Math.abs(liveWindowTrend) < 10.0
                    && Math.abs(error) > 15.0 && error * correction <= 0)) {
                liveStatus = "HOLD ESTIMATE INCONSISTENT - RECHECK";
                liveEvent = "DISCARD_ESTIMATE";
                liveEvidence.reset("ESTIMATE INCONSISTENT");
                return;
            }
            double gain = Math.abs(correction) < LIVE_FINE_THRESHOLD_V ? LIVE_FINE_GAIN : LIVE_TRIM_GAIN;
            double step = voltageAudit.clip("LIVE_HOLD_STEP", gain * correction,
                    -LIVE_MAX_STEP_V, LIVE_MAX_STEP_V);
            double next = voltageAudit.clip("LIVE_HOLD_TOTAL_TRIM", liveTrimV + step,
                    -LIVE_MAX_TOTAL_V, LIVE_MAX_TOTAL_V);
            // Reject, rather than force-clamp across an unsafe discontinuity.
            if (!voltageAudit.number("LIVE_TRIM_FINITE", next)
                    || voltageAudit.below("LIVE_TRIM_HOLD_MIN", baseV + next, CAL_MIN_V)
                    || voltageAudit.above("LIVE_TRIM_HOLD_MAX", baseV + next, Math.min(CAL_MAX_V, shooterBatteryV * 0.95))
                    || Math.abs(next - liveTrimV) > LIVE_MAX_STEP_V + 1e-9
                    || Math.abs(next - liveTrimV) < 0.0001) {
                liveEvent = "TRIM_LIMIT";
                liveStatus = "TRIM LIMIT - CHECK CAL";
                liveEvidence.reset("TRIM LIMIT");
                liveLastAdjustmentNs = now;
                return;
            }
            liveCorrectionV = next - liveTrimV;
            liveTrimV = next;
            liveTrimSteps++;
            liveLastAdjustmentNs = now;
            // The next disjoint two-block estimate starts immediately. It uses
            // actual measured voltage, so acceleration from this trim is modeled.
            liveEvent = "TRIM_APPLIED";
            liveStatus = "FAST TRIM APPLIED";
            liveEvidence.reset("TRIM APPLIED");
        }
        private static boolean validModel(double kv, double tau) {
            return finite(kv) && kv >= 0.0007 && kv <= 0.008
                    && finite(tau) && tau >= MODEL_MIN_TAU && tau <= MODEL_MAX_TAU;
        }
        private static final class VoltageAudit {
            boolean enabled;
            final StringBuilder trace = new StringBuilder(1024);
            void record(String label, String lhs, String op, String rhs, boolean result) {
                if (!enabled) return;
                if (trace.length() > 0) trace.append(';');
                trace.append(System.nanoTime()).append('|').append(label).append('|')
                        .append(lhs).append('|').append(op).append('|').append(rhs)
                        .append('|').append(result);
            }
            void record(String label, double lhs, String op, double rhs, boolean result) {
                if (enabled) record(label, Double.toString(lhs), op, Double.toString(rhs), result);
            }
            boolean number(String label, double v) {
                boolean result = finite(v);
                if (enabled) record(label, Double.toString(v), "finite", "-", result);
                return result;
            }
            boolean below(String label, double v, double limit) {
                boolean result = v < limit;
                record(label, v, "<", limit, result); return result;
            }
            boolean above(String label, double v, double limit) {
                boolean result = v > limit;
                record(label, v, ">", limit, result); return result;
            }
            boolean atLeast(String label, double v, double limit) {
                boolean result = v >= limit;
                record(label, v, ">=", limit, result); return result;
            }
            boolean atMost(String label, double v, double limit) {
                boolean result = v <= limit;
                record(label, v, "<=", limit, result); return result;
            }
            double clip(String label, double v, double min, double max) {
                // Keep the SDK clamp itself exactly the same.
                double result = Range.clip(v, min, max);
                if (enabled) {
                    record(label + "_BELOW", v, "<", min, v < min);
                    record(label + "_ABOVE", v, ">", max, v > max);
                    record(label + "_RESULT", result, "in_range", min, finite(result) && result >= min && result <= max);
                }
                return result;
            }
            boolean decimal(String label, BigDecimal v, String op, BigDecimal limit) {
                int cmp = v.compareTo(limit);
                boolean result = "<".equals(op) ? cmp < 0 : ">".equals(op) ? cmp > 0 : cmp >= 0;
                if (enabled) record(label, v.toPlainString(), op, limit.toPlainString(), result);
                return result;
            }
            void clear() { trace.setLength(0); }
            String contents() { return trace.length() == 0 ? "NONE" : trace.toString(); }
        }
        private static double steadyRPM(double volts, double hold, double kv) {
            if (volts <= 0) return 0; // approximate passive coasting, never reverse
            return Range.clip(DEFAULT_TARGET_RPM + (volts - hold) / kv, 0, 7000);
        }

        private static double speedPrediction(double rpm, double steady, double tau, double dt) {
            return steady + (rpm - steady) * Math.exp(-dt / tau);
        }
        // V2 model health monitor. Uses elapsed time, not a fixed count of loop cycles.
        // A temporary shot disturbance pauses this diagnostic; it cannot condemn the model.
        // A sustained abnormal QUIET residual reduces gain, then latches P+FF fallback.
        private static final class ModelHealth {
            double meanError, meanNis, evidenceSeconds, badSeconds, cleanSeconds;
            boolean latched, warned;
            void pause() {
                meanError = 0; meanNis = 0; evidenceSeconds = 0; badSeconds = 0; cleanSeconds = 0;
            }
            void clear() { latched = false; warned = false; pause(); }
            boolean warning() { return !latched && warned; }
            void update(double dt, double error, double nis, boolean eligible) {
                if (latched) return;
                if (!eligible || !finite(dt) || dt <= 0 || dt > 0.15
                        || !finite(error) || !finite(nis)) { pause(); return; }
                double a = 1.0 - Math.exp(-dt / HEALTH_EWMA_S);
                meanError += a * (error - meanError);
                meanNis += a * (nis - meanNis);
                evidenceSeconds += dt;
                boolean bad = evidenceSeconds >= HEALTH_EWMA_S
                        && (Math.abs(meanError) > HEALTH_BIAS_LIMIT_TICKS
                        || meanNis > HEALTH_NIS_LIMIT);
                badSeconds = bad ? badSeconds + dt : 0;
                cleanSeconds = !bad && evidenceSeconds >= HEALTH_EWMA_S ? cleanSeconds + dt : 0;
                if (badSeconds >= HEALTH_WARN_S) warned = true;
                if (cleanSeconds >= HEALTH_WARN_S) warned = false;
                if (badSeconds >= HEALTH_FALLBACK_S) latched = true;
            }
            String status(boolean active, boolean verified, boolean disturbance, boolean timingSlow) {
                if (latched) return "FALLBACK - RECALIBRATE";
                if (!verified) return "UNVERIFIED - P+FF";
                if (!active) return "CHECK PAUSED";
                if (timingSlow) return "SLOW TIMING - GAIN REDUCED";
                if (warning()) return "DEGRADED - GAIN REDUCED";
                if (disturbance) return "DISTURBANCE";
                return evidenceSeconds < HEALTH_EWMA_S ? "CHECKING" : "MONITOR OK";
            }
        }

        // Two-state Kalman filter: x = [encoder position in ticks, RPM].
        // Encoder position is the measurement. Position is recentered each sample,
        // so very large encoder counts never reduce floating-point precision.
        // The covariance uses the same discrete model and quantized count variance.
        private static final class FlywheelObserver {
            double pos, rpm, p00, p01, p11, innovation;
            double quietNis = Double.NaN, sampleDt = Double.NaN;
            long lastNs;
            int lastCount, direction, goodSamples;
            boolean valid;

            void reset() {
                pos = rpm = innovation = 0;
                quietNis = sampleDt = Double.NaN;
                p00 = 1; p01 = 0; p11 = 40000;
                lastNs = 0; lastCount = direction = goodSamples = 0; valid = false;
            }

            double update(long ns, int count, double rawRPM, double ss, double tau,
                          boolean disturbance) {
                if (lastNs == 0 || ns <= lastNs || ns - lastNs > 150_000_000L
                        || !finite(ss) || !finite(tau) || tau <= 0) {
                    reset();
                    lastNs = ns; lastCount = count;
                    rpm = finite(rawRPM) ? Math.max(0, rawRPM) : 0;
                    return rpm;
                }
                double dt = (ns - lastNs) / 1e9;
                sampleDt = dt;
                int delta = count - lastCount; // normal int rollover handled
                lastNs = ns; lastCount = count;
                if (direction == 0 && Math.abs(delta) >= 3) direction = delta > 0 ? 1 : -1;
                double z = direction == 0 ? Math.abs((double) delta) : (double) direction * delta;
                double c = TICKS_PER_MOTOR_REV / 60.0;
                double a = Math.exp(-dt / tau), f01 = c * tau * (1 - a);
                pos += c * ss * dt + f01 * (rpm - ss);
                rpm = ss + (rpm - ss) * a;
                // Process uncertainty is larger during a shot, so the estimate
                // trusts real count motion instead of assuming an unloaded wheel.
                innovation = z - pos;
                // Compare to the QUIET model variance before increasing uncertainty.
                // This metric is heuristic because timing/quantization are imperfect.
                double quietQ0 = c * dt * dt * 0.5 * KF_QUIET_ACCEL_STD;
                double quietVariance = Math.max(1e-9, p00 + 2 * f01 * p01
                        + f01 * f01 * p11 + quietQ0 * quietQ0 + KF_COUNT_VAR);
                quietNis = innovation * innovation / quietVariance;
                double accelStd = disturbance || Math.abs(innovation) > 2.0
                        ? KF_SHOT_ACCEL_STD : KF_QUIET_ACCEL_STD;
                double q0 = c * dt * dt * 0.5 * accelStd;
                double q1 = dt * accelStd;
                double m00 = p00 + 2 * f01 * p01 + f01 * f01 * p11 + q0 * q0;
                double m01 = a * (p01 + f01 * p11) + q0 * q1;
                double m11 = a * a * p11 + q1 * q1;
                double variance = m00 + KF_COUNT_VAR;
                double k0 = m00 / variance, k1 = m01 / variance;
                pos += k0 * innovation;
                rpm += k1 * innovation;
                // Covariance update; guard against numerical roundoff.
                p00 = Math.max(1e-9, (1 - k0) * m00);
                p01 = (1 - k0) * m01;
                p11 = Math.max(1e-6, m11 - k1 * m01);
                pos -= z; // rebase to the newly measured count
                if (!finite(rpm) || !finite(pos) || !finite(p11)) {
                    reset();
                    return rawRPM;
                }
                rpm = Range.clip(rpm, 0, 7000);
                goodSamples++;
                valid = goodSamples >= 4;
                return rpm;
            }
        }
        private void updateShooter() {
            // Observe commands every OpMode iteration, even if not yet time for
            // another encoder/control sample. Cancel explicit calibration immediately.
            if (shooterInterference()) interferenceSinceSample = true;
            double elapsed = controlTimer.seconds();
            if (elapsed < CONTROL_PERIOD_S) return;
            controlTimer.reset();
            boolean interferenceLatched = interferenceSinceSample;
            interferenceSinceSample = false;

            long sampleStartNs = System.nanoTime();
            double previousPower = shooterPower;
            loopIntervalMs = elapsed * 1000.0;
            double previousWriteMs = powerWriteMs;
            encoderReadMs = sampleGapMs = sampleToCommandMs = powerWriteMs = Double.NaN;
            double rawTicksPerSec = Double.NaN;
            int position = 0;
            boolean measurementValid = false;
            long encoderSampleNs = sampleStartNs;
            try {
                rawTicksPerSec = shooter.getVelocity();
                long encoderReadStartNs = System.nanoTime();
                position = shooter.getCurrentPosition();
                long encoderReadEndNs = System.nanoTime();
                // Midpoint of the encoder position transaction, rather than loop time.
                encoderSampleNs = encoderReadStartNs + (encoderReadEndNs - encoderReadStartNs) / 2;
                encoderReadMs = (encoderReadEndNs - encoderReadStartNs) / 1e6;
                measurementValid = finite(rawTicksPerSec);
            } catch (RuntimeException ignored) { }
            long now = System.nanoTime();
            modelDisturbance = externalDisturbance || gatePushing
                    || (gateOpenCommandNs != 0 && now - gateOpenCommandNs < 650_000_000L);
            if (measurementValid) {
                if (priorEncoderSampleNs != 0)
                    sampleGapMs = (encoderSampleNs - priorEncoderSampleNs) / 1e6;
                priorEncoderSampleNs = encoderSampleNs;
                actualRPM = Math.abs(rawTicksPerSec) * 60.0 / TICKS_PER_MOTOR_REV;
                updateRPMEstimates(encoderSampleNs, position);
                double useKv = modelKv, useTau = modelTau, useHold = effectiveHoldingVoltage();
                double applied = finite(shooterBatteryV) ? previousPower * shooterBatteryV : 0;
                double estimate = speedObserver.update(encoderSampleNs, position, actualRPM,
                        steadyRPM(applied, useHold, useKv), useTau, modelDisturbance);
                if (modelVerified && speedObserver.valid && finite(estimate) && !modelHealth.latched) {
                    filteredRPM = estimate;
                    filterInitialized = finite(fastMeasuredRPM);
                }
            } else {
                actualRPM = averageRPM = filteredRPM = fastMeasuredRPM = Double.NaN;
                speedObserver.reset();
                filterInitialized = false;
                rpmHistoryHead = rpmHistorySize = 0;
            }
            updateShooterVoltage(now);
            boolean voltageValid = voltageAudit.number("CACHED_BATTERY_FINITE", shooterBatteryV)
                    && voltageAudit.atLeast("CACHED_BATTERY_MIN", shooterBatteryV, 6.0)
                    && voltageAudit.atMost("CACHED_BATTERY_MAX", shooterBatteryV, 16.0)
                    && lastValidVoltageNs != 0
                    && System.nanoTime() - lastValidVoltageNs <= VOLTAGE_MAX_AGE_NS;

            // Calibration/learning require a successful most-recent voltage
            // transaction, not only a still-usable cached voltage for motor control.
            boolean evidenceVoltageValid = voltageValid
                    && lastValidVoltageNs >= lastVoltageReadNs
                    && System.nanoTime() - lastVoltageReadNs <= EVIDENCE_MAX_GAP_NS;
            voltageAudit.record("CAL_VOLTAGE_FRESH", shooterBatteryV, "valid_fresh", shooterBatteryV, evidenceVoltageValid);
            if (shooterOn && !shooterFault && targetRPM > 0) {
                boolean batteryLow = !voltageValid
                        || voltageAudit.below("RUN_BATTERY_STOP", shooterBatteryV, SHOOTER_LOW_BATTERY_STOP_V);
                if (batteryLow) {
                    if (lowBatterySinceNs == 0) lowBatterySinceNs = now;
                } else {
                    lowBatterySinceNs = 0;
                }
                if (!measurementValid) failShooter("ENCODER READ FAULT");
                else if (elapsed > 0.30 && previousPower > 0.10) failShooter("CONTROL LOOP TOO SLOW");
                else if (batteryLow && now - lowBatterySinceNs >= SHOOTER_LOW_BATTERY_TRIP_NS)
                    failShooter("BATTERY LOW / SENSOR FAULT");
                else if (!finite(shooterCurrentA)) failShooter("CURRENT SENSOR FAULT");
                else if (spinupTimer.seconds() > 1.5
                        && (actualRPM < 100.0 || (finite(fastMeasuredRPM) && fastMeasuredRPM < 100))
                        && previousPower >= 0.35) failShooter("ENCODER / SPIN FAULT");
            }
            currentLimited = shooterOn && finite(shooterCurrentA) && shooterCurrentA > SHOOTER_CURRENT_SOFT_A;
            if (lastVoltageReadNs != lastLimitSampleNs) {
                lastLimitSampleNs = lastVoltageReadNs;
                if (currentLimited) {
                    currentDutyCap = Math.min(currentDutyCap, previousPower * SHOOTER_CURRENT_SOFT_A
                            / Math.max(shooterCurrentA, SHOOTER_CURRENT_SOFT_A));
                } else {
                    // Relax cap only on new current readings, not on stale samples.
                    currentDutyCap = Math.min(1, currentDutyCap + 0.12);
                }
            }
            if (currentLimited) {
                if (overCurrentSinceNs == 0) overCurrentSinceNs = now;
                else if (now - overCurrentSinceNs >= SHOOTER_CURRENT_TRIP_NS) failShooter("SHOOTER OVER CURRENT");
            } else overCurrentSinceNs = 0;
            // Timing guard uses real observed sample gaps and age, not invented Hub latency.
            // Bad timing affects control immediately; large gaps also invalidate the observer.
            timingSlow = loopIntervalMs > HEALTH_SLOW_SAMPLE_MS
                    || (finite(previousWriteMs) && previousWriteMs > HEALTH_SLOW_SAMPLE_MS)
                    || (finite(sampleGapMs) && sampleGapMs > HEALTH_SLOW_SAMPLE_MS)
                    || (measurementValid && (System.nanoTime() - encoderSampleNs) / 1e6 > HEALTH_SLOW_SAMPLE_MS);
            boolean healthEligible = shooterOn && !shooterFault && modelVerified
                    && speedObserver.valid && measurementValid && voltageValid
                    && !modelDisturbance && !timingSlow && !currentLimited && currentDutyCap >= 0.99
                    && !interferenceLatched && !shooterInterference()
                    && spinupTimer.seconds() >= 1.5 && previousPower > 0.05 && previousPower < 0.98;
            modelHealth.update(speedObserver.sampleDt, speedObserver.innovation, speedObserver.quietNis, healthEligible);
            if (modelHealth.latched && measurementValid) {
                filteredRPM = finite(fastMeasuredRPM) ? fastMeasuredRPM : actualRPM;
                filterInitialized = finite(fastMeasuredRPM);
            }
            overspeedCoasting = false;
            requestedShooterV = 0;
            predictedRPM = Double.NaN;
            if (!shooterOn || shooterFault || targetRPM <= 0) {
                shooterPower = 0;
            } else if (actualRPM > Math.min(MAX_TARGET_RPM + 100.0,
                    targetRPM + OVERSPEED_SAFETY_RPM)) {
                // Exceptional guard, not a regular overshoot controller.
                overspeedCoasting = true;
                shooterPower = 0;
            } else {
                requestedShooterV = normalShooterVoltage(feedforwardVoltage());
                boolean assistAllowed = modelVerified
                        && measurementValid && voltageValid && filterInitialized
                        && speedObserver.valid && !currentLimited && currentDutyCap >= 0.99
                        && targetRPM >= LIVE_MIN_TARGET_RPM && targetRPM <= LIVE_MAX_TARGET_RPM
                        && spinupTimer.seconds() >= 1.5 && !modelHealth.latched && !modelHealth.warning() && !timingSlow;
                requestedShooterV += shotAssist.update(now, gateOpenCommandNs, assistAllowed,
                        targetRPM, fastMeasuredRPM, predictedRPM, modelKv, modelTau, recoveryStrength, modelGainV);
                double upperLimit = Range.clip(START_POWER
                        + spinupTimer.seconds() * STARTUP_POWER_RAMP_PER_S, START_POWER, 1.0);
                // Best effort sampled protection; not a hardware current clamp.
                upperLimit = Math.min(upperLimit, currentDutyCap);
                shooterPower = Range.clip(requestedShooterV / shooterBatteryV, 0.0, upperLimit);
            }
            if (!shooterOn || shooterFault || overspeedCoasting || targetRPM <= 0)
                shotAssist.reset(gateOpenCommandNs, "PAUSED");
            // Learn AFTER calculating this cycle's output. A new trim applies on the
            // next control sample, so telemetry/log distinguish the change from power.
            updateLiveTrim(now, encoderSampleNs, position, previousPower, evidenceVoltageValid, interferenceLatched);
            long powerWriteStart = System.nanoTime();
            sampleToCommandMs = measurementValid ? (powerWriteStart - encoderSampleNs) / 1e6 : Double.NaN;
            shooter.setPower(shooterPower);
            powerWriteMs = (System.nanoTime() - powerWriteStart) / 1e6;
        }
        private static boolean finite(double value) {
            return !Double.isNaN(value) && !Double.isInfinite(value);
        }
        private double readBatteryVoltage() {
            double lowest = Double.POSITIVE_INFINITY;
            int index = 0;
            for (VoltageSensor sensor : hardwareMap.voltageSensor) {
                double volts = sensor.getVoltage();
                String label = "SENSOR_" + index;
                if (batteryRawSensors.length() > 0) batteryRawSensors.append(';');
                batteryRawSensors.append(index).append('=').append(volts);
                index++;
                if (voltageAudit.above(label + "_POSITIVE", volts, 0)
                        && voltageAudit.below(label + "_LOWEST", volts, lowest)) lowest = volts;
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
    }
}
