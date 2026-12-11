package org.firstinspires.ftc.teamcode.TeleOp;

import android.annotation.SuppressLint;
import android.content.SharedPreferences;
import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.PwmControl;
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
import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.math.BigDecimal;
import java.math.MathContext;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * HELIX HYDRAULICS #25879 - competition TeleOp, FTC SDK 12.0.
 * BOTH gamepads: A shooter toggle; X intake hold; Y = one timed gate pulse (any RPM).
 * B toggles BOTH flowers UP/DOWN; LB+B toggles the stick (both pads).
 * Match D-pad LEFT reverse intake disabled. R2 hold = 25% manual drive/turn.
 * L2 press = one fast IMU-controlled left/right/return shake. Center sticks first.
 * Y ignored during shake; release and press again after return. Joysticks cancel.
 * D-pad RIGHT hold = align to an upright HIVE on your alliance (turn only).
 * Release to stop aiming; joysticks or Y cancel aim until released. Camera acquires heading; IMU turns in bounded steps; camera validates.
 * INIT D-pad LEFT=RED, RIGHT=BLUE. Gate stays closed; no gate adjustments.
 * INIT holds both flowers UP; no manual jogging. B tunes strength in INIT.
 * SHOOTER: discrete state-space position/RPM Kalman observer + model-derived
 * feedback (pole placement), voltage feedforward and latency prediction.
 * FIRST TEST: remove ALL balls, guard the wheel, keep robot still.
 * INIT: LB arms full auto model calibration, X/B choose recovery strength 1-5.
 * INIT: RB optionally arms verification-only of the model reconstructed from the
 * Dec 3, 10:08 AM log (same physical shooter only). LB cancels this and selects
 * full calibration. RB again disarms. Neither option starts the wheel in INIT.
 * With RB armed: START, release buttons, A; coast and verify before saving.
 * Never use the recovered profile after a wheel, motor, encoder or gearbox change.
 * START, release buttons, press A. Calibration finds holding voltage, measures
 * two distinct steady speeds, fits the acceleration time constant from counts,
 * coasts to a stop, restarts and verifies. Wait for SHOOTER MODEL VERIFIED & SAVED.
 * Phase 1 captures a stable speed within +/-30 RPM, then learns the slope
 * and adjusts the holding voltage to 2550. Final verification remains +/-5 RPM.
 * Next INIT must say SHOOTER: SAVED MODEL LOADED. CAMERA ONLY status is
 * unrelated; camera calibration is optional and per run. Do not re-arm LB
 * when you only want to use an already loaded shooter model.
 * A cancels; STOP always stops. Do not touch the mechanism during restart.
 * R25: match-only forward jam boost; maximum 200 ms, current-limited.
 * No automatic reversal or target change. Intake stays disabled; gate closed.
 * A persistent jam or electrical fault still stops the motor.
 * Match: LB + UP/DOWN changes strength, plain UP/DOWN changes RPM.
 * BACK shows details. Y = fixed timed pulse (blocked during intake).
 * BACK then test three identical balls per strength, stationary, waiting READY
 * before every Y press. Try level 2, then 3; only increase if overshoot stays low.
 * The best tested (not automatically applied) level needs 3 clean shots,
 * no 3-second timeout and <=40 RPM estimated/measured peak overshoot.
 * V2: separate calibration/settings from V1. Recalibrate at 2550 RPM.
 * MODEL HEALTH on main screen: CHECKING/MONITOR OK, DISTURBANCE, DEGRADED,
 * SLOW TIMING, or FALLBACK - RECALIBRATE. BACK shows residual/timing data.
 * DEGRADED or slow timing halves feedback gain. Sustained quiet prediction
 * error latches measured-speed P+FF for this OpMode; no live learning or
 * scored shots in fallback. Successful empty calibration clears the latch.
 * The 20ms prediction is still assumed; software timings do not measure true
 * motor latency. All thresholds need testing on the real robot.
 * Forward shooter controller unchanged. X is disabled whenever shooting is ON.
 * With shooting OFF, intake starts without a reverse RPM interlock.
 * The separate reverse regulator brakes a spinning flywheel before reversing.
 * Release X = stop both motors; A restarts.
 * CSV: adb pull /sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/shooterLogs
 * Always test with flywheel guarded, clear launch area, and a person ready to STOP.
 * Camera startup is optional: D-pad LEFT/RIGHT in INIT selects an alliance
 * and opens vision. For empty-wheel calibration, arm LB or RB first and
 * leave alliance unselected; no camera is opened. Restart TeleOp to use vision.
 * SDK owns VisionPortal shutdown; do not manually close it during OpMode stop.
 * Optional INIT camera calibration: align the ball exit at exactly 35 in
 * horizontally from the center of the HIVE mouth; hold A for 1 second.
 * Drivetrain, shooter and intake remain OFF in INIT.
 * Match D-pad UP/DOWN +/-10 RPM; no gate trim.
 * BACK (front center button) diagnostics; R2 or L3/R3 precision drive/turn.
 * Match LB+UP/DOWN tunes recovery.
 * Gate: fixed 150 ms open / 250 ms closed reset. No repeats while Y is held.
 * X (shooter OFF only): feed immediately (subject to gate/current/fault safety), and command
 * reverse at INTAKE_REVERSE_SHOOTER_RPM independently.
 * Release X stops both intake motors in intake mode; no automatic forward restart.
 * A turns shooting OFF; release X before requesting intake again.
 * Both flowers start raised; their positional PWM stays enabled during INIT/match.
 * In match, B toggles both flowers together; they hold the selected position.
 * Preserves original hardware names, motor directions, camera/IMU aiming and
 * 28 ticks/motor revolution (1:1). Test aiming with shooter OFF first.
 */
@TeleOp(name = "25879 R25 - Predictive Shooter Dual V2", group = "25879 Tuning")
public class AndroidPredictiveShooterDualV2 extends LinearOpMode {
    private DcMotor frontLeft, backLeft, frontRight, backRight;
    private DcMotorEx shooter;
    private DcMotor ballPusher;
    private Servo gate, stick;
    // Expansion Hub: port 1 flower1 (robot right), port 2 flower2 (robot left).
    // The names, not the physical port numbers, identify them in hardwareMap.
    private Servo flower1, flower2;
    // ===== FLOWER SERVO SETTINGS (logical position 0.0 to 1.0) =====
    // Tune each UP position to hold the flower without pushing into a hard stop.
    // A positional servo supplies its own holding torque; there is no force command.
    private static final double FLOWER1_STANDING_POSITION = 0.75;
    private static final double FLOWER1_DOWN_POSITION = 0.10;
    private static final double FLOWER2_STANDING_POSITION = 0.75;
    private static final double FLOWER2_DOWN_POSITION = 0.10;
    // Preserve the previous direction. Set true only if left linkage is mirrored.
    private static final boolean FLOWER2_REVERSED = false;
    // Refresh commanded positions at 2 Hz, not every fast shooter iteration.
    private static final long FLOWER_HOLD_REFRESH_NS = 500_000_000L;
    private boolean flowersDown;
    private boolean flowerServosReady;
    private long lastFlowerHoldNs;
    private long lastFlowerMoveNs;
    private String flowerStatus = "NOT CONFIGURED";

    // ===== STUDENT / MENTOR SHOOTER SETTINGS =====
    // The main tuning knob is strength 1-5. Start at 2. Increase ONE level only
    // if recovery is too slow; decrease if overshoot or repeated oscillation.
    // Do NOT copy coefficients from other robots. Run empty calibration first.
    private static final int STRENGTH_DEFAULT = 2;
    private static final double MODEL_INITIAL_KV = 7.10 / 2550.0; // V/RPM, fallback
    private static final double MODEL_INITIAL_TAU = 0.55; // seconds, unverified
    private static final double MODEL_STEP_V = 0.85; // safe downward test, then step back
    private static final double MODEL_MIN_TAU = 0.035;
    private static final double MODEL_MAX_TAU = 2.5;
    private static final double MODEL_TRACE_S = 3.0;
    // Build identifier is visible on INIT and captured in every CSV row.
    private static final String CAL_BUILD = "CAL-R25-FORWARD-CLEAR";
    // Latest hardware candidate: PredictiveShooter_1796323153983.csv.
    // Replay of 145 position/voltage samples matched the accepted R9 fit.
    // R9 timed out in verification, NOT identification. RB reuses only the
    // fitted dynamics and runs the full independent physical verification.
    // These are ONLY trial seeds. They never mark the model verified or save it.
    private static final double RECOVERED_LOW_RPM = 2196.6879047371053;
    private static final double RECOVERED_HIGH_RPM = 2535.8215098138403;
    private static final double RECOVERED_HIGH_VOLTS = 6.786670382946557;
    private static final double RECOVERED_KV = 0.0025063868259462873; // measured 0.85 V step
    private static final double RECOVERED_TAU_S = 1.4662432071987566;
    private static final double RECOVERED_RMSE_REV = 0.03744158836809609;
    private static final int RECOVERED_SAMPLE_COUNT = 145;
    private static final double RECOVERED_HOLD_VOLTS = RECOVERED_HIGH_VOLTS +
            RECOVERED_KV * (2550.0 - RECOVERED_HIGH_RPM);
    private static final double MODEL_MAX_POSITION_RMSE_REV = 0.55; // absolute limit
    private static final double MODEL_MAX_RELATIVE_FIT_ERROR = 0.35; // unchanged dynamic limit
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
    // ===== INTAKE ANTI-JAM: EDIT THIS ONE RPM VALUE =====
    private static final double INTAKE_REVERSE_SHOOTER_RPM = 100.0;
    // Separate reverse-only controller; normal predictive settings are untouched.
    private static final double INTAKE_REVERSE_MAX_V = 2.5;
    private static final double INTAKE_REVERSE_MAX_DUTY = 0.25;
    private static final long INTAKE_REVERSE_WINDOW_NS = 200_000_000L;
    private static final double INTAKE_REVERSE_STOP_RPM = 60.0;
    private static final long INTAKE_REVERSE_STOP_STABLE_NS = 100_000_000L;
    private static final long INTAKE_REVERSE_BRAKE_TIMEOUT_NS = 4_000_000_000L;
    private static final long INTAKE_REVERSE_SPIN_TIMEOUT_NS = 3_000_000_000L;
    private final IntakeReverseControl intakeReverse = new IntakeReverseControl();
    private boolean intakeReverseActive;
    private boolean intakeReverseStopping;
    private long intakeReverseStoppedSinceNs;
    private double intakeSignedRPM = Double.NaN;
    private long intakeOverCurrentSinceNs;
    // ===== FORWARD JAM CLEARING (MATCH ONLY) =====
    // One bounded boost per obstruction; no reverse, no target RPM change.
    private static final long JAM_DETECTION_MS = 150;
    private static final long JAM_BOOST_MAX_MS = 200;
    private static final double JAM_BOOST_MAX_POWER = 1.0;
    private static final double JAM_STALL_RPM = 100.0;
    private static final double JAM_CLEAR_RPM = 250.0;
    private static final double JAM_MIN_TARGET_RPM = 1000.0;
    private static final double JAM_MIN_POWER = 0.30;
    private static final long JAM_REARM_MS = 500;
    private final ForwardJamClear jamClear = new ForwardJamClear();
    private static final double SHOOTER_CURRENT_SOFT_A = 5.0; // NOT a hard hardware limit
    private static final long SHOOTER_CURRENT_TRIP_NS = 300_000_000L;
    private static final double SHOOTER_LOW_BATTERY_STOP_V = 10.0;
    // Characterization near 2550 only; mentor may increase this after validation.
    private static final double TESTED_TARGET_MAX_RPM = 3000.0;
    private static final double FALLBACK_KP_V_PER_RPM = 0.0024;
    private int recoveryStrength = STRENGTH_DEFAULT;
    private double modelKv = MODEL_INITIAL_KV, modelTau = MODEL_INITIAL_TAU;
    private boolean modelVerified = false;
    private double trialKv = MODEL_INITIAL_KV, trialTau = MODEL_INITIAL_TAU;
    private double lowVoltage, lowRPM, highRPM, modelFitRmse = Double.NaN;
    // Keep the candidate and failure evidence after modelTrial becomes false.
    private double lastFitKv = Double.NaN, lastFitTau = Double.NaN;
    private double lastFitRmseLimit = Double.NaN, lastFitBestTau = Double.NaN;
    private double lastFitDeltaRPM = Double.NaN, lastFitDynamicRmseLimit = Double.NaN;
    private double lastFitRelativeError = Double.NaN;
    private double lastFitLowRPM = Double.NaN, lastFitHighRPM = Double.NaN;
    private int lastFitSamples;
    private String lastFitStatus = "NOT ATTEMPTED";
    private final VoltageAudit voltageAudit = new VoltageAudit();
    private long lastHoldBatteryReadId, lastHoldCheckNs, loggedHoldCheckNs;
    private String savedLoadVoltageAudit = "NOT READ";
    private HoldVoltageResult lastHoldCheck = new HoldVoltageResult(Double.NaN, Double.NaN,
            Double.NaN, Double.NaN);
    private String calMathSelfTest = "NOT RUN";
    private double calSelfTestPrimitiveHold = Double.NaN, calSelfTestDecimalHold = Double.NaN;
    private double predictedRPM = Double.NaN, modelGainV = 0.0;
    private double fastMeasuredRPM = Double.NaN;
    private long overCurrentSinceNs;
    private boolean currentLimited;
    private double currentDutyCap = 1.0;
    private long lastLimitSampleNs;
    private static final int TEST_SHOTS_PER_LEVEL = 3;
    private static final double TEST_MAX_OVERSHOOT_RPM = 40.0;
    private static final double TEST_MIN_DROP_RPM = 35.0;
    private final int[] testShots = new int[5], testTimeouts = new int[5];
    private final double[] testRecoverySum = new double[5], testPeakOvershoot = new double[5];
    private double testTargetRPM = DEFAULT_TARGET_RPM, testGatePosition = Double.NaN;
    private double shotMeasuredMinRPM, shotMeasuredMaxRPM;
    private boolean shotTestEligible;
    private int shotStrength;
    private final FlywheelObserver speedObserver = new FlywheelObserver();
    private final List<ModelSample> modelTrace = new ArrayList<>();
    private long modelTraceStartNs;
    private int modelTraceStartPos, modelTraceDirection;
    private String modelStatus = "MODEL NOT CALIBRATED - LB IN INIT";
    private boolean modelTrial, calibrationBlockedThisLoop;
    // The independent runtime load estimator is bounded and never changes
    // the verified dynamics or recovery strength.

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
    private static final double START_POWER = 0.55;
    private static final double STARTUP_POWER_RAMP_PER_S = 0.60;
    private static final double OVERSPEED_SAFETY_RPM = 300.0; // exceptional coast only
    private static final double RPM_READY_BAND = 10.0;
    private static final double RPM_FAST_READY_BAND = 25.0;
    private static final double RPM_READY_TIME_MS = 350.0; // strict shot-scoring test unchanged
    // Tunable match display readiness; true encoder measurements only.
    private static final double DRIVER_READY_ENTER_AVG_RPM = 10.0;
    private static final double DRIVER_READY_ENTER_FAST_RPM = 35.0;
    private static final double DRIVER_READY_EXIT_AVG_RPM = 15.0;
    private static final double DRIVER_READY_EXIT_FAST_RPM = 40.0;
    private static final double DRIVER_READY_HARD_AVG_RPM = 25.0;
    private static final double DRIVER_READY_HARD_FAST_RPM = 60.0;
    private static final long DRIVER_READY_ENTER_NS = 250_000_000L;
    private static final long DRIVER_READY_EXIT_NS = 120_000_000L;
    private static final long DRIVER_READY_MAX_SAMPLE_AGE_NS = 150_000_000L;

    // Explicit, empty-shooter calibration: fixed-voltage identification followed
    // by an independent stop/restart and verification using the normal controller.
    private static final long CAL_SETTLE_NS = 6_000_000_000L;
    private static final long CAL_TIMEOUT_NS = 240_000_000_000L; // pre-match maintenance, not during a match
    private static final long CAL_COAST_TIMEOUT_NS = 15_000_000_000L;
    private static final long CAL_STOP_STABLE_NS = 500_000_000L;
    // Phase 1 identifies a stable plateau NEAR target; exact speed is only
    // required in the final closed-loop verification. This prevents chasing
    // small open-loop changes as the motor warms up.
    private static final double CAL_CAPTURE_RPM = 30.0;
    private static final double CAL_HIGH_MAX_ERROR_RPM = 60.0;
    private static final double CAL_TOL_RPM = 5.0; // unchanged final verification
    private static final double CAL_EVIDENCE_MIN_BATTERY_V = 10.8; // loaded voltage
    private static final long CAL_LOW_BATTERY_TIMEOUT_NS = 5_000_000_000L;
    private static final double CAL_STABILITY_RPM = 5.0;
    private static final double CAL_VOLTS_PER_RPM = 0.0020; // conservative first estimate
    private static final int CAL_MAX_MODEL_RETRIES = 2; // fresh low/high pair only
    private static final long CAL_MODEL_PHASE_TIMEOUT_NS = 45_000_000_000L;
    private static final double CAL_MIN_V = 2.0;
    private static final double CAL_MAX_V = 10.0;
    private static final double CAL_MAX_STEP_V = 0.30;
    // VERIFICATION TUNING ONLY: no effect on shot recovery during a match.
    // A gentle voltage correction while the wheel stays spinning avoids
    // changing bearing/friction conditions by stopping and starting again.
    private static final double CAL_VERIFY_CORRECTION_GAIN = 0.60; // 60% of predicted correction
    private static final double CAL_VERIFY_MAX_STEP_V = 0.080; // 80 mV per quiet window
    private static final double CAL_VERIFY_SETTLE_MIN_S = 3.0;
    private static final double CAL_VERIFY_SETTLE_MAX_S = 6.0;
    private static final double CAL_VERIFY_SETTLE_TAU_MULTIPLIER = 4.0;

    // Shared evidence requirements: THREE independent 1-second encoder-count
    // blocks, with no intervening disturbance. Reset the WHOLE sequence on error.
    private static final long EVIDENCE_BLOCK_NS = 1_000_000_000L;
    private static final long EVIDENCE_MAX_GAP_NS = 150_000_000L;
    private static final int EVIDENCE_BLOCKS = 3;
    private static final double EVIDENCE_MAX_RPM_RANGE = 20.0; // 500 ms RPM range
    private static final double EVIDENCE_FAST_DIFF_RPM = 55.0;
    private static final double EVIDENCE_BLOCK_DIFF_RPM = 12.0;
    private static final double EVIDENCE_MIN_BATTERY_V = 11.0;
    private static final double EVIDENCE_MAX_BATTERY_RANGE_V = 0.25;
    private static final double EVIDENCE_MAX_CURRENT_A = 3.0;
    private static final double EVIDENCE_MAX_CURRENT_RANGE_A = 0.45;

    // Independent, optional in-match self-calibration. No changes to KP, no
    // accumulated error from a shot, no negative power, no writes to preferences.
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
    // Model verification (usable this run) and durable storage are different.
    private boolean shooterModelSaved = false;
    private String shooterStorageStatus = "NO SAVED MODEL - RUN EMPTY CALIBRATION";
    private SharedPreferences shooterPreferences;
    private boolean kpTuneLatched = true;
    private boolean calButtonLatched = true;
    private boolean shooterCalArmed = false;
    private boolean recoveredModelArmed = false;
    private boolean recoveredModelButtonLatched = true;
    private String calFitSource = "NONE";
    private boolean shooterCalActive = false;
    private enum CalPhase { IDLE, FIXED, MODEL_LOW, MODEL_HIGH, COAST, VERIFY }
    private CalPhase calPhase = CalPhase.IDLE;
    private double calVoltage, calMeasuredRPM = Double.NaN;
    private long calStartNs, calPhaseStartNs, calStoppedSinceNs;
    private int calAdjustments, calModelRetries;
    private int calVerifyRestarts, calVerifyCorrections;
    private long calVerifySettleNs = CAL_SETTLE_NS;
    private double calVerifyInitialHoldV = Double.NaN, calVerifyPreviousHoldV = Double.NaN;
    private String calRetryReason = "NONE";
    private String calEndPhase = "NONE";
    private long calEndNs;
    private double calPreviousFixedRPM = Double.NaN, calPreviousFixedV = Double.NaN;
    private double calCorrectionError = Double.NaN, calCorrectionSlope = Double.NaN;
    private double calCorrectionV = Double.NaN;
    private double calLastBlockMin = Double.NaN, calLastBlockMax = Double.NaN;
    private double lastFitTraceSpanS = Double.NaN, lastFitTraceMaxGapS = Double.NaN;
    private double lastFitTraceMinV = Double.NaN, lastFitTraceMaxV = Double.NaN;
    private double lastFitComputeMs = Double.NaN;
    private int lastFitBadSample = -1;
    private String lastFitArithmetic = "NOT ATTEMPTED";
    private final StableRpmEvidence calEvidence = new StableRpmEvidence(CAL_EVIDENCE_MIN_BATTERY_V, voltageAudit, "CAL_EVIDENCE");
    private long calLowBatterySinceNs;
    private String shooterCalStatus = "FIRST TIME: EMPTY CALIBRATION (LB)";
    private String calEvent = "NONE";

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
    private boolean overspeedCoasting = false;
    private boolean rpmInRange = false;
    private boolean rpmReady = false; // strict test eligibility
    private final DriverReadiness driverReadiness = new DriverReadiness();
    private final ElapsedTime controlTimer = new ElapsedTime();
    private final ElapsedTime spinupTimer = new ElapsedTime();
    private final ElapsedTime stableTimer = new ElapsedTime();

    // Timestamped position history; shared by the short and long RPM estimators.
    // Using all samples in each window reduces encoder quantization and time jitter.
    private final long[] rpmHistoryTime = new long[64];
    private final int[] rpmHistoryPosition = new int[64];
    private int rpmHistoryHead, rpmHistorySize;

    // Diagnostics follow the actual timed gate command, not the Y button.
    // A gate pulse is not proof that a ball passed through the flywheel.
    private boolean shotTracking, previousGateCommand;
    private long shotStartNs, shotReleaseNs, shotStableSinceNs;
    private double shotMinRPM, shotMaxRPM, shotTimeMs = Double.NaN;
    private double shotTargetRPM;
    private String shotStatus = "--";
    private BufferedWriter shooterLog;
    private long logStartNs, logFlushNs;
    private String logName = "OFF";

    // Original fixed gate positions/timing. No INIT or match adjustments.
    private static final double GATE_CLOSED = 0.189;
    private static final double GATE_DEFAULT_OPEN = 0.349;
    private static final long GATE_OPEN_MS = 150;
    private static final long GATE_RESET_MS = 250;
    private static final double STICK_CLOSED = 0.80;
    private static final double STICK_OPEN = 0.20;
    private boolean stickOpen = false;
    private boolean gatePushing = false;
    private boolean gateYWasHeld;
    private long gateOpenCommandNs, gateClosedCommandNs;
    private double lastGatePulseMs = Double.NaN;
    // Last command, not measured servo angle. Avoid repeated writes/jitter.
    private double gateCommandPosition = Double.NaN;
    private double intakeMotorCommand = 0.0;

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
    private String cameraStatus = "OFF - SELECT ALLIANCE";
    private boolean cameraInitAttempted;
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
            RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD;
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

    // ===== L2 BALL SHAKE (both gamepads, MATCH only) =====
    // Right/left are yaw turns in place, NOT sideways strafes. The IMU
    // measures yaw; no encoder-only guess or timed return is accepted.
    // Start gentle. Tune on a clear field with the shooter OFF.
    private static final double SHAKE_TRIGGER_THRESHOLD = 0.15;
    private static final double SHAKE_ANGLE_DEG = 4.0;       // each side of original yaw
    private static final double SHAKE_SWEEP_POWER = 0.32;    // fast outward/reversal power
    private static final double SHAKE_SWEEP_TOLERANCE_DEG = 0.60;
    private static final double SHAKE_RETURN_TOLERANCE_DEG = 0.80;
    private static final double SHAKE_RETURN_KP = 0.055;
    private static final double SHAKE_RETURN_KD = 0.0025;
    private static final double SHAKE_RETURN_MIN_POWER = 0.09;
    private static final double SHAKE_RETURN_MAX_POWER = 0.23;
    private static final double SHAKE_RETURN_COAST_S = 0.040;
    private static final double SHAKE_MAX_EXCURSION_DEG = 10.0;
    private static final double SHAKE_STILL_RATE_DEG_S = 4.0;
    private static final long SHAKE_CAPTURE_STABLE_NS = 60_000_000L;
    private static final long SHAKE_RETURN_STABLE_NS = 120_000_000L;
    private static final long SHAKE_CAPTURE_TIMEOUT_NS = 600_000_000L;
    private static final long SHAKE_SWEEP_TIMEOUT_NS = 900_000_000L;
    private static final long SHAKE_RETURN_TIMEOUT_NS = 1_500_000_000L;
    private static final long SHAKE_SESSION_TIMEOUT_NS = 4_000_000_000L;
    private static final long SHAKE_DISTURBANCE_NS = 250_000_000L;
    private enum ShakePhase { IDLE, CAPTURE, RIGHT, LEFT, RETURN }
    private ShakePhase shakePhase = ShakePhase.IDLE;
    private boolean shakeWasHeld, shakeIncomplete, shakeYBlocked;
    private double shakeReferenceYaw = Double.NaN;
    private double shakePhaseOriginYaw = Double.NaN;
    private double shakeFinalError = Double.NaN;
    private double shakePeakExcursion;
    private long shakeStartNs, shakePhaseStartNs, shakeStableSinceNs, shakeLastImuNs;
    private long shakeFinishedNs;
    private String shakeStatus = "L2: SHAKE BALL";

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
    private String calibrationStatus = "NOT SET FOR THIS RUN";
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
        try {
            initializeHardware();
            runCalibrationMathSelfTest();
            initializeImu();
            // Vision starts only when an alliance is explicitly chosen in INIT.
            runInitSetup();
            if (isStopRequested()) return;
            holdBothFlowersUp(); // Always begin the match with both raised.
            controlTimer.reset();
            screenTimer.reset();
            openShooterLog();
            // A held aim button from INIT must be released after START.
            aimNeedsRelease = gamepad1.dpad_right || gamepad2.dpad_right;
            if (aimNeedsRelease) aimStatus = "RELEASE AIM AFTER START";
            shakeWasHeld = shakeRequested(); // No automatic shake from INIT.
            clearPoseWindow();
            while (opModeIsActive()) {
                updateButtons();
                syncIntakeShooter();
                updateShooter();
                updateShooterStatus();
                if (shooterCalActive || calibrationBlockedThisLoop) {
                    // Calibration owns the shooter; no motion/feed is allowed.
                    if (shakeActive()) finishShake("CANCELLED - CALIBRATION", System.nanoTime());
                    shakeWasHeld = shakeRequested(); // Require a new press afterwards.
                    ballPusher.setPower(0);
                    intakeMotorCommand = 0.0;
                    applyDrive(0, 0, 0);
                    gatePushing = false;
                    commandGatePosition(GATE_CLOSED);
                    gateYWasHeld = gateRequested();
                } else {
                    updateIntakeAndServos();
                    updateDrive();
                }
                calibrationBlockedThisLoop = false;
                maintainFlowerHold(System.nanoTime());
                updateDashboard();
                idle();
            }
        } finally {
            // Attempt every shutdown action even if one hardware device fails.
            stopAllMotors();
            try { closeShooterLog(); }
            catch (RuntimeException e) { android.util.Log.e("FTC25879", "STOP: CSV close", e); }
            try { restoreDriveZeroBehavior(); }
            catch (RuntimeException e) { android.util.Log.e("FTC25879", "STOP: drive mode restore", e); }
            try { if (gate != null) gate.setPosition(GATE_CLOSED); }
            catch (RuntimeException e) { android.util.Log.e("FTC25879", "STOP: gate close", e); }
            // FTC SDK automatically closes VisionPortal at OpMode end.
            // No explicit close/stopStreaming here: avoid overlapping teardown
            // callbacks (including unregisterListener on an invalid manager).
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
        commandGatePosition(GATE_CLOSED);
        stick.setPosition(STICK_CLOSED);
        loadShooterSettings();
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);
        telemetry.setMsTransmissionInterval(200);
    }

    // The two flower servos are optional so missing new config cannot prevent
    // manual TeleOp. Both are required for synchronized movement.
    private void initializeFlowerServos() {
        try { flower1 = hardwareMap.get(Servo.class, "flower1"); }
        catch (RuntimeException e) { flower1 = null; }
        try { flower2 = hardwareMap.get(Servo.class, "flower2"); }
        catch (RuntimeException e) { flower2 = null; }
        if (flower1 != null && flower1 == flower2) {
            flower1 = flower2 = null;
            flowerStatus = "CHECK TWO DISTINCT SERVOS";
            return;
        }
        holdBothFlowersUp();
    }

    // Hold a positional target using continuous PWM and the servo's internal
    // feedback. Refresh periodically, but never increase the target repeatedly.
    private boolean commandFlowerHold(Servo servo, double position, String name) {
        if (servo == null) return false;
        try {
            servo.setPosition(Range.clip(position, 0.0, 1.0));
            if (servo instanceof PwmControl) {
                PwmControl pwm = (PwmControl) servo;
                if (!pwm.isPwmEnabled()) pwm.setPwmEnable();
            }
            return true;
        } catch (RuntimeException e) {
            android.util.Log.e("FTC25879", name + " servo hold failed", e);
            return false;
        }
    }

    private double flower2PhysicalPosition(double logicalPosition) {
        return FLOWER2_REVERSED ? 1.0 - logicalPosition : logicalPosition;
    }

    private void holdBothFlowersUp() {
        flowersDown = false;
        lastFlowerMoveNs = System.nanoTime();
        applyFlowerHold(lastFlowerMoveNs);
    }

    private void applyFlowerHold(long now) {
        lastFlowerHoldNs = now;
        boolean rightOk = commandFlowerHold(flower1,
                flowersDown ? FLOWER1_DOWN_POSITION : FLOWER1_STANDING_POSITION, "flower1");
        boolean leftOk = commandFlowerHold(flower2, flower2PhysicalPosition(
                flowersDown ? FLOWER2_DOWN_POSITION : FLOWER2_STANDING_POSITION), "flower2");
        flowerServosReady = rightOk && leftOk;
        if (!flowerServosReady && flowersDown) {
            // If synchronized lowering fails, request UP on both independently.
            flowersDown = false;
            lastFlowerMoveNs = System.nanoTime();
            commandFlowerHold(flower1, FLOWER1_STANDING_POSITION, "flower1");
            commandFlowerHold(flower2, flower2PhysicalPosition(FLOWER2_STANDING_POSITION), "flower2");
        }
        flowerStatus = flowerServosReady ? (flowersDown ? "BOTH DOWN - HOLDING" : "BOTH UP - HOLDING")
                : "CHECK FLOWERS - UP REQUESTED";
    }

    private void maintainFlowerHold(long now) {
        if (now - lastFlowerHoldNs >= FLOWER_HOLD_REFRESH_NS) applyFlowerHold(now);
    }

    private void toggleBothFlowers() {
        // Do not lower a single flower if one servo is missing or failed.
        if (!flowerServosReady) return;
        flowersDown = !flowersDown;
        lastFlowerMoveNs = System.nanoTime();
        applyFlowerHold(lastFlowerMoveNs);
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

    // INIT: gate closed; shooter, drive and intake remain off.
    private void runInitSetup() {
        long nextDisplayNs = 0;
        gatePushing = false;
        commandGatePosition(GATE_CLOSED);
        while (!isStarted() && !isStopRequested()) {
            long now = System.nanoTime();
            // Live voltage is measured even with shooter OFF in INIT.
            updateShooterVoltage(now);
            // Refresh INIT immediately when the setting changes.
            if (updateShooterTuningInInit()) nextDisplayNs = 0;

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
            maybeInitializeVisionInInit();


            readImu(now);
            maintainFlowerHold(now);
            boolean flowerSettled = lastFlowerMoveNs == 0
                    || now - lastFlowerMoveNs >= AIM_SETTLE_NS;
            updateVision(now, flowerSettled &&
                    (!imuValid || Math.abs(imuRate) <= AIM_STATIONARY_RATE_DEG_S));
            updateCalibrationInInit(now);
            updateInitCameraIndicator(now);

            // Camera processing continues while flowers remain held UP.
            // The display updates slowly and only shows stable instructions.
            if (now >= nextDisplayNs) {
                nextDisplayNs = now + INIT_DISPLAY_PERIOD_NS;
                telemetry.clearAll();
                telemetry.addLine(color("<b>25879 | BEFORE START</b> " + CAL_BUILD, "#55BBFF"));
                telemetry.addLine(String.format(Locale.US,
                        "GATE FIXED %.3f / %.3f | Y shoots after START", GATE_CLOSED, GATE_DEFAULT_OPEN));
                telemetry.addLine(String.format(Locale.US,
                        "X: shooter OFF only | intake + reverse %.0f RPM", INTAKE_REVERSE_SHOOTER_RPM));
                telemetry.addLine("CAL MATH SELF-TEST: " + calMathSelfTest + " (not calibration)");
                telemetry.addLine(color(String.format(Locale.US,
                        "<b>RECOVERY %d/5</b> | X slower / B faster", recoveryStrength), "#51DF99"));
                telemetry.addLine(color("<b>SHOOTER: " + shooterStorageStatus + "</b>",
                        shooterModelSaved ? "#51DF99" : "#FFD166"));
                if (modelVerified) telemetry.addLine(String.format(Locale.US,
                        "Hold %.3f V @ 2550 | tau %.3f s | Kv %.5f",
                        holdingVoltage, modelTau, modelKv));
                else telemetry.addLine("Hold voltage is an estimate, not a verified model.");
                boolean batteryFresh = validShooterVoltage(shooterBatteryV)
                        && lastValidVoltageNs != 0
                        && System.nanoTime() - lastValidVoltageNs <= VOLTAGE_MAX_AGE_NS;
                telemetry.addLine(batteryFresh ? String.format(Locale.US,
                        "BAT %.2f V | Hold power %.1f%% (auto-compensated)",
                        shooterBatteryV, 100.0 * Range.clip(holdingVoltage / shooterBatteryV, 0.0, 1.0))
                        : "BATTERY SENSOR: WAITING / INVALID");
                telemetry.addLine(color(recoveredModelArmed
                                ? "LOG MODEL VERIFY ARMED: EMPTY / STILL! START, then A"
                                : shooterCalArmed ? "MODEL CAL ARMED: EMPTY / STILL! START, then A"
                                  : shooterModelSaved ? "SHOOTER: START, then A to use saved model (LB optional)"
                                    : "SHOOTER: LB arms empty-wheel calibration",
                        (shooterCalArmed || recoveredModelArmed) ? "#FFD166" : "#55BBFF"));
                telemetry.addLine("LB = full calibration | RB = verify latest log model");
                if (recoveredModelArmed) telemetry.addLine(String.format(Locale.US,
                        "LOG TRIAL ONLY: %.3f V / tau %.3f s. Same hardware only.",
                        RECOVERED_HOLD_VOLTS, RECOVERED_TAU_S));
                telemetry.addLine("SHOOTER MODEL: " + modelStatus);
                telemetry.addLine(color("<b>CAMERA / APRILTAG CALIBRATION (optional)</b>", "#55BBFF"));
                telemetry.addLine("1. D-pad LEFT = RED | RIGHT = BLUE (starts camera)");
                telemetry.addLine("Shooter-only test: arm LB/RB, do not choose alliance.");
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
                    telemetry.addLine(color("<b>CAMERA CALIBRATING... WAIT</b>", "#FFD166"));
                } else if (calibrationSucceeded) {
                    telemetry.addLine(color("<b>CAMERA REFERENCE SET FOR THIS RUN ONLY</b>", "#51DF99"));
                    telemetry.addLine("35 in reference set. Ready to START.");
                } else {
                    telemetry.addLine(color("Camera: " + (initCameraReady ? "READY"
                                    : visionPortal == null ? cameraStatus : "WAIT FOR HIVE"),
                            initCameraReady ? "#51DF99" : "#FFD166"));
                    telemetry.addLine("CAMERA ONLY: " + calibrationStatus);
                }
                telemetry.addLine(color("<b>FLOWERS: UP / HOLD IN INIT</b>", "#55BBFF"));
                telemetry.addLine(color(flowerStatus, flowerServosReady ? "#51DF99" : "#FF5964"));
                telemetry.addLine("After START: B toggles BOTH | LB+B: stick (either pad)");
                telemetry.update();
            }
            sleep(40);
        }
        gatePushing = false;
        commandGatePosition(GATE_CLOSED);
        // Do not fire from a Y button held during INIT. Allow the
        // gate to close fully before its first match pulse.
        gateYWasHeld = gateRequested();
        gateClosedCommandNs = System.nanoTime();
        // Both flowers return to their raised hold positions after START.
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
        if (isStarted() && !isStopRequested()) saveShooterKP();
    }

    // X/B in INIT changes recovery strength one level per press. LB arms calibration.
    private boolean updateShooterTuningInInit() {
        boolean decrease = gamepad1.x || gamepad2.x;
        boolean increase = gamepad1.b || gamepad2.b;
        boolean cal = gamepad1.left_bumper || gamepad2.left_bumper;
        boolean recovered = gamepad1.right_bumper || gamepad2.right_bumper;
        boolean calPressed = cal && !calButtonLatched;
        boolean recoveredPressed = recovered && !recoveredModelButtonLatched;
        calButtonLatched = cal;
        recoveredModelButtonLatched = recovered;
        boolean changed = false;
        if (!decrease && !increase) {
            kpTuneLatched = false;
        } else if (!kpTuneLatched) {
            kpTuneLatched = true;
            if (increase != decrease) {
                recoveryStrength = Math.max(1, Math.min(5, recoveryStrength + (increase ? 1 : -1)));
                changed = true;
            }
        }
        if (calPressed && !recovered) {
            shooterCalArmed = !shooterCalArmed;
            recoveredModelArmed = false;
            changed = true;
        } else if (recoveredPressed && !cal) {
            recoveredModelArmed = !recoveredModelArmed;
            shooterCalArmed = false;
            changed = true;
        }
        return changed;
    }

    private void loadShooterSettings() {
        try {
            // Keep the existing preference key, so previously saved models still load.
            shooterPreferences = hardwareMap.appContext.getSharedPreferences("helix_shooter_predictive_v2", 0);
            int level = shooterPreferences.getInt("strength", STRENGTH_DEFAULT);
            recoveryStrength = Math.max(1, Math.min(5, level));
            if (!shooterPreferences.getBoolean("verified", false)) {
                shooterStorageStatus = "NO SAVED MODEL - RUN EMPTY CALIBRATION";
                shooterCalStatus = shooterStorageStatus;
                modelStatus = "NOT VERIFIED";
                return;
            }
            double v = shooterPreferences.getFloat("hold2550", -1f);
            double kv = shooterPreferences.getFloat("modelKv", -1f);
            double tau = shooterPreferences.getFloat("modelTau", -1f);
            VoltageAudit loadAudit = new VoltageAudit();
            loadAudit.enabled = true;
            boolean invalidVoltage = !loadAudit.number("LOAD_HOLD_FINITE", v)
                    || loadAudit.below("LOAD_HOLD_MIN", v, CAL_MIN_V)
                    || loadAudit.above("LOAD_HOLD_MAX", v, CAL_MAX_V);
            savedLoadVoltageAudit = loadAudit.contents();
            if (invalidVoltage || !validModel(kv, tau)) {
                shooterStorageStatus = "SAVED VALUES INVALID - RECALIBRATE";
                shooterCalStatus = shooterStorageStatus;
                modelStatus = "NOT VERIFIED";
                return;
            }
            holdingVoltage = v;
            modelKv = kv;
            modelTau = tau;
            shooterModelSaved = modelVerified = true;
            shooterStorageStatus = "SAVED MODEL LOADED";
            shooterCalStatus = "SHOOTER MODEL VERIFIED & LOADED - A TO SHOOT";
            modelStatus = "SAVED MODEL READY";
        } catch (RuntimeException e) {
            // Do not discard the preference handle: a new calibration may repair
            // corrupt values. If opening the store itself failed it remains null.
            shooterStorageStatus = "MODEL READ ERROR - " + e.getClass().getSimpleName();
            shooterCalStatus = shooterStorageStatus;
            modelStatus = "NOT VERIFIED";
        }
    }

    private boolean saveVerifiedShooterModel() {
        shooterModelSaved = false;
        if (shooterPreferences == null) {
            shooterStorageStatus = "NOT SAVED - SETTINGS UNAVAILABLE";
            return false;
        }
        try {
            float v = (float) holdingVoltage, kv = (float) modelKv, tau = (float) modelTau;
            // Verify the exact values that the next OpMode will read.
            if (!voltageAudit.number("SAVE_FLOAT_HOLD_FINITE", v)
                    || voltageAudit.below("SAVE_FLOAT_HOLD_MIN", v, CAL_MIN_V)
                    || voltageAudit.above("SAVE_FLOAT_HOLD_MAX", v, CAL_MAX_V)
                    || !validModel(kv, tau)) {
                shooterStorageStatus = "NOT SAVED - MODEL OUT OF RANGE";
                return false;
            }
            boolean committed = shooterPreferences.edit()
                    .putFloat("hold2550", v)
                    .putFloat("modelKv", kv)
                    .putFloat("modelTau", tau)
                    .putInt("strength", recoveryStrength)
                    .putBoolean("verified", true).commit();
            if (!committed) {
                shooterStorageStatus = "NOT SAVED - STORAGE COMMIT FAILED";
                return false;
            }
            // A synchronous commit plus exact read-back checks the stored record.
            // A new INIT showing SAVED MODEL LOADED is the restart confirmation.
            boolean readBack = shooterPreferences.getBoolean("verified", false)
                    && Float.compare(shooterPreferences.getFloat("hold2550", -1f), v) == 0
                    && Float.compare(shooterPreferences.getFloat("modelKv", -1f), kv) == 0
                    && Float.compare(shooterPreferences.getFloat("modelTau", -1f), tau) == 0
                    && shooterPreferences.getInt("strength", -1) == recoveryStrength;
            shooterModelSaved = readBack;
            shooterStorageStatus = readBack ? "MODEL VERIFIED & SAVED"
                    : "NOT CONFIRMED - READ-BACK FAILED";
            return readBack;
        } catch (RuntimeException e) {
            shooterStorageStatus = "NOT SAVED - " + e.getClass().getSimpleName();
            return false;
        }
    }

    private void saveShooterKP() {
        if (shooterPreferences != null) {
            try {
                shooterPreferences.edit().putInt("strength", recoveryStrength).apply();
            } catch (RuntimeException ignored) { }
        }
    }

    private double gateOpenPosition() { return GATE_DEFAULT_OPEN; }

    private void commandGatePosition(double position) {
        if (Double.isNaN(gateCommandPosition) || Math.abs(position - gateCommandPosition) > 0.000001) {
            gate.setPosition(position);
            gateCommandPosition = position;
        }
    }

    private void updateButtons() {
        boolean a = (gamepad1.a && !lastA1) || (gamepad2.a && !lastA2);
        calibrationBlockedThisLoop = shooterCalActive;
        // Latch an X held during shooting, even when A turns shooting OFF
        // in this same iteration. Require release before starting intake.
        if (shooterOn && (gamepad1.x || gamepad2.x)) intakeRequireRelease = true;
        if (a) {
            if (shooterCalActive) {
                finishShooterCalibration(false, "CAL CANCELLED");
            } else if (!intakeReverseActive && !intakeReverseStopping
                    && (shooterOn || !(gamepad1.x || gamepad2.x))) {
                shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                shooterOn = !shooterOn;
                resetShooterControl();
                if (shooterOn && (shooterCalArmed || recoveredModelArmed)) startShooterCalibration();
            }
        }
        lastA1 = gamepad1.a;
        lastA2 = gamepad2.a;

        // Same keys on BOTH gamepads. A B edge selects exactly one function.
        // Hold LB before pressing B for the stick, otherwise B toggles both flowers.
        // The ORs mean two simultaneous identical presses toggle only once.
        boolean b1 = gamepad1.b && !lastB1;
        boolean b2 = gamepad2.b && !lastB2;
        boolean flowerPressed = (b1 && !gamepad1.left_bumper) || (b2 && !gamepad2.left_bumper);
        boolean stickPressed = (b1 && gamepad1.left_bumper) || (b2 && gamepad2.left_bumper);
        if (!shooterCalActive && !calibrationBlockedThisLoop) {
            if (flowerPressed) toggleBothFlowers();
            if (stickPressed) {
                stickOpen = !stickOpen;
                stick.setPosition(stickOpen ? STICK_OPEN : STICK_CLOSED);
            }
        }
        lastB1 = gamepad1.b;
        lastB2 = gamepad2.b;

        // Reverse intake disabled on BOTH pads. D-pad LEFT still selects RED in INIT.
        // updateIntakeCommand(gamepad1.x || gamepad2.x,
        //         gamepad1.dpad_left || gamepad2.dpad_left);
        updateIntakeCommand(gamepad1.x || gamepad2.x, false);

        boolean up = gamepad1.dpad_up || gamepad2.dpad_up;
        boolean down = gamepad1.dpad_down || gamepad2.dpad_down;
        boolean upPressed = (gamepad1.dpad_up && !lastUp1)
                || (gamepad2.dpad_up && !lastUp2);
        boolean downPressed = (gamepad1.dpad_down && !lastDown1)
                || (gamepad2.dpad_down && !lastDown2);
        // RB+D-pad is now unused in match play (no gate adjustment).
        boolean rbHeld = gamepad1.right_bumper || gamepad2.right_bumper;
        boolean strengthTrim = gamepad1.left_bumper || gamepad2.left_bumper;
        if (!rbHeld && !shooterCalActive && (upPressed != downPressed) && !(up && down)) {
            if (strengthTrim) {
                recoveryStrength = Math.max(1, Math.min(5, recoveryStrength + (upPressed ? 1 : -1)));
                resetReadiness();
                shotTracking = false;
                shotStatus = "STRENGTH CHANGED - NEXT SHOT";
                saveShooterKP();
            } else {
                targetRPM = Range.clip(targetRPM + (upPressed ? RPM_STEP : -RPM_STEP), MIN_TARGET_RPM, MAX_TARGET_RPM);
                interferenceSinceSample = true;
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
        // Lock out intake throughout forward spin-up, shooting and recovery.
        if (shooterOn) {
            intakeMode = IntakeMode.OFF;
            intakeReversalPending = false;
            intakeRequireRelease = true;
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
        // Gate is independently timed; RPM readiness must not interrupt it.
        rpmInRange = false;
        rpmReady = false;
        driverReadiness.reset();
        stableTimer.reset();
    }

    private void resetShooterControl() {
        jamClear.reset();
        resetReadiness();
        filterInitialized = false;
        speedObserver.reset();
        modelHealth.pause(); // keep the fault latch until a successful recalibration
        priorEncoderSampleNs = 0;
        timingSlow = false;
        overCurrentSinceNs = 0;
        currentLimited = false;
        currentDutyCap = 1.0;
        lastLimitSampleNs = 0;
        rpmHistoryHead = rpmHistorySize = 0;
        averageRPM = filteredRPM = Double.NaN;
        overspeedCoasting = false;
        shooterFault = false;
        shooterFaultReason = "";
        controlTimer.reset();
        spinupTimer.reset();
        requestedShooterV = 0;
        shooterPower = 0;
        liveQuietSinceNs = 0;
        interferenceSinceSample = true;
        liveEvidence.reset("SHOOTER TOGGLED");
        shotAssist.reset(gateOpenCommandNs, "SHOOTER TOGGLED");
        shooter.setPower(0); // normal ramp starts on first control update
    }

    private boolean gateRequested() {
        return gamepad1.y || gamepad2.y;
    }

    private boolean shooterInterference() {
        // Use the CURRENT Y press and actual gate command/reset interval so even
        // a short press or dry fire invalidates the voltage-learning window.
        return jamClear.active || shakeInterfering(System.nanoTime()) || gateRequested() || gatePushing
                || (gateOpenCommandNs != 0 && gateResetting(System.nanoTime()))
                || ((!shooterOn || shooterCalActive) && (gamepad1.x || gamepad2.x))
                // || gamepad1.dpad_left || gamepad2.dpad_left // Reverse intake disabled.
                || intakeMode != IntakeMode.OFF
                || gamepad1.b || gamepad2.b
                || gamepad1.dpad_right || gamepad2.dpad_right
                || Math.abs(gamepad1.left_stick_y) > DRIVE_DEADBAND
                || Math.abs(gamepad2.left_stick_y) > DRIVE_DEADBAND
                || Math.abs(gamepad1.left_stick_x) > DRIVE_DEADBAND
                || Math.abs(gamepad2.left_stick_x) > DRIVE_DEADBAND
                || Math.abs(gamepad1.right_stick_x) > DRIVE_DEADBAND
                || Math.abs(gamepad2.right_stick_x) > DRIVE_DEADBAND;
    }

    private boolean calibrationInterference() {
        return shooterInterference() || targetRPM != DEFAULT_TARGET_RPM;
    }

    private void startShooterCalibration() {
        boolean useRecovered = recoveredModelArmed;
        shooterCalArmed = recoveredModelArmed = false;
        lastHoldCheck = new HoldVoltageResult(Double.NaN, Double.NaN, Double.NaN, Double.NaN);
        lastHoldBatteryReadId = lastHoldCheckNs = 0;
        if (!"PASS".equals(calMathSelfTest)) {
            finishShooterCalibration(false, "CAL FAILED: MATH SELF TEST");
            return;
        }
        if (calibrationInterference()) {
            finishShooterCalibration(false, "CAL CANCELLED: EMPTY / STILL / 2550 RPM");
            return;
        }
        shooterCalActive = true;
        calibrationBlockedThisLoop = true;
        modelTrial = true;
        trialKv = modelKv;
        trialTau = modelTau;
        modelTrace.clear();
        modelFitRmse = Double.NaN;
        lastFitKv = lastFitTau = lastFitRmseLimit = lastFitBestTau = Double.NaN;
        lastFitDeltaRPM = lastFitDynamicRmseLimit = lastFitRelativeError = Double.NaN;
        lastFitLowRPM = lastFitHighRPM = Double.NaN;
        lastFitSamples = 0;
        lastFitStatus = "NOT ATTEMPTED";
        modelStatus = "STEP 1/4: FIND HOLD VOLTAGE";
        // Trial voltage is separate from the last saved voltage.
        calVoltage = voltageAudit.clip("INITIAL_HOLD", holdingVoltage, CAL_MIN_V, CAL_MAX_V);
        calMeasuredRPM = Double.NaN;
        calAdjustments = 0;
        calModelRetries = 0;
        calVerifyRestarts = calVerifyCorrections = 0;
        calVerifySettleNs = CAL_SETTLE_NS;
        calVerifyInitialHoldV = calVerifyPreviousHoldV = Double.NaN;
        calRetryReason = "NONE";
        calEndPhase = "NONE";
        calEndNs = 0;
        calPreviousFixedRPM = calPreviousFixedV = Double.NaN;
        calCorrectionError = calCorrectionSlope = calCorrectionV = Double.NaN;
        calLastBlockMin = calLastBlockMax = Double.NaN;
        lastFitTraceSpanS = lastFitTraceMaxGapS = lastFitTraceMinV = lastFitTraceMaxV = Double.NaN;
        lastFitBadSample = -1;
        lastFitComputeMs = Double.NaN;
        lowVoltage = lowRPM = highRPM = Double.NaN;
        lastFitArithmetic = "NOT ATTEMPTED";
        calEvidence.clearDiagnostics();
        calLowBatterySinceNs = 0;
        calStartNs = System.nanoTime();
        beginCalPhase(CalPhase.FIXED, calStartNs, "FIXED_WARMUP");
        liveEvidence.reset("MANUAL CALIBRATION");
        liveQuietSinceNs = 0;
        shooterCalStatus = "CAL: FIXED VOLTAGE - KEEP EMPTY / STILL";
        calFitSource = "LIVE_STEP";
        if (useRecovered) startRecoveredModelVerification();
    }

    // Reuse a previously measured, independently replayed trial. Same fit gates
    // as live calibration; enter the existing zero-power COAST + VERIFY state
    // machine. Only successful physical verification may call the save method.
    private void startRecoveredModelVerification() {
        calFitSource = "LOG_1796323153983";
        trialKv = lastFitKv = RECOVERED_KV;
        trialTau = lastFitTau = lastFitBestTau = RECOVERED_TAU_S;
        modelFitRmse = RECOVERED_RMSE_REV;
        lastFitLowRPM = RECOVERED_LOW_RPM;
        lastFitHighRPM = RECOVERED_HIGH_RPM;
        lastFitSamples = RECOVERED_SAMPLE_COUNT;
        String failure = checkTrialModelFit();
        if (failure == null) failure = applyTrialHold(RECOVERED_HIGH_VOLTS);
        if (failure != null) {
            lastFitStatus = failure;
            finishShooterCalibration(false, "LOG MODEL INVALID: " + lastFitStatus);
            return;
        }
        lastFitStatus = "FIT ACCEPTED - VERIFY REQUIRED";
        beginCalPhase(CalPhase.COAST, System.nanoTime(), "LOG_CANDIDATE_COAST");
        modelStatus = "LOG MODEL: VERIFY ONLY - STEP 4/4";
        shooterCalStatus = "CAL: EMPTY WHEEL - VERIFY RESTART";
    }

    private void beginCalPhase(CalPhase phase, long now, String event) {
        calPhase = phase;
        calPhaseStartNs = now;
        calStoppedSinceNs = 0;
        calLowBatterySinceNs = 0;
        calEvidence.reset(event);
        calEvent = event;
    }

    private void finishShooterCalibration(boolean success, String status) {
        // Defense in depth: saving requires BOTH identified dynamics and live
        // independent final evidence, after the actual zero-power restart.
        if (success && (calPhase != CalPhase.VERIFY || !modelTrial || calVerifyRestarts != 1
                || !"FIT ACCEPTED - VERIFY REQUIRED".equals(lastFitStatus)
                || !calEvidence.withinTarget(DEFAULT_TARGET_RPM, CAL_TOL_RPM))) {
            success = false;
            status = "CAL FAILED: FINAL VERIFICATION GUARD";
        }
        calEndPhase = calPhase.toString();
        calEndNs = System.nanoTime();
        calibrationBlockedThisLoop = true;
        shooterCalActive = false;
        modelTrial = false;
        calPhase = CalPhase.IDLE;
        shooterOn = false;
        shooterPower = requestedShooterV = 0;
        shooter.setPower(0);
        speedObserver.reset();
        resetReadiness();
        shooterCalStatus = status;
        calEvent = success ? "VERIFIED" : status;
        liveEvidence.reset("MODEL CAL ENDED");
        liveQuietSinceNs = 0;
        if (!success) {
            if (lastFitStatus.equals("FIT ACCEPTED - VERIFY REQUIRED"))
                lastFitStatus = "FIT ACCEPTED - VERIFICATION NOT COMPLETED";
            modelStatus = modelVerified ? "PREVIOUS MODEL KEPT" : "NOT VERIFIED - TRY LB AGAIN";
            return;
        }
        holdingVoltage = calVoltage;
        modelKv = trialKv;
        modelTau = trialTau;
        modelVerified = true;
        modelHealth.clear(); // only a successfully verified new model clears the latch
        liveTrimV = 0;
        liveTrimSteps = 0;
        liveWindowAppliedV = liveWindowTrend = liveEstimatedTargetV = liveCorrectionV = Double.NaN;
        liveFirstBlockRPM = liveResidual1 = liveResidual2 = liveDecayFactor = liveEstimateSpan = Double.NaN;
        liveTrimTarget = DEFAULT_TARGET_RPM;
        liveLastAdjustmentNs = 0;
        boolean saved = saveVerifiedShooterModel();
        lastFitStatus = saved ? "FIT VERIFIED & SAVED" : "FIT VERIFIED - NOT SAVED";
        resetShotScores();
        modelStatus = saved ? "MODEL VERIFIED & SAVED"
                : "MODEL VERIFIED THIS RUN ONLY";
        shooterCalStatus = saved ? "SHOOTER MODEL VERIFIED & SAVED - A TO SHOOT"
                : "SHOOTER VERIFIED THIS RUN ONLY - " + shooterStorageStatus;
        calEvent = saved ? "MODEL_VERIFIED_SAVED" : "MODEL_VERIFIED_NOT_PERSISTED";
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

    // Model-based calculation shared by verification and match.
    private double normalShooterVoltage(double referenceV) {
        // First-order plant: w'=(w_ss(V)-w)/tau. Pole placement selects
        // a desired response time automatically, rather than tuning P/I/D.
        // The one-sample prediction accounts for the motor command pipeline.
        double tau = modelTrial ? trialTau : modelTau;
        double kv = modelTrial ? trialKv : modelKv;
        double rpm = filterInitialized && finite(filteredRPM) ? filteredRPM : actualRPM;
        if (!finite(rpm)) return 0;
        double response = Math.max(MODEL_MIN_RESPONSE_S, tau * RESPONSE_RATIOS[recoveryStrength - 1]);
        double a = Math.exp(-MODEL_CONTROL_HORIZON_S / tau);
        double desired = Math.exp(-MODEL_CONTROL_HORIZON_S / response);
        modelGainV = Math.max(0, Math.min(MODEL_MAX_GAIN_V_PER_RPM,
                kv * (a - desired) / Math.max(1e-6, 1 - a)));
        // Before automatic identification is verified, do not trust a guessed
        // dynamics model in the controller. Safe standard P+FF is the fallback.
        boolean advanced = modelVerified || (modelTrial && calPhase == CalPhase.VERIFY);
        if (!advanced || !speedObserver.valid || (!modelTrial && modelHealth.latched)) {
            // When the model is untrusted, use measured speed (not the model estimate).
            rpm = finite(fastMeasuredRPM) ? fastMeasuredRPM : actualRPM;
            predictedRPM = rpm;
            modelGainV = FALLBACK_KP_V_PER_RPM;
        } else {
            double lastV = shooterPower * shooterBatteryV;
            double steady = steadyRPM(lastV, modelTrial ? calVoltage : effectiveHoldingVoltage(), kv);
            predictedRPM = speedPrediction(rpm, steady, tau, MODEL_PREDICT_DELAY_S);
        }
        // Longer or irregular sample/command timing reduces feedback gain, not
        // the holding voltage. Never pretend software timing is actual motor delay.
        if (timingSlow || (!modelTrial && modelHealth.warning()))
            modelGainV *= HEALTH_GAIN_SCALE;
        shooterKP = modelGainV / REFERENCE_VOLTAGE;
        return referenceV + modelGainV * (targetRPM - predictedRPM);
    }

    // This reusable evidence collector is intentionally independent of the
    // motor controller. A completed sample is three non-overlapping 1s count
    // intervals with independently checked RPM/current/battery stability.
    private static final class StableRpmEvidence {
        private long blockStartNs, lastNs;
        private int blockStartPosition, blocks;
        private double blockSum, blockMin, blockMax;
        private double rpmMin, rpmMax, batteryMin, batteryMax, currentMin, currentMax;
        private double lastBlockRPM = Double.NaN, meanRPM = Double.NaN;
        private String status = "WAITING";
        private int rejectCount, bestBlocks, lastRejectedBlocks;
        private String lastReject = "NONE";

        void clearDiagnostics() {
            rejectCount = bestBlocks = lastRejectedBlocks = 0;
            lastReject = "NONE";
        }

        void reset(String reason) {
            if (reason.startsWith("REJECT ") || reason.startsWith("WAIT ")) {
                if (rejectCount < Integer.MAX_VALUE) rejectCount++;
                lastReject = reason;
                lastRejectedBlocks = blocks;
            }
            blockStartNs = lastNs = 0;
            blocks = 0;
            blockSum = 0.0;
            blockMin = rpmMin = batteryMin = currentMin = Double.POSITIVE_INFINITY;
            blockMax = rpmMax = batteryMax = currentMax = Double.NEGATIVE_INFINITY;
            lastBlockRPM = meanRPM = Double.NaN;
            status = reason;
        }

        private final double minBattery;
        private final VoltageAudit voltageAudit;
        private final String voltageLabel;
        StableRpmEvidence(double minBattery, VoltageAudit voltageAudit, String voltageLabel) {
            this.minBattery = minBattery; this.voltageAudit = voltageAudit;
            this.voltageLabel = voltageLabel; reset("WAITING");
        }

        boolean add(long ns, int pos, double avg, double fast, double battery, double amps) {
            // Keep the exact cause visible instead of grouping unrelated failures.
            if (!finite(avg) || !finite(fast) || !voltageAudit.number(voltageLabel + "_BATTERY_FINITE", battery) || !finite(amps)) {
                reset("REJECT INVALID MEASUREMENT");
                return false;
            }
            if (voltageAudit.below(voltageLabel + "_BATTERY_MIN", battery, minBattery)) {
                reset("REJECT LOW BATTERY");
                return false;
            }
            if (amps < 0 || amps > EVIDENCE_MAX_CURRENT_A) {
                reset("REJECT CURRENT");
                return false;
            }
            if (Math.abs(avg - fast) > EVIDENCE_FAST_DIFF_RPM) {
                reset("REJECT FAST VS AVG RPM");
                return false;
            }
            if (lastNs != 0 && (ns <= lastNs || ns - lastNs > EVIDENCE_MAX_GAP_NS)) {
                reset("REJECT SAMPLE GAP");
                return false;
            }
            lastNs = ns;
            if (avg < rpmMin) rpmMin = avg;
            if (avg > rpmMax) rpmMax = avg;
            if (battery < batteryMin) batteryMin = battery;
            if (battery > batteryMax) batteryMax = battery;
            if (amps < currentMin) currentMin = amps;
            if (amps > currentMax) currentMax = amps;
            if (rpmMax - rpmMin > EVIDENCE_MAX_RPM_RANGE) {
                reset("REJECT RPM RANGE");
                return false;
            }
            // Capture the actual extrema BEFORE a rejection clears the window.
            if (voltageAudit.enabled) {
                voltageAudit.record(voltageLabel + "_WINDOW_MIN", batteryMin, "value", batteryMin, true);
                voltageAudit.record(voltageLabel + "_WINDOW_MAX", batteryMax, "value", batteryMax, true);
            }
            if (voltageAudit.above(voltageLabel + "_BATTERY_SPAN",
                    batteryMax - batteryMin, EVIDENCE_MAX_BATTERY_RANGE_V)) {
                reset("REJECT BATTERY RANGE");
                return false;
            }
            if (currentMax - currentMin > EVIDENCE_MAX_CURRENT_RANGE_A) {
                reset("REJECT CURRENT RANGE");
                return false;
            }
            if (blockStartNs == 0) {
                blockStartNs = ns;
                blockStartPosition = pos;
                status = "COLLECTING";
                return false;
            }
            long duration = ns - blockStartNs;
            if (duration < EVIDENCE_BLOCK_NS) return false;
            lastBlockRPM = Math.abs((double) (pos - blockStartPosition)) * 60.0e9
                    / (TICKS_PER_MOTOR_REV * duration);
            if (!finite(lastBlockRPM)) {
                reset("REJECT COUNT RPM INVALID");
                return false;
            }
            if (Math.abs(lastBlockRPM - avg) > EVIDENCE_BLOCK_DIFF_RPM) {
                reset("REJECT BLOCK TRANSIENT");
                return false;
            }
            if (lastBlockRPM < blockMin) blockMin = lastBlockRPM;
            if (lastBlockRPM > blockMax) blockMax = lastBlockRPM;
            if (blockMax - blockMin > CAL_STABILITY_RPM) {
                reset("REJECT BLOCK DRIFT");
                return false;
            }
            blocks++;
            if (blocks > bestBlocks) bestBlocks = blocks;
            blockSum += lastBlockRPM;
            meanRPM = blockSum / blocks;
            if (!finite(meanRPM) || !finite(blockMin) || !finite(blockMax)) {
                reset("REJECT BLOCK ARITHMETIC INVALID");
                return false;
            }
            blockStartNs = ns;
            blockStartPosition = pos;
            status = blocks >= EVIDENCE_BLOCKS ? "ACCEPTED" : "COLLECTING";
            return blocks >= EVIDENCE_BLOCKS;
        }

        boolean withinTarget(double target, double tolerance) {
            return blocks == EVIDENCE_BLOCKS
                    && finite(meanRPM) && finite(blockMin) && finite(blockMax)
                    && blockMin >= target - tolerance && blockMax <= target + tolerance;
        }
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

    private void failShooter(String reason) {
        if (shooterCalActive) finishShooterCalibration(false, "CAL FAILED: " + reason);
        shooterFault = true;
        shooterFaultReason = reason;
        if (jamClear.active) jamClear.abort("BOOST ABORTED - " + reason);
        shooterPower = requestedShooterV = 0;
        shooter.setPower(0);
        resetReadiness();
    }

    // Retry only the measurement, never the verdict. No use of stale samples,
    // no guessed parameters, no more than two retries and the same total timeout.
    private void retryModelCapture(long now, String reason) {
        lastFitStatus = reason;
        calRetryReason = reason;
        if (calPhase == CalPhase.MODEL_HIGH) {
            lastFitSamples = modelTrace.size();
            if (lastFitSamples > 0)
                lastFitTraceSpanS = modelTrace.get(lastFitSamples - 1).t;
        }
        if (calModelRetries >= CAL_MAX_MODEL_RETRIES) {
            finishShooterCalibration(false, "MODEL FAILED AFTER RETRIES: " + reason);
            return;
        }
        calModelRetries++;
        modelTrace.clear();
        // Re-acquire the near-target plateau before taking a new lower plateau.
        beginCalPhase(CalPhase.FIXED, now, "MODEL_RETRY");
        modelStatus = "STEP 1/4: RETRY " + calModelRetries + "/" + CAL_MAX_MODEL_RETRIES;
        shooterCalStatus = "CAL: RECAPTURE - " + reason;
    }

    // Fixed-voltage slope is learned only from distinct, stable plateaus;
    // otherwise use the verified slope or a conservative initial estimate.
    private double fixedVoltageSlope(double rpm, double volts) {
        double slope = modelVerified && finite(modelKv) && modelKv >= 0.0007 && modelKv <= 0.008
                ? 0.8 * modelKv : CAL_VOLTS_PER_RPM;
        if (finite(calPreviousFixedRPM) && finite(calPreviousFixedV)) {
            double deltaRPM = rpm - calPreviousFixedRPM;
            double deltaV = volts - calPreviousFixedV;
            if (Math.abs(deltaRPM) >= 25.0 && Math.abs(deltaV) >= 0.03) {
                double measuredSlope = deltaV / deltaRPM;
                if (finite(measuredSlope) && measuredSlope >= 0.0007 && measuredSlope <= 0.008)
                    slope = 0.8 * measuredSlope;
            }
        }
        calPreviousFixedRPM = rpm;
        calPreviousFixedV = volts;
        return Range.clip(slope, 0.0010, 0.0040);
    }

    // Manual calibration. No candidate can be saved until the motor has
    // physically stopped and restarted, then passed independent closed-loop tests.
    private void updateShooterCalibration(long now, long encoderSampleNs, int position,
                                          double previousPower, boolean voltageValid) {
        if (calibrationInterference()) {
            finishShooterCalibration(false, "CAL CANCELLED: KEEP EMPTY AND STILL");
            return;
        }
        if (now - calStartNs >= CAL_TIMEOUT_NS) {
            finishShooterCalibration(false, "CAL TIMEOUT " + calPhase + " - " + calEvidence.status);
            return;
        }
        if (calPhase == CalPhase.COAST) {
            boolean stopped = finite(averageRPM) && averageRPM < 15 && actualRPM < 50;
            if (!stopped) calStoppedSinceNs = 0;
            else if (calStoppedSinceNs == 0) calStoppedSinceNs = now;
            if (calStoppedSinceNs != 0 && now - calStoppedSinceNs >= CAL_STOP_STABLE_NS) {
                spinupTimer.reset();
                speedObserver.reset();
                rpmHistoryHead = rpmHistorySize = 0;
                filterInitialized = false;
                averageRPM = Double.NaN;
                filteredRPM = actualRPM;
                // This is the ONE required physical restart. All subsequent
                // intercept corrections retain rotation and reset only evidence.
                calVerifyRestarts++;
                calVerifyInitialHoldV = calVoltage;
                calVerifySettleNs = CAL_SETTLE_NS;
                beginCalPhase(CalPhase.VERIFY, now, "RESTART_PREDICTIVE");
                modelStatus = "STEP 4/4: RESTART & VERIFY";
                shooterCalStatus = "CAL: RESTARTING - KEEP CLEAR";
            } else if (now - calPhaseStartNs >= CAL_COAST_TIMEOUT_NS) {
                finishShooterCalibration(false, "CAL FAILED: DID NOT STOP");
            }
            return;
        }
        if ((calPhase == CalPhase.MODEL_LOW || calPhase == CalPhase.MODEL_HIGH)
                && now - calPhaseStartNs >= CAL_MODEL_PHASE_TIMEOUT_NS) {
            retryModelCapture(now, "PLATEAU TIMEOUT " + calPhase + " " + calEvidence.status);
            return;
        }
        if (calPhase == CalPhase.MODEL_HIGH) {
            // Fit the step using actual elapsed time, raw cumulative counts
            // and the previous applied duty * measured battery voltage.
            if (!voltageValid || currentLimited || currentDutyCap < 0.99) {
                // Hard under-voltage, encoder, sustained current and timing
                // faults are still stopped by updateShooter before this method.
                retryModelCapture(now, !voltageValid ? "STEP VOLTAGE SAMPLE INVALID"
                        : "STEP CURRENT LIMIT ACTIVE");
                return;
            }
            double t = (encoderSampleNs - modelTraceStartNs) / 1e9;
            if (t > 0 && t <= MODEL_TRACE_S && modelTrace.size() < 400) {
                int delta = position - modelTraceStartPos;
                if (modelTraceDirection == 0 && Math.abs(delta) > 2)
                    modelTraceDirection = delta > 0 ? 1 : -1;
                double rev = modelTraceDirection == 0 ? Math.abs(delta) / TICKS_PER_MOTOR_REV
                        : modelTraceDirection * delta / TICKS_PER_MOTOR_REV;
                modelTrace.add(new ModelSample(t, rev, previousPower * shooterBatteryV));
            }
        }
        long settleNs = calPhase == CalPhase.VERIFY ? calVerifySettleNs : CAL_SETTLE_NS;
        if (now - calPhaseStartNs < settleNs) {
            calEvidence.reset("WARMUP / SETTLING");
            return;
        }
        // Do not waste the entire four-minute timeout on a depleted battery.
        if (voltageValid && voltageAudit.below("CAL_LOADED_BATTERY_MIN", shooterBatteryV, CAL_EVIDENCE_MIN_BATTERY_V)) {
            if (calLowBatterySinceNs == 0) calLowBatterySinceNs = now;
            else if (now - calLowBatterySinceNs >= CAL_LOW_BATTERY_TIMEOUT_NS) {
                finishShooterCalibration(false, "CAL FAILED: LOW BATTERY - CHARGE");
                return;
            }
        } else calLowBatterySinceNs = 0;
        double phaseVoltage = calPhase == CalPhase.MODEL_LOW ? lowVoltage : calVoltage;
        String waitReason = !voltageValid ? "WAIT FRESH VOLTAGE"
                : !voltageAudit.number("CAL_PHASE_VOLTAGE_FINITE", phaseVoltage)
                || voltageAudit.atLeast("CAL_PHASE_HEADROOM", phaseVoltage, 0.98 * shooterBatteryV)
                  ? "WAIT VOLTAGE HEADROOM"
                  : previousPower < 0.01 || previousPower >= 0.98 ? "WAIT UNSATURATED POWER"
                    : !finite(fastMeasuredRPM) ? "WAIT FAST RPM"
                      : calPhase == CalPhase.VERIFY && (!speedObserver.valid || !finite(filteredRPM))
                        ? "WAIT PREDICTIVE OBSERVER"
                        : Math.abs(actualRPM - fastMeasuredRPM) > 100 ? "WAIT RAW VS FAST RPM"
                          : null;
        if (waitReason != null) {
            calEvidence.reset(waitReason);
            return;
        }
        boolean complete = calEvidence.add(encoderSampleNs, position, averageRPM,
                fastMeasuredRPM, shooterBatteryV, shooterCurrentA);
        if (finite(calEvidence.lastBlockRPM)) calMeasuredRPM = calEvidence.lastBlockRPM;
        if (!complete) return;
        calMeasuredRPM = calEvidence.meanRPM;
        calLastBlockMin = calEvidence.blockMin;
        calLastBlockMax = calEvidence.blockMax;
        double error = DEFAULT_TARGET_RPM - calMeasuredRPM;
        if (calPhase == CalPhase.MODEL_LOW) {
            lowRPM = calMeasuredRPM;
            if (lowRPM < 400) {
                finishShooterCalibration(false, "MODEL FAILED: LOW TEST BELOW SAFE SPEED");
                return;
            }
            if (lowRPM >= DEFAULT_TARGET_RPM - 60) {
                retryModelCapture(now, "LOW TEST NEEDS SPEED CHANGE");
                return;
            }
            modelTrace.clear();
            // Fresh capture must not inherit a rejected candidate's metrics.
            lastHoldCheck = new HoldVoltageResult(Double.NaN, Double.NaN, Double.NaN, Double.NaN);
            lastHoldBatteryReadId = lastHoldCheckNs = 0;
            lastFitStatus = "COLLECTING STEP";
            lastFitArithmetic = "NOT ATTEMPTED";
            modelFitRmse = lastFitKv = lastFitTau = lastFitBestTau = lastFitRmseLimit = Double.NaN;
            lastFitLowRPM = lowRPM;
            lastFitHighRPM = lastFitDeltaRPM = lastFitDynamicRmseLimit = lastFitRelativeError = Double.NaN;
            lastFitTraceSpanS = lastFitTraceMaxGapS = lastFitTraceMinV = lastFitTraceMaxV = Double.NaN;
            lastFitBadSample = -1;
            lastFitComputeMs = Double.NaN;
            lastFitSamples = 0;
            modelTraceStartNs = encoderSampleNs;
            modelTraceStartPos = position;
            modelTraceDirection = 0;
            beginCalPhase(CalPhase.MODEL_HIGH, now, "STEP_UP_CAPTURE");
            modelStatus = "STEP 3/4: MEASURE ACCELERATION";
            shooterCalStatus = "CAL: HIGH VOLTAGE - KEEP CLEAR";
            return;
        }
        if (calPhase == CalPhase.MODEL_HIGH) {
            highRPM = calMeasuredRPM;
            lastFitLowRPM = lowRPM;
            lastFitHighRPM = highRPM;
            lastFitSamples = modelTrace.size();
            long fitStartNs = System.nanoTime();
            trialKv = calculateTrialKv(calVoltage, lowVoltage, highRPM, lowRPM);
            lastFitKv = trialKv;
            trialTau = fitTau(); // records exact reasons if identification fails
            lastFitTau = trialTau;
            String failure = checkTrialModelFit();
            lastFitComputeMs = (System.nanoTime() - fitStartNs) / 1e6;
            if (failure != null) {
                // Never discard the reason supplied by fitTau.
                if (!lastFitStatus.equals("FIT COMPUTED")) failure = lastFitStatus;
                retryModelCapture(now, failure);
                return;
            }
            lastFitStatus = "FIT ACCEPTED - VERIFY REQUIRED";
            // The local model was fitted around the actual high plateau.
            // Translate its intercept to precisely 2550 RPM before verification.
            String holdFailure = applyTrialHold(calVoltage);
            if (holdFailure != null) {
                lastFitStatus = holdFailure;
                finishShooterCalibration(false, "MODEL FAILED: " + holdFailure);
                return;
            }
            beginCalPhase(CalPhase.COAST, now, "MODEL_FIT_COAST");
            modelStatus = "STEP 4/4: COAST, THEN AUTO RESTART";
            shooterCalStatus = "CAL: COASTING - WILL RESTART";
            return;
        }
        // For open-loop identification, +/-30 RPM is enough. The same
        // strict +/-5 RPM, three-block test still gates saving after restart.
        if (calEvidence.withinTarget(DEFAULT_TARGET_RPM,
                calPhase == CalPhase.FIXED ? CAL_CAPTURE_RPM : CAL_TOL_RPM)) {
            if (calPhase == CalPhase.VERIFY) {
                finishShooterCalibration(true, "MODEL VERIFIED");
            } else {
                lowVoltage = calVoltage - MODEL_STEP_V;
                if (voltageAudit.below("LOW_STEP_VOLTAGE_MIN", lowVoltage, CAL_MIN_V)) {
                    finishShooterCalibration(false, "MODEL FAILED: LOW VOLTAGE OUT OF RANGE");
                    return;
                }
                beginCalPhase(CalPhase.MODEL_LOW, now, "LOW_FIXED_PLATEAU");
                modelStatus = "STEP 2/4: MEASURE LOWER SPEED";
                shooterCalStatus = "CAL: LOWER VOLTAGE - KEEP CLEAR";
            }
            return;
        }
        double voltsPerRPM;
        if (calPhase == CalPhase.VERIFY) {
            // Center the measured block BAND, not just the average. A mean
            // within 2 RPM can still have one block outside +/-5 RPM.
            error = DEFAULT_TARGET_RPM - (calLastBlockMin + calLastBlockMax) * 0.5;
            double gain = finite(modelGainV) && modelGainV >= 0
                    && modelGainV <= MODEL_MAX_GAIN_V_PER_RPM ? modelGainV : 0.0;
            // Closed-loop steady-state slope is Kv + feedback gain. The
            // partial step leaves margin for changing motor friction/load.
            voltsPerRPM = CAL_VERIFY_CORRECTION_GAIN * (trialKv + gain);
        } else {
            voltsPerRPM = fixedVoltageSlope(calMeasuredRPM, calVoltage);
        }
        calCorrectionError = error;
        calCorrectionSlope = voltsPerRPM;
        if (!finite(error) || !finite(voltsPerRPM) || voltsPerRPM <= 0.0) {
            finishShooterCalibration(false, "CAL FAILED: CORRECTION INVALID");
            return;
        }
        if (Math.abs(error) < 0.05) {
            calEvidence.reset("RECHECK NEAR TARGET");
            return;
        }
        double maxStep = calPhase == CalPhase.VERIFY ? CAL_VERIFY_MAX_STEP_V : CAL_MAX_STEP_V;
        double next = voltageAudit.clip("CAL_HOLD_CORRECTION",
                calVoltage + voltageAudit.clip("CAL_CORRECTION_STEP", error * voltsPerRPM,
                        -maxStep, maxStep), CAL_MIN_V, CAL_MAX_V);
        calCorrectionV = next - calVoltage;
        if (!voltageAudit.number("CAL_CORRECTED_HOLD_FINITE", next)
                || voltageAudit.below("CAL_CORRECTION_MIN_CHANGE", Math.abs(calCorrectionV), 0.0001)) {
            finishShooterCalibration(false, "CAL LIMIT - OLD MODEL KEPT");
            return;
        }
        if (calPhase == CalPhase.VERIFY) {
            // Guard the new reference before commanding it. The same hard
            // 2-10 V and 98% battery headroom limits remain in force.
            if (voltageAudit.atLeast("VERIFY_CORRECTED_HEADROOM", next, 0.98 * shooterBatteryV)) {
                finishShooterCalibration(false, "CAL FAILED: VERIFY HOLD HEADROOM");
                return;
            }
            calVerifyPreviousHoldV = calVoltage;
        }
        calVoltage = next;
        calAdjustments++;
        if (calPhase == CalPhase.VERIFY) {
            calVerifyCorrections++;
            calVerifySettleNs = verificationCorrectionSettleNs();
            // Continue using the predictive law with the new reference.
            // No zero-power coast, spinup reset or observer reset here.
            // Settling + three NEW one-second blocks are still mandatory.
            beginCalPhase(CalPhase.VERIFY, now, "VERIFY_ADJUST_SETTLE");
            modelStatus = "STEP 4/4: TRIM WHILE SPINNING";
            shooterCalStatus = "CAL: CORRECTED - SETTLE / VERIFY";
        } else {
            beginCalPhase(CalPhase.FIXED, now, "FIXED_ADJUST");
            shooterCalStatus = "CAL: HOLD VOLTAGE - SETTLING";
        }
    }

    private long verificationCorrectionSettleNs() {
        // About four closed-loop time constants, bounded for safety.
        // The strict stability/encoder tests still decide when evidence is valid.
        double response = trialTau * RESPONSE_RATIOS[recoveryStrength - 1];
        double seconds = Range.clip(CAL_VERIFY_SETTLE_TAU_MULTIPLIER * response,
                CAL_VERIFY_SETTLE_MIN_S, CAL_VERIFY_SETTLE_MAX_S);
        return finite(seconds) ? Math.round(seconds * 1e9) : CAL_SETTLE_NS;
    }

    // Runtime-only disturbance estimator. Calibration's three independent
    // 1-second blocks and +/-5 RPM acceptance are NOT changed.
    //
    // Imagine a second flywheel with the verified model and the same voltage.
    // We predict how many turns it should make in each of two count blocks.
    // An unknown starting RPM error decays exponentially; comparing the two
    // blocks cancels that error. A lasting load produces a remaining offset.
    // This uses integrated COUNT data, not a noisy derivative of raw RPM.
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
        if (!LIVE_TRIM_ENABLED || !modelVerified || !shooterOn || shooterFault || shooterCalActive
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

    // ========= State-space model and encoder-position Kalman observer =========
    // This is a local first-order model around the shooting speed, not a
    // brushless FOC/current controller. All units are documented explicitly.
    private static boolean validModel(double kv, double tau) {
        return finite(kv) && kv >= 0.0007 && kv <= 0.008
                && finite(tau) && tau >= MODEL_MIN_TAU && tau <= MODEL_MAX_TAU;
    }

    // Decimal math is used ONLY for one-time identification/acceptance,
    // not for the 20 ms controller. The R4 log showed a combined floating
    // limit of NaN despite finite inputs. Validate the measured values and
    // compare both original limits directly using independent exact decimal
    // arithmetic. No fallback threshold or automatic acceptance.
    private static double calculateTrialKv(double highV, double lowV, double high, double low) {
        if (!finite(highV) || !finite(lowV) || !finite(high) || !finite(low)) return Double.NaN;
        try {
            BigDecimal deltaRPM = BigDecimal.valueOf(high).subtract(BigDecimal.valueOf(low));
            if (deltaRPM.signum() <= 0) return Double.NaN;
            return BigDecimal.valueOf(highV).subtract(BigDecimal.valueOf(lowV))
                    .divide(deltaRPM, MathContext.DECIMAL128).doubleValue();
        } catch (ArithmeticException | NumberFormatException e) {
            return Double.NaN;
        }
    }

    // Calibration only: compute the 2550 RPM intercept using the same
    // immutable input snapshots as the fit diagnostics. Decimal checks avoid
    // ambiguous intermediate arithmetic; no change to the control loop.
    // Diagnostic only. One trace field per control sample, each comparison
    // labelled with monotonic timestamp, operands, operator and actual result.
    // No additional sensor transactions, no extra flush on routine samples.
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

    private static final class HoldVoltageResult {
        final double baseV, plateauRPM, kv, batteryV;
        final VoltageAudit checks = new VoltageAudit();
        double primitiveCandidate = Double.NaN, candidate = Double.NaN;
        double correction = Double.NaN, headroom = Double.NaN;
        String decimalCandidate = "NaN", failure = "NOT ATTEMPTED";
        HoldVoltageResult(double baseV, double plateauRPM, double kv, double batteryV) {
            this.baseV = baseV; this.plateauRPM = plateauRPM;
            this.kv = kv; this.batteryV = batteryV;
        }
        String status() { return failure == null ? "HOLD ACCEPTED" : failure; }
    }

    private static HoldVoltageResult checkHoldVoltage(double baseV, double plateauRPM,
                                                      double kv, double batteryV) {
        HoldVoltageResult r = new HoldVoltageResult(baseV, plateauRPM, kv, batteryV);
        r.checks.enabled = true;
        if (!r.checks.number("HOLD_BASE_FINITE", baseV) || !finite(plateauRPM) || !finite(kv) || kv <= 0
                || !r.checks.number("HOLD_BATTERY_FINITE", batteryV)
                || r.checks.atMost("HOLD_BATTERY_POSITIVE", batteryV, 0)) {
            r.failure = "HOLD INPUT INVALID";
            return r;
        }
        try {
            // Old expression is logged ONLY for comparison, never used to
            // accept/reject or command the motor.
            r.primitiveCandidate = baseV + kv * (DEFAULT_TARGET_RPM - plateauRPM);
            BigDecimal correction = BigDecimal.valueOf(kv).multiply(
                    BigDecimal.valueOf(DEFAULT_TARGET_RPM).subtract(BigDecimal.valueOf(plateauRPM)));
            BigDecimal exact = BigDecimal.valueOf(baseV).add(correction);
            BigDecimal min = BigDecimal.valueOf(CAL_MIN_V);
            BigDecimal max = BigDecimal.valueOf(CAL_MAX_V);
            BigDecimal headroom = BigDecimal.valueOf(batteryV).multiply(new BigDecimal("0.98"));
            r.decimalCandidate = exact.toPlainString();
            r.correction = correction.doubleValue();
            r.headroom = headroom.doubleValue();
            r.candidate = Double.parseDouble(r.decimalCandidate);

            // Record the old calculation and each old limit predicate for
            // comparison only. They have NO effect on the acceptance decision.
            r.checks.number("LEGACY_HOLD_FINITE", r.primitiveCandidate);
            r.checks.below("LEGACY_HOLD_MIN", r.primitiveCandidate, CAL_MIN_V);
            r.checks.above("LEGACY_HOLD_MAX", r.primitiveCandidate, CAL_MAX_V);
            r.checks.atLeast("LEGACY_HOLD_HEADROOM", r.primitiveCandidate, 0.98 * batteryV);
            // Same hard limits as before, but every rejection is distinct.
            if (r.checks.decimal("EXACT_HOLD_MIN", exact, "<", min)) r.failure = "HOLD BELOW MIN VOLTAGE";
            else if (r.checks.decimal("EXACT_HOLD_MAX", exact, ">", max)) r.failure = "HOLD ABOVE MAX VOLTAGE";
            else if (r.checks.decimal("EXACT_HOLD_HEADROOM", exact, ">=", headroom)) r.failure = "HOLD INSUFFICIENT BATTERY HEADROOM";
            else if (!r.checks.number("COMMAND_HOLD_FINITE", r.candidate)) r.failure = "HOLD CONVERSION NONFINITE";
            else {
                BigDecimal command = BigDecimal.valueOf(r.candidate);
                if (r.checks.decimal("HOLD_CONVERSION_ERROR", command.subtract(exact).abs(), ">", new BigDecimal("0.000000001")))
                    r.failure = "HOLD CONVERSION MISMATCH";
                else if (r.checks.decimal("COMMAND_HOLD_MIN", command, "<", min)
                        || r.checks.decimal("COMMAND_HOLD_MAX", command, ">", max)
                        || r.checks.decimal("COMMAND_HOLD_HEADROOM", command, ">=", headroom))
                    r.failure = "HOLD CONVERTED COMMAND OUTSIDE LIMITS";
                else r.failure = null;
            }
        } catch (ArithmeticException | NumberFormatException e) {
            r.failure = "HOLD ARITHMETIC EXCEPTION " + e.getClass().getSimpleName();
        }
        return r;
    }

    private String applyTrialHold(double baseV) {
        lastHoldBatteryReadId = batteryReadId;
        lastHoldCheckNs = System.nanoTime();
        lastHoldCheck = checkHoldVoltage(baseV, lastFitHighRPM, lastFitKv, shooterBatteryV);
        if (lastHoldCheck.failure == null) calVoltage = lastHoldCheck.candidate;
        return lastHoldCheck.failure;
    }

    // Run once in INIT against the actual R5 failure record (not a model
    // calibration). A passing self-test cannot mark or save any model.
    private void runCalibrationMathSelfTest() {
        HoldVoltageResult r = checkHoldVoltage(6.878677653480466, 2551.372591536401,
                0.0022962768481403746, 12.24);
        calSelfTestPrimitiveHold = r.primitiveCandidate;
        calSelfTestDecimalHold = r.candidate;
        try {
            boolean pass = r.failure == null
                    && new BigDecimal(r.decimalCandidate).subtract(
                            new BigDecimal("6.875525803313474957468066324")).abs()
                    .compareTo(new BigDecimal("0.000000001")) <= 0;
            calMathSelfTest = pass ? "PASS" : "FAIL EXPECTED 6.875525803V " + r.status();
        } catch (NumberFormatException e) {
            calMathSelfTest = "FAIL DECIMAL SELF TEST";
        }
    }

    private String checkTrialModelFit() {
        final double kv = lastFitKv, tau = lastFitTau, rmse = modelFitRmse;
        final double low = lastFitLowRPM, high = lastFitHighRPM;
        lastFitDeltaRPM = lastFitDynamicRmseLimit = lastFitRelativeError = lastFitRmseLimit = Double.NaN;
        lastFitArithmetic = "INPUT CHECK";
        if (!finite(kv) || kv < 0.0007 || kv > 0.008) return "KV OUT OF RANGE";
        if (!finite(tau)) return "TAU NOT IDENTIFIED";
        if (!validModel(kv, tau)) return "TAU OUT OF RANGE";
        if (!finite(rmse) || rmse < 0.0) return "MEASURED FIT ERROR INVALID";
        if (!finite(low) || !finite(high)) return "PLATEAU RPM INVALID";
        if (lastFitSamples < 35) return "NOT ENOUGH STEP SAMPLES";
        try {
            BigDecimal delta = BigDecimal.valueOf(high).subtract(BigDecimal.valueOf(low));
            lastFitDeltaRPM = delta.doubleValue();
            if (delta.compareTo(BigDecimal.valueOf(80)) < 0) return "STEP SPEED CHANGE TOO SMALL";
            BigDecimal product = delta.multiply(BigDecimal.valueOf(tau));
            BigDecimal dynamicTimes60 = product.multiply(BigDecimal.valueOf(MODEL_MAX_RELATIVE_FIT_ERROR));
            BigDecimal absLimit = BigDecimal.valueOf(MODEL_MAX_POSITION_RMSE_REV);
            BigDecimal error = BigDecimal.valueOf(rmse);
            if (dynamicTimes60.signum() <= 0) return "DYNAMIC FIT LIMIT INVALID";
            BigDecimal dynamicLimit = dynamicTimes60.divide(BigDecimal.valueOf(60), MathContext.DECIMAL128);
            lastFitDynamicRmseLimit = dynamicLimit.doubleValue();
            lastFitRelativeError = error.multiply(BigDecimal.valueOf(60))
                    .divide(product, MathContext.DECIMAL128).doubleValue();
            lastFitRmseLimit = (dynamicLimit.compareTo(absLimit) < 0 ? dynamicLimit : absLimit).doubleValue();
            lastFitArithmetic = "DECIMAL CHECKED";
            if (error.compareTo(absLimit) > 0) return "FIT ERROR ABOVE ABSOLUTE LIMIT";
            // Multiplying both sides by 60 avoids rounding the dynamic gate.
            if (error.multiply(BigDecimal.valueOf(60)).compareTo(dynamicTimes60) > 0)
                return "FIT ERROR ABOVE DYNAMIC LIMIT";
            if (BigDecimal.valueOf(high).subtract(BigDecimal.valueOf(DEFAULT_TARGET_RPM)).abs()
                    .compareTo(BigDecimal.valueOf(CAL_HIGH_MAX_ERROR_RPM)) > 0)
                return "HIGH PLATEAU TOO FAR FROM TARGET";
            return null;
        } catch (ArithmeticException | NumberFormatException e) {
            lastFitArithmetic = "DECIMAL EXCEPTION " + e.getClass().getSimpleName();
            return "FIT ARITHMETIC INVALID";
        }
    }

    private static double steadyRPM(double volts, double hold, double kv) {
        if (volts <= 0) return 0; // approximate passive coasting, never reverse
        return Range.clip(DEFAULT_TARGET_RPM + (volts - hold) / kv, 0, 7000);
    }

    private static double speedPrediction(double rpm, double steady, double tau, double dt) {
        return steady + (rpm - steady) * Math.exp(-dt / tau);
    }

    private static final class ModelSample {
        final double t, rev, volts;
        ModelSample(double t, double rev, double volts) {
            this.t = t; this.rev = rev; this.volts = volts;
        }
    }

    // Identify tau using position, NOT a slow averaged velocity. Exact
    // integration of the first-order model over each measured time interval.
    // A logarithmic grid search is deterministic and needs no external library.
    private double fitTau() {
        modelFitRmse = lastFitBestTau = Double.NaN;
        lastFitTraceSpanS = lastFitTraceMaxGapS = lastFitTraceMinV = lastFitTraceMaxV = Double.NaN;
        lastFitBadSample = -1;
        if (!finite(trialKv) || trialKv < 0.0007 || trialKv > 0.008) {
            lastFitStatus = "KV OUT OF RANGE"; return Double.NaN;
        }
        if (modelTrace.size() < 35 || modelTrace.get(modelTrace.size() - 1).t < 2.0) {
            lastFitStatus = "NOT ENOUGH STEP SAMPLES"; return Double.NaN;
        }
        if (highRPM - lowRPM < 80) {
            lastFitStatus = "STEP SPEED CHANGE TOO SMALL"; return Double.NaN;
        }
        double priorT = 0.0;
        lastFitTraceMaxGapS = 0.0;
        for (int i = 0; i < modelTrace.size(); i++) {
            ModelSample z = modelTrace.get(i);
            double dt = z.t - priorT;
            if (!finite(dt) || dt <= 0 || dt > 0.15 || !finite(z.volts) || !finite(z.rev)) {
                lastFitBadSample = i;
                lastFitTraceMaxGapS = dt;
                lastFitStatus = "STEP TRACE INVALID OR SAMPLE GAP";
                return Double.NaN;
            }
            if (dt > lastFitTraceMaxGapS) lastFitTraceMaxGapS = dt;
            if (i == 0 || z.volts < lastFitTraceMinV) lastFitTraceMinV = z.volts;
            if (i == 0 || z.volts > lastFitTraceMaxV) lastFitTraceMaxV = z.volts;
            priorT = z.t;
        }
        lastFitTraceSpanS = priorT;
        double bestTau = Double.NaN, best = Double.POSITIVE_INFINITY;
        for (int k = 0; k <= 160; k++) {
            double tau = MODEL_MIN_TAU * Math.pow(MODEL_MAX_TAU / MODEL_MIN_TAU, k / 160.0);
            double rpm = lowRPM, rev = 0, lastT = 0, sq = 0;
            int n = 0;
            boolean good = true;
            for (ModelSample z : modelTrace) {
                double dt = z.t - lastT;
                if (dt <= 0 || dt > 0.15 || !finite(z.volts) || !finite(z.rev)) {
                    good = false; break;
                }
                double ss = steadyRPM(z.volts, calVoltage + trialKv * (DEFAULT_TARGET_RPM - highRPM), trialKv);
                double a = Math.exp(-dt / tau);
                rev += (ss * dt + (rpm - ss) * tau * (1 - a)) / 60.0;
                rpm = ss + (rpm - ss) * a;
                double e = rev - z.rev;
                sq += e * e;
                n++;
                lastT = z.t;
            }
            if (good && n > 0 && sq / n < best) {
                best = sq / n;
                bestTau = tau;
            }
        }
        modelFitRmse = Math.sqrt(best);
        lastFitBestTau = bestTau;
        if (!finite(bestTau) || !finite(modelFitRmse)) {
            lastFitStatus = "STEP TRACE INVALID OR SAMPLE GAP"; return Double.NaN;
        }
        // A solution at the search boundary is not an identified time constant.
        if (bestTau <= MODEL_MIN_TAU * 1.01 || bestTau >= MODEL_MAX_TAU * 0.99) {
            lastFitStatus = "TAU AT SEARCH BOUNDARY"; return Double.NaN;
        }
        lastFitStatus = "FIT COMPUTED";
        return bestTau;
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

    // Isolated match-only clearing state. Uses actual encoder displacement,
    // not the predictive observer. All time bounds are monotonic.
    private static final class ForwardJamClear {
        boolean active, used, failed;
        long detectNs, boostNs, rearmNs, clearedNs;
        int detectPosition, boostPosition, attempts;
        String status = "ARMED";
        void reset() {
            active = used = failed = false;
            detectNs = boostNs = rearmNs = clearedNs = 0;
            detectPosition = boostPosition = attempts = 0;
            status = "ARMED";
        }
        void abort(String reason) {
            active = false;
            failed = true;
            detectNs = rearmNs = 0;
            status = reason;
        }
        // Returns true only on the transition to a new boost.
        boolean update(long now, int position, double rpm, double target,
                       double previousPower, boolean limited, boolean eligible) {
            if (!eligible) {
                if (active) { active = false; status = "BOOST CANCELLED"; }
                detectNs = rearmNs = 0;
                return false;
            }
            if (active) {
                long age = now - boostNs;
                int ticks = Math.abs(position - boostPosition);
                // Do not trust a single velocity spike without count motion.
                if (rpm >= JAM_CLEAR_RPM && ticks >= 3) {
                    active = false;
                    clearedNs = now;
                    status = "BOOST COMPLETE - ACCELERATING";
                } else if (age >= JAM_BOOST_MAX_MS * 1_000_000L) {
                    active = false;
                    // A partially freed wheel can continue under normal control.
                    if (rpm > JAM_STALL_RPM && ticks >= 7) {
                        clearedNs = now;
                        status = "BOOST COMPLETE - MOVING";
                    } else {
                        abort("JAM NOT CLEARED");
                    }
                }
                return false;
            }
            if (failed) return false;
            if (used && rpm >= 0.8 * target) {
                if (rearmNs == 0) rearmNs = now;
                if (now - rearmNs >= JAM_REARM_MS * 1_000_000L) {
                    used = false;
                    status = "ARMED";
                }
            } else rearmNs = 0;
            boolean stalled = rpm < JAM_STALL_RPM && (previousPower >= JAM_MIN_POWER
                    || (limited && previousPower > 0.05));
            if (!stalled) { detectNs = 0; return false; }
            if (detectNs == 0) {
                detectNs = now;
                detectPosition = position;
                return false;
            }
            long duration = now - detectNs;
            if (duration < JAM_DETECTION_MS * 1_000_000L) return false;
            double countRPM = Math.abs((double)(position - detectPosition)) * 60.0e9
                    / (TICKS_PER_MOTOR_REV * duration);
            detectNs = 0;
            if (countRPM >= JAM_STALL_RPM) return false;
            if (used) { abort("JAM RECURRED BEFORE RECOVERY"); return false; }
            used = active = true;
            attempts++;
            boostNs = now;
            boostPosition = position;
            status = "CLEARING BALL - FORWARD BOOST";
            return true;
        }
    }

    // Model-based velocity controller; fallback is P+FF.
    // Clamp the duty cycle to [0, 1]. Never request negative power.
    private void updateShooter() {
        // Observe commands every OpMode iteration, even if not yet time for
        // another encoder/control sample. Cancel explicit calibration immediately.
        if (shooterInterference()) interferenceSinceSample = true;
        if (shooterCalActive && calibrationInterference()) {
            finishShooterCalibration(false, "CAL CANCELLED: INTERFERENCE");
        }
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
        if (intakeReverseActive) {
            updateIntakeReverseSample(now, sampleStartNs, encoderSampleNs, elapsed,
                    rawTicksPerSec, position, measurementValid, previousPower);
            return;
        }
        modelDisturbance = jamClear.active || shakeInterfering(now) || gatePushing || gateRequested()
                || (gateOpenCommandNs != 0 && now - gateOpenCommandNs < 650_000_000L);
        if (measurementValid) {
            if (priorEncoderSampleNs != 0)
                sampleGapMs = (encoderSampleNs - priorEncoderSampleNs) / 1e6;
            priorEncoderSampleNs = encoderSampleNs;
            actualRPM = Math.abs(rawTicksPerSec) * 60.0 / TICKS_PER_MOTOR_REV;
            updateRPMEstimates(encoderSampleNs, position);
            if (intakeReverseStopping) {
                double stopRPM = estimateSignedRPM(INTAKE_REVERSE_WINDOW_NS);
                if (finite(stopRPM) && Math.abs(stopRPM) <= INTAKE_REVERSE_STOP_RPM
                        && actualRPM <= INTAKE_REVERSE_STOP_RPM) {
                    if (intakeReverseStoppedSinceNs == 0) intakeReverseStoppedSinceNs = now;
                    if (now - intakeReverseStoppedSinceNs >= INTAKE_REVERSE_STOP_STABLE_NS) {
                        intakeReverseStopping = false;
                    }
                } else intakeReverseStoppedSinceNs = 0;
            }
            double useKv = modelTrial ? trialKv : modelKv;
            double useTau = modelTrial ? trialTau : modelTau;
            double useHold = modelTrial ? calVoltage : effectiveHoldingVoltage();
            double applied = finite(shooterBatteryV) ? previousPower * shooterBatteryV : 0;
            double estimate = speedObserver.update(encoderSampleNs, position, actualRPM,
                    steadyRPM(applied, useHold, useKv), useTau, modelDisturbance);
            if ((modelVerified || (modelTrial && calPhase == CalPhase.VERIFY))
                    && speedObserver.valid && finite(estimate) && (modelTrial || !modelHealth.latched)) {
                filteredRPM = estimate;
                filterInitialized = finite(fastMeasuredRPM);
            }
        } else {
            intakeReverseStoppedSinceNs = 0;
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
            if (!measurementValid) failShooter("ENCODER READ FAULT");
            else if (elapsed > 0.30 && previousPower > 0.10) failShooter("CONTROL LOOP TOO SLOW");
            else if (!voltageValid || voltageAudit.below("RUN_BATTERY_STOP", shooterBatteryV, SHOOTER_LOW_BATTERY_STOP_V))
                failShooter("BATTERY LOW / SENSOR FAULT");
            else if (!finite(shooterCurrentA)) failShooter("CURRENT SENSOR FAULT");
            else if (shooterCalActive && spinupTimer.seconds() > 1.5
                    && (actualRPM < 100.0 || (finite(fastMeasuredRPM) && fastMeasuredRPM < 100))
                    && previousPower >= 0.35 && calPhase != CalPhase.COAST) {
                failShooter("ENCODER / SPIN FAULT");
            }
        }

        if (shooterCalActive && calibrationInterference()) {
            finishShooterCalibration(false, "CAL CANCELLED: INTERFERENCE");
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
        // Existing electrical faults and overcurrent timer take priority.
        // Never reset the timer/current cap to obtain a stronger boost.
        boolean jamWasActive = jamClear.active;
        boolean jamEligible = shooterOn && !shooterFault && !shooterCalActive
                && !calibrationBlockedThisLoop && !intakeReverseActive && !intakeReverseStopping
                && targetRPM >= JAM_MIN_TARGET_RPM && measurementValid && voltageValid
                && finite(shooterCurrentA) && shooterBatteryV >= SHOOTER_LOW_BATTERY_STOP_V
                && !timingSlow;
        boolean jamStarted = jamClear.update(now, position, actualRPM, targetRPM,
                previousPower, currentLimited, jamEligible);
        if (jamStarted) {
            // Close the gate immediately; no new ball or intake during clearing.
            if (gatePushing) {
                gatePushing = false;
                gateClosedCommandNs = now;
                lastGatePulseMs = (now - gateOpenCommandNs) / 1e6;
            }
            commandGatePosition(GATE_CLOSED);
            gateYWasHeld = gateRequested();
            shotTracking = shotTestEligible = false;
            shotStatus = "JAM CLEAR - SHOT TEST CANCELLED";
            resetReadiness();
        }
        if (jamWasActive || jamClear.active) {
            modelDisturbance = true;
            interferenceLatched = true;
            resetReadiness();
            shotAssist.reset(gateOpenCommandNs, "JAM CLEAR");
        }
        if (jamClear.failed && !shooterFault && shooterOn) failShooter(jamClear.status);
        // The original spin fault stays in force, except during the bounded
        // detection/boost window. Calibration retains its original check.
        if (shooterOn && !shooterFault && !shooterCalActive && targetRPM > 0 && measurementValid
                && spinupTimer.seconds() > 1.5
                && (actualRPM < 100.0 || (finite(fastMeasuredRPM) && fastMeasuredRPM < 100
                && (jamClear.clearedNs == 0 || now - jamClear.clearedNs >= RPM_FAST_NS)))
                && previousPower >= 0.35
                && !jamClear.active && jamClear.detectNs == 0) {
            failShooter("ENCODER / SPIN FAULT");
        }
        boolean healthEligible = shooterOn && !shooterFault && modelVerified
                && !shooterCalActive && speedObserver.valid && measurementValid && voltageValid
                && !modelDisturbance && !timingSlow && !currentLimited && currentDutyCap >= 0.99
                && !interferenceLatched && !shooterInterference()
                && spinupTimer.seconds() >= 1.5 && previousPower > 0.05 && previousPower < 0.98;
        boolean wasLatched = modelHealth.latched;
        modelHealth.update(speedObserver.sampleDt, speedObserver.innovation, speedObserver.quietNis, healthEligible);
        if (!wasLatched && modelHealth.latched) {
            resetShotScores(); // do not mix predictive and fallback scores
            shotTestEligible = false;
        }
        if (modelHealth.latched && !modelTrial && measurementValid) {
            filteredRPM = finite(fastMeasuredRPM) ? fastMeasuredRPM : actualRPM;
            filterInitialized = finite(fastMeasuredRPM);
        }
        overspeedCoasting = false;
        requestedShooterV = 0;
        predictedRPM = Double.NaN;
        if (!shooterOn || shooterFault || targetRPM <= 0) {
            if (shooterCalActive) finishShooterCalibration(false, "CAL CANCELLED");
            shooterPower = 0;
        } else if (actualRPM > Math.min(MAX_TARGET_RPM + 100.0,
                targetRPM + OVERSPEED_SAFETY_RPM)) {
            // Exceptional guard, not a regular overshoot controller.
            overspeedCoasting = true;
            shooterPower = 0;
            if (shooterCalActive) {
                finishShooterCalibration(false, "CAL FAILED: OVERSPEED - OLD VALUE KEPT");
            }
        } else {
            if (shooterCalActive) {
                updateShooterCalibration(now, encoderSampleNs, position, previousPower, evidenceVoltageValid);
            }
            // Explicit calibration in COAST must hold power at zero. When VERIFY
            // begins, use the same predictive law and startup ramp as the match.
            if (shooterOn && (!shooterCalActive || calPhase != CalPhase.COAST)) {
                requestedShooterV = shooterCalActive
                        ? (calPhase == CalPhase.MODEL_LOW ? lowVoltage
                           : calPhase == CalPhase.FIXED || calPhase == CalPhase.MODEL_HIGH
                             ? calVoltage : normalShooterVoltage(calVoltage))
                        : normalShooterVoltage(feedforwardVoltage());
                // Add only a temporary, count-confirmed recovery voltage.
                // The existing ramp/current/duty/overspeed protection is still
                // applied to the SUM. Never change calibration or normal gains.
                boolean assistAllowed = !jamClear.active && !jamWasActive && !shooterCalActive && !modelTrial && modelVerified
                        && measurementValid && voltageValid && filterInitialized
                        && speedObserver.valid && !currentLimited && currentDutyCap >= 0.99
                        && targetRPM >= LIVE_MIN_TARGET_RPM && targetRPM <= LIVE_MAX_TARGET_RPM
                        && spinupTimer.seconds() >= 1.5 && !modelHealth.latched && !modelHealth.warning() && !timingSlow;
                requestedShooterV += shotAssist.update(now, gateOpenCommandNs, assistAllowed,
                        targetRPM, fastMeasuredRPM, predictedRPM, modelKv, modelTau, recoveryStrength, modelGainV);
                double upperLimit = Range.clip(START_POWER
                        + spinupTimer.seconds() * STARTUP_POWER_RAMP_PER_S, START_POWER, 1.0);
                // Bypass only the startup ramp, not the electrical/overspeed limits.
                if (jamClear.active) {
                    upperLimit = Range.clip(JAM_BOOST_MAX_POWER, 0.0, 1.0);
                    requestedShooterV = upperLimit * shooterBatteryV;
                }
                // Best effort sampled protection; not a hardware current clamp.
                upperLimit = Math.min(upperLimit, currentDutyCap);
                shooterPower = Range.clip(requestedShooterV / shooterBatteryV, 0.0, upperLimit);
            } else shooterPower = 0;
        }
        if (!shooterOn || shooterFault || shooterCalActive || overspeedCoasting || targetRPM <= 0)
            shotAssist.reset(gateOpenCommandNs, "PAUSED");
        // Learn AFTER calculating this cycle's output. A new trim applies on the
        // next control sample, so telemetry/log distinguish the change from power.
        updateLiveTrim(now, encoderSampleNs, position, previousPower, evidenceVoltageValid, interferenceLatched);
        long powerWriteStart = System.nanoTime();
        sampleToCommandMs = measurementValid ? (powerWriteStart - encoderSampleNs) / 1e6 : Double.NaN;
        shooter.setPower(shooterPower);
        powerWriteMs = (System.nanoTime() - powerWriteStart) / 1e6;
        updateShotDiagnostics(now);
        updateDriverReadiness(System.nanoTime());
        logShooterSample(now, sampleStartNs, encoderSampleNs, elapsed, rawTicksPerSec, position,
                measurementValid, previousPower, voltageValid);
    }

    // DRIVER DISPLAY ONLY: independent measured RPM, not observer predictions.
    // A Schmitt trigger (different enter/leave bands) plus a short debounce
    // prevents brief encoder noise from flashing the green message.
    private static final class DriverReadiness {
        boolean ready;
        long enterSinceNs, leaveSinceNs;

        void reset() {
            ready = false;
            enterSinceNs = leaveSinceNs = 0;
        }

        boolean update(long now, boolean allowed, double target, double avg, double fast) {
            if (!allowed || !finite(target) || target <= 0
                    || !finite(avg) || !finite(fast)) {
                reset();
                return false;
            }
            double avgError = Math.abs(avg - target);
            double fastError = Math.abs(fast - target);
            // Large actual speed changes must remove READY without delay.
            if (avgError > DRIVER_READY_HARD_AVG_RPM || fastError > DRIVER_READY_HARD_FAST_RPM) {
                reset();
                return false;
            }
            if (ready) {
                if (avgError <= DRIVER_READY_EXIT_AVG_RPM && fastError <= DRIVER_READY_EXIT_FAST_RPM) {
                    leaveSinceNs = 0;
                } else {
                    if (leaveSinceNs == 0) leaveSinceNs = now;
                    if (now - leaveSinceNs >= DRIVER_READY_EXIT_NS) reset();
                }
            } else if (avgError <= DRIVER_READY_ENTER_AVG_RPM && fastError <= DRIVER_READY_ENTER_FAST_RPM) {
                if (enterSinceNs == 0) enterSinceNs = now;
                if (now - enterSinceNs >= DRIVER_READY_ENTER_NS) {
                    ready = true;
                    leaveSinceNs = 0;
                }
            } else {
                enterSinceNs = 0;
            }
            return ready;
        }
    }

    private boolean driverSampleFresh(long now) {
        // No additional encoder read: use the most recent actual count sample.
        if (rpmHistorySize == 0) return false;
        long newestNs = rpmHistoryTime[(rpmHistoryHead + rpmHistorySize - 1) % rpmHistoryTime.length];
        return newestNs > 0 && now >= newestNs && now - newestNs <= DRIVER_READY_MAX_SAMPLE_AGE_NS;
    }

    private boolean driverMeasurementsFresh(long now) {
        return filterInitialized && finite(averageRPM) && finite(fastMeasuredRPM)
                && driverSampleFresh(now);
    }

    private void updateDriverReadiness(long now) {
        boolean allowed = shooterOn && !shooterFault && !jamClear.active && !shooterCalActive && !overspeedCoasting
                && !currentLimited && currentDutyCap >= 0.99
                && !shakeActive() && !gatePushing
                && !gateRequested() && !gateResetting(now) && driverMeasurementsFresh(now);
        driverReadiness.update(now, allowed, targetRPM, averageRPM, fastMeasuredRPM);
    }

    private String driverReadyStatus(long now) {
        if (shooterFault) return "SHOOTER FAULT";
        if (jamClear.active) return "CLEARING BALL - BOOST";
        if (intakeReverseActive) return intakeReverse.status();
        if (intakeReverseStopping) return "INTAKE DONE - STOPPING WHEEL";
        if (!shooterOn) return "SHOOTER OFF";
        if (shooterCalActive) return "CALIBRATING";
        if (targetRPM <= 0) return "TARGET 0";
        if (overspeedCoasting) return "OVERSPEED - COAST";
        if (shakeActive()) return "SHAKING - WAIT";
        if (shakeYBlocked && gateRequested()) return "RELEASE Y - PRESS AGAIN";
        if (gatePushing || gateRequested()) return "FIRING";
        if (gateResetting(now)) return "RECOVERING RPM";
        if (currentLimited || currentDutyCap < 0.99) return "CURRENT LIMITED";
        if (!driverMeasurementsFresh(now)) return "WAITING FOR RPM";
        if (driverReadiness.ready) return "READY TO SHOOT";
        if (averageRPM < targetRPM - DRIVER_READY_ENTER_AVG_RPM) return "RECOVERING RPM";
        if (averageRPM > targetRPM + DRIVER_READY_ENTER_AVG_RPM) return "ABOVE TARGET";
        return "RPM SETTLING";
    }

    private void updateShooterStatus() {
        if (!shooterOn || shooterFault || jamClear.active || targetRPM <= 0) {
            resetReadiness();
            return;
        }
        boolean inBandNow = !shooterCalActive && !overspeedCoasting
                && filterInitialized && finite(averageRPM)
                && Math.abs(averageRPM - targetRPM) <= RPM_READY_BAND
                && finite(fastMeasuredRPM) && Math.abs(fastMeasuredRPM - targetRPM) <= 35
                && Math.abs(filteredRPM - targetRPM) <= RPM_FAST_READY_BAND;
        if (inBandNow && !rpmInRange) stableTimer.reset();
        rpmInRange = inBandNow;
        rpmReady = inBandNow && stableTimer.milliseconds() >= RPM_READY_TIME_MS;
        updateDriverReadiness(System.nanoTime());
    }

    private String rpmWaitReason() {
        if (shooterFault) return shooterFaultReason;
        if (!shooterOn) return "OFF";
        if (shooterCalActive) return "CALIBRATING - NO BALLS";
        if (targetRPM <= 0) return "TARGET 0";
        if (overspeedCoasting) return "OVERSPEED - COAST";
        if (rpmReady) return "READY";
        if (!filterInitialized || !finite(averageRPM)) return "WAITING FOR RPM AVERAGE";
        if (Math.abs(averageRPM - targetRPM) > RPM_READY_BAND) {
            return averageRPM < targetRPM ? "BELOW TARGET" : "ABOVE TARGET";
        }
        if (!finite(fastMeasuredRPM) || Math.abs(fastMeasuredRPM - targetRPM) > 35
                || Math.abs(filteredRPM - targetRPM) > RPM_FAST_READY_BAND) return "FAST RPM OUTSIDE BAND";
        if (rpmInRange) return String.format(Locale.US, "STABILIZING %.0f/%.0f ms",
                stableTimer.milliseconds(), RPM_READY_TIME_MS);
        return "WAITING FOR RPM";
    }

    // The scores are comparable only for the SAME target, gate travel and ball
    // type. They reset automatically for a new target/gate setting.
    private void resetShotScores() {
        Arrays.fill(testShots, 0);
        Arrays.fill(testTimeouts, 0);
        Arrays.fill(testRecoverySum, 0.0);
        Arrays.fill(testPeakOvershoot, 0.0);
        testTargetRPM = targetRPM;
        testGatePosition = gateOpenPosition();
    }

    private int recommendedLevel() {
        if (modelHealth.latched || modelHealth.warning() || timingSlow) return 0;
        int best = -1;
        double bestMs = Double.POSITIVE_INFINITY;
        for (int i = 0; i < 5; i++) {
            if (testShots[i] < TEST_SHOTS_PER_LEVEL || testTimeouts[i] > 0
                    || testPeakOvershoot[i] > TEST_MAX_OVERSHOOT_RPM) continue;
            double ms = testRecoverySum[i] / testShots[i];
            if (ms < bestMs) { best = i; bestMs = ms; }
        }
        return best + 1;
    }

    private void scoreShot(boolean timedOut) {
        // An encoder-only dip is evidence of loading, not proof of ball exit.
        // Do not count dry fires, early shots, moving robot or limited power.
        if (!shotTestEligible || !modelVerified || modelHealth.latched || modelHealth.warning() || timingSlow
                || shotTargetRPM - shotMeasuredMinRPM < TEST_MIN_DROP_RPM) return;
        int i = shotStrength - 1;
        testShots[i]++;
        if (timedOut) testTimeouts[i]++;
        testRecoverySum[i] += timedOut ? 3000 : shotTimeMs;
        testPeakOvershoot[i] = Math.max(testPeakOvershoot[i],
                Math.max(0, Math.max(shotMaxRPM, shotMeasuredMaxRPM) - shotTargetRPM));
    }

    private boolean testRobotStill() {
        return !shakeInterfering(System.nanoTime()) && intakeMode == IntakeMode.OFF
                && !((!shooterOn && (gamepad1.x || gamepad2.x))
                // || gamepad1.dpad_left || gamepad2.dpad_left // Reverse intake disabled.
                || gamepad1.dpad_right || gamepad2.dpad_right)
                && Math.abs(gamepad1.left_stick_x) <= DRIVE_DEADBAND
                && Math.abs(gamepad2.left_stick_x) <= DRIVE_DEADBAND
                && Math.abs(gamepad1.left_stick_y) <= DRIVE_DEADBAND
                && Math.abs(gamepad2.left_stick_y) <= DRIVE_DEADBAND
                && Math.abs(gamepad1.right_stick_x) <= DRIVE_DEADBAND
                && Math.abs(gamepad2.right_stick_x) <= DRIVE_DEADBAND;
    }

    private void updateShotDiagnostics(long now) {
        if (testTargetRPM != targetRPM || !finite(testGatePosition)
                || Math.abs(testGatePosition - gateOpenPosition()) > 0.0001) {
            resetShotScores();
            shotTestEligible = false;
        }
        boolean gate = gatePushing;
        if (gate && !previousGateCommand && shooterOn && !shooterFault
                && !shooterCalActive && finite(actualRPM)) {
            // If the previous shot never finished, this one is not a clean test.
            boolean overlapping = shotTracking;
            shotTracking = true;
            shotStartNs = gateOpenCommandNs;
            shotReleaseNs = shotStableSinceNs = 0;
            shotMinRPM = shotMaxRPM = finite(filteredRPM) ? filteredRPM : actualRPM;
            shotMeasuredMinRPM = shotMeasuredMaxRPM = finite(fastMeasuredRPM) ? fastMeasuredRPM : targetRPM;
            shotTargetRPM = targetRPM;
            shotStrength = recoveryStrength;
            shotTestEligible = !overlapping && rpmReady && testRobotStill() && !currentLimited && currentDutyCap >= 0.99
                    && !modelHealth.latched && !modelHealth.warning() && !timingSlow;
            shotTimeMs = Double.NaN;
            shotStatus = "TRACKING";
        }
        previousGateCommand = gate;
        if (!shotTracking) return;
        if (!shooterOn || shooterFault || !finite(actualRPM) || targetRPM != shotTargetRPM
                || recoveryStrength != shotStrength || !finite(testGatePosition)) {
            shotStatus = "INTERRUPTED";
            shotTracking = false;
            return;
        }
        if (!testRobotStill() || currentLimited || currentDutyCap < 0.99
                || modelHealth.latched || modelHealth.warning() || timingSlow) shotTestEligible = false;
        double trackedRPM = finite(filteredRPM) ? filteredRPM : actualRPM;
        shotMinRPM = Math.min(shotMinRPM, trackedRPM);
        shotMaxRPM = Math.max(shotMaxRPM, trackedRPM);
        if (finite(fastMeasuredRPM)) {
            shotMeasuredMinRPM = Math.min(shotMeasuredMinRPM, fastMeasuredRPM);
            shotMeasuredMaxRPM = Math.max(shotMeasuredMaxRPM, fastMeasuredRPM);
        }
        if (gate) return;
        if (shotReleaseNs == 0) shotReleaseNs = gateClosedCommandNs;
        // Same conservative settled definition as READY, independent measured
        // average plus short count slope plus observer, 350ms stable confirmation.
        boolean within = filterInitialized && finite(averageRPM) && finite(fastMeasuredRPM)
                && Math.abs(averageRPM - shotTargetRPM) <= RPM_READY_BAND
                && Math.abs(fastMeasuredRPM - shotTargetRPM) <= 35
                && Math.abs(filteredRPM - shotTargetRPM) <= RPM_FAST_READY_BAND;
        if (!within) shotStableSinceNs = 0;
        else if (shotStableSinceNs == 0) shotStableSinceNs = now;
        if (shotStableSinceNs != 0 && now - shotStableSinceNs >= 350_000_000L) {
            shotTimeMs = Math.max(0, (shotStableSinceNs - shotReleaseNs) / 1e6);
            if (shotTargetRPM - shotMeasuredMinRPM < TEST_MIN_DROP_RPM) {
                shotStatus = "NO CLEAR RPM DROP";
            } else if (!shotTestEligible) {
                shotStatus = "SETTLED (NOT A CLEAN SCORE TEST)";
            } else {
                shotStatus = "SETTLED - SCORE RECORDED";
                scoreShot(false);
            }
            shotTracking = false;
        } else if (now - shotReleaseNs >= 3_000_000_000L) {
            shotStatus = "NOT SETTLED (3s)";
            scoreShot(true);
            shotTracking = false;
        }
    }

    private void openShooterLog() {
        try {
            File dir = hardwareMap.appContext.getExternalFilesDir("shooterLogs");
            if (dir == null || (!dir.exists() && !dir.mkdirs())) {
                logName = "LOG UNAVAILABLE";
                return;
            }
            File file = new File(dir, "PredictiveShooterV2_" + System.currentTimeMillis() + ".csv");
            shooterLog = new BufferedWriter(new FileWriter(file), 32768);
            shooterLog.write("time_ms,loop_dt_ms,read_ms,raw_ticks_s,encoder_count,encoder_valid,"
                    + "raw_rpm,fast_rpm,average_rpm,target_rpm,previous_power,new_power,"
                    + "battery_v,voltage_valid,voltage_age_ms,current_a,holding_v,requested_v,kp_12v,"
                    + "shooter_on,fault,calibrating,cal_voltage,gate_request,previous_gate_command,coast,"
                    + "encoder_sample_ms,fast_estimate_valid,"
                    + "cal_phase,cal_event,cal_evidence_status,cal_blocks,cal_measured_rpm,cal_adjustments,"
                    + "live_trim_v,live_status,live_event,live_blocks,live_measured_rpm,reference_v,"
                    + "gate_last_open_ms,gate_last_close_ms,gate_last_pulse_ms,gate_resetting,"
                    + "measured_fast_rpm,kalman_rpm,predicted_rpm,model_kv_v_per_rpm,model_tau_s,fit_rmse_rev,strength,current_limited,model_verified,innovation_ticks,shot_test_eligible,shot_status,shot_recovery_ms,shot_measured_min_rpm,shot_measured_max_rpm,level_scored,level_best,model_health,quiet_nis,health_mean_nis,health_mean_error_ticks,health_bad_s,loop_interval_ms,encoder_gap_ms,encoder_read_ms,sample_to_command_ms,power_write_ms,timing_slow,assumed_prediction_ms,shooter_storage_status,cal_build,trial_fit_status,trial_fit_kv,trial_fit_tau_s,trial_fit_best_tau_s,trial_fit_rmse_limit_rev,trial_fit_low_rpm,trial_fit_high_rpm,trial_fit_samples,cal_fit_source,trial_fit_delta_rpm,trial_fit_abs_limit_rev,trial_fit_dynamic_limit_rev,trial_fit_relative_error,trial_fit_arithmetic,trial_trace_span_s,trial_trace_max_gap_s,trial_trace_min_v,trial_trace_max_v,trial_trace_bad_index,cal_model_retries,cal_retry_reason,cal_reject_count,cal_last_reject,cal_best_blocks,cal_last_rejected_blocks,cal_last_block_min_rpm,cal_last_block_max_rpm,cal_phase_elapsed_s,cal_correction_error_rpm,cal_correction_slope,cal_correction_delta_v,cal_low_voltage,cal_current_duty_cap,cal_status,cal_end_phase,cal_total_elapsed_s,trial_fit_compute_ms,hold_check_status,hold_input_v,hold_input_rpm,hold_input_kv,hold_input_battery_v,hold_correction_v,hold_primitive_v,hold_decimal_v,hold_command_v,hold_min_v,hold_max_v,hold_headroom_v,cal_math_selftest,cal_selftest_primitive_v,cal_selftest_decimal_v,voltage_sample_id,voltage_read_started_ns,voltage_read_finished_ns,voltage_last_valid_ns,voltage_raw_sensor_values,voltage_raw_selected_v,voltage_previous_cache_v,voltage_read_status,voltage_loop_ns,voltage_comparisons,hold_check_ns,hold_battery_sample_id,hold_range_comparisons,stored_hold_load_comparisons,verify_restart_count,verify_correction_count,verify_settle_s,verify_initial_hold_v,verify_previous_hold_v,driver_ready,driver_ready_status,effective_hold_2550_v,live_window_applied_v,live_window_trend_rpm_s,live_estimated_target_v,live_correction_v,live_trim_steps,live_count_block1_rpm,live_count_block1_residual_rpm,live_count_block2_residual_rpm,live_count_decay_factor,live_count_estimate_span_s,shot_assist_v,shot_assist_status,shot_assist_peak_drop_rpm,shot_assist_deficit_rpm,shot_assist_extra_gain_v_per_rpm,intake_motor_command,gate_servo_command,intake_reverse_active,intake_reverse_stopping,intake_reverse_phase,intake_reverse_target_rpm,intake_reverse_signed_rpm,intake_reverse_feed_allowed,intake_reverse_status,shake_phase,shake_status,shake_reference_yaw_deg,shake_yaw_deg,shake_error_deg,shake_peak_excursion_deg,shake_duration_ms,jam_boost_active,jam_attempts,jam_status,jam_failed,shooter_fault_reason\n");
            logStartNs = logFlushNs = System.nanoTime();
            voltageAudit.clear();
            voltageAudit.enabled = true;
            logName = file.getName();
        } catch (IOException | RuntimeException e) {
            closeShooterLog();
            logName = "LOG UNAVAILABLE";
        }
    }

    private void logShooterSample(long now, long sampleStart, long encoderSampleNs, double elapsed,
                                  double rawTicks, int position, boolean measurementValid,
                                  double previousPower, boolean voltageValid) {
        if (shooterLog == null) return;
        try {
            shooterLog.write(((now - logStartNs) / 1.0e6) + "," + (elapsed * 1000)
                    + "," + ((now - sampleStart) / 1.0e6) + "," + rawTicks + "," + position
                    + "," + measurementValid + "," + actualRPM + "," + filteredRPM + ","
                    + averageRPM + "," + targetRPM + "," + previousPower + "," + shooterPower
                    + "," + shooterBatteryV + "," + voltageValid + ","
                    + (lastValidVoltageNs == 0 ? -1 : (System.nanoTime() - lastValidVoltageNs) / 1.0e6)
                    + "," + shooterCurrentA + "," + holdingVoltage + "," + requestedShooterV + "," + shooterKP + ","
                    + shooterOn + "," + shooterFault + "," + shooterCalActive + "," + calVoltage
                    + "," + gateRequested() + "," + gatePushing + "," + overspeedCoasting
                    + "," + (measurementValid ? (encoderSampleNs - logStartNs) / 1.0e6 : Double.NaN)
                    + "," + filterInitialized
                    + "," + calPhase + "," + calEvent + "," + calEvidence.status
                    + "," + calEvidence.blocks + "," + calMeasuredRPM + "," + calAdjustments
                    + "," + liveTrimV + "," + liveStatus + "," + liveEvent
                    + "," + liveEvidence.blocks + "," + liveMeasuredRPM + "," + feedforwardVoltage()
                    + "," + (gateOpenCommandNs == 0 ? Double.NaN : (gateOpenCommandNs - logStartNs) / 1.0e6)
                    + "," + (gateClosedCommandNs < logStartNs ? Double.NaN : (gateClosedCommandNs - logStartNs) / 1.0e6)
                    + "," + lastGatePulseMs + "," + gateResetting(now)
                    + "," + fastMeasuredRPM + "," + speedObserver.rpm + "," + predictedRPM
                    + "," + (modelTrial ? trialKv : modelKv) + "," + (modelTrial ? trialTau : modelTau)
                    + "," + modelFitRmse + "," + recoveryStrength + "," + currentLimited
                    + "," + modelVerified + "," + speedObserver.innovation
                    + "," + shotTestEligible + "," + shotStatus + "," + shotTimeMs
                    + "," + shotMeasuredMinRPM + "," + shotMeasuredMaxRPM
                    + "," + testShots[recoveryStrength - 1] + "," + recommendedLevel()
                    + "," + modelHealth.status(shooterOn && !shooterFault && !shooterCalActive,
                    modelVerified, modelDisturbance, timingSlow)
                    + "," + speedObserver.quietNis + "," + modelHealth.meanNis
                    + "," + modelHealth.meanError + "," + modelHealth.badSeconds
                    + "," + loopIntervalMs + "," + sampleGapMs + "," + encoderReadMs
                    + "," + sampleToCommandMs + "," + powerWriteMs + "," + timingSlow
                    + "," + MODEL_PREDICT_DELAY_S * 1000.0
                    + "," + shooterStorageStatus + "," + CAL_BUILD + "," + lastFitStatus
                    + "," + lastFitKv + "," + lastFitTau + "," + lastFitBestTau + "," + lastFitRmseLimit
                    + "," + lastFitLowRPM + "," + lastFitHighRPM + "," + lastFitSamples + "," + calFitSource
                    + "," + lastFitDeltaRPM + "," + MODEL_MAX_POSITION_RMSE_REV
                    + "," + lastFitDynamicRmseLimit + "," + lastFitRelativeError
                    + "," + lastFitArithmetic + "," + lastFitTraceSpanS + "," + lastFitTraceMaxGapS
                    + "," + lastFitTraceMinV + "," + lastFitTraceMaxV + "," + lastFitBadSample
                    + "," + calModelRetries + "," + calRetryReason + "," + calEvidence.rejectCount
                    + "," + calEvidence.lastReject + "," + calEvidence.bestBlocks + "," + calEvidence.lastRejectedBlocks
                    + "," + calLastBlockMin + "," + calLastBlockMax
                    + "," + (calPhaseStartNs == 0 ? Double.NaN
                    : ((calEndNs != 0 ? calEndNs : now) - calPhaseStartNs) / 1e9)
                    + "," + calCorrectionError + "," + calCorrectionSlope + "," + calCorrectionV
                    + "," + lowVoltage + "," + currentDutyCap
                    + "," + shooterCalStatus + "," + calEndPhase
                    + "," + (calStartNs == 0 ? Double.NaN
                    : ((calEndNs != 0 ? calEndNs : now) - calStartNs) / 1e9)
                    + "," + lastFitComputeMs
                    + "," + lastHoldCheck.status() + "," + lastHoldCheck.baseV
                    + "," + lastHoldCheck.plateauRPM + "," + lastHoldCheck.kv
                    + "," + lastHoldCheck.batteryV + "," + lastHoldCheck.correction
                    + "," + lastHoldCheck.primitiveCandidate + "," + lastHoldCheck.decimalCandidate
                    + "," + lastHoldCheck.candidate + "," + CAL_MIN_V + "," + CAL_MAX_V
                    + "," + lastHoldCheck.headroom + "," + calMathSelfTest
                    + "," + calSelfTestPrimitiveHold + "," + calSelfTestDecimalHold
                    + "," + batteryReadId + "," + lastVoltageReadNs + "," + batteryReadFinishedNs
                    + "," + lastValidVoltageNs + "," + batteryRawSensors + "," + batteryRawSelectedV
                    + "," + batteryBeforeReadV + "," + batteryReadStatus + "," + now
                    + "," + voltageAudit.contents() + "," + lastHoldCheckNs + "," + lastHoldBatteryReadId
                    + "," + (lastHoldCheckNs != loggedHoldCheckNs ? lastHoldCheck.checks.contents() : "NONE")
                    + "," + savedLoadVoltageAudit
                    + "," + calVerifyRestarts + "," + calVerifyCorrections + "," + calVerifySettleNs / 1e9
                    + "," + calVerifyInitialHoldV + "," + calVerifyPreviousHoldV
                    + "," + driverReadiness.ready + "," + driverReadyStatus(System.nanoTime())
                    + "," + effectiveHoldingVoltage() + "," + liveWindowAppliedV + "," + liveWindowTrend
                    + "," + liveEstimatedTargetV + "," + liveCorrectionV + "," + liveTrimSteps
                    + "," + liveFirstBlockRPM + "," + liveResidual1 + "," + liveResidual2
                    + "," + liveDecayFactor + "," + liveEstimateSpan
                    + "," + shotAssist.boostV + "," + shotAssist.status + "," + shotAssist.peakDrop
                    + "," + shotAssist.deficitRPM + "," + shotAssist.extraGain
                    + "," + intakeMotorCommand + "," + gateCommandPosition
                    + "," + intakeReverseActive + "," + intakeReverseStopping + "," + intakeReverse.phase
                    + "," + INTAKE_REVERSE_SHOOTER_RPM + "," + intakeSignedRPM
                    + "," + intakeReverse.feedAllowed + "," + intakeReverse.status()
                    + "," + shakePhase + "," + shakeStatus + "," + shakeReferenceYaw
                    + "," + (shakeImuFresh(now) ? imuYaw : Double.NaN)
                    + "," + (shakeActive() && shakeImuFresh(now) && finite(shakeReferenceYaw)
                    ? headingDelta(shakeReferenceYaw, imuYaw) : shakeFinalError)
                    + "," + shakePeakExcursion + "," + (shakeStartNs == 0 ? Double.NaN
                    : ((shakeActive() ? now : shakeFinishedNs) - shakeStartNs) / 1e6)
                    + "," + jamClear.active + "," + jamClear.attempts + "," + jamClear.status
                    + "," + jamClear.failed + "," + shooterFaultReason + "\n");
            // Write the full fit-time verdict once. Keep its time/ID and
            // numeric summary on later samples without repeating a long trace.
            loggedHoldCheckNs = lastHoldCheckNs;
            voltageAudit.clear();
            // Persist phase transitions / failures immediately. Regular data
            // remains buffered (no extra flush on normal 20ms samples).
            boolean flushCalibrationEvent = !"NONE".equals(calEvent);
            calEvent = "NONE";
            liveEvent = "NONE";
            if (flushCalibrationEvent || now - logFlushNs >= 1_000_000_000L) {
                shooterLog.flush();
                logFlushNs = now;
            }
        } catch (IOException | RuntimeException e) {
            closeShooterLog();
            logName = "LOG WRITE FAILED";
        }
    }

    private void closeShooterLog() {
        voltageAudit.enabled = false;
        voltageAudit.clear();
        if (shooterLog != null) {
            try { shooterLog.close(); } catch (IOException ignored) { }
            shooterLog = null;
        }
    }

    // Separate reverse-only PI loop. All signed speeds use the FTC motor's
    // logical direction: positive is the existing forward shooting direction.
    // Never use the 2550-RPM forward model for low-speed reverse.
    private static final class IntakeReverseControl {
        enum Phase { OFF, BRAKING, WAIT_GATE, REVERSE, FAULT }
        Phase phase = Phase.OFF;
        long startNs, phaseNs, stillSinceNs, slowSinceNs;
        double integralV;
        boolean feedAllowed, reverseSpeedReady, reachedReverseSpeed;
        String fault = "";

        void begin(long now) {
            phase = Phase.BRAKING;
            startNs = phaseNs = now;
            stillSinceNs = slowSinceNs = 0;
            integralV = 0;
            feedAllowed = reverseSpeedReady = reachedReverseSpeed = false;
            fault = "";
        }
        void stop() { phase = Phase.OFF; feedAllowed = reverseSpeedReady = false; integralV = 0; }
        void fail(String why) { phase = Phase.FAULT; feedAllowed = reverseSpeedReady = false; fault = why; }
        String status() {
            switch (phase) {
                case BRAKING: return "FLYWHEEL BRAKING FOR REVERSE";
                case WAIT_GATE: return "REVERSE - WAIT FOR GATE / CURRENT";
                case REVERSE: return reverseSpeedReady ? "REVERSE RUNNING" : "RAMPING TO REVERSE RPM";
                case FAULT: return "INTAKE FAULT: " + fault;
                default: return "OFF";
            }
        }
        // Returns positive reverse VOLTAGE magnitude; caller applies minus sign.
        double step(long now, double dt, double rawSigned, double signed,
                    double target, double maxV, boolean gateBusy, boolean limited) {
            if (phase == Phase.OFF || phase == Phase.FAULT) return 0;
            if (!finite(rawSigned) || !finite(dt) || dt <= 0 || dt > 0.30
                    || !finite(target) || target < 50 || target > 500
                    || !finite(maxV) || maxV <= 0) {
                fail("INVALID SPEED / TIMING / SETTING"); return 0;
            }
            if (phase == Phase.BRAKING) {
                if (now - startNs > INTAKE_REVERSE_BRAKE_TIMEOUT_NS) {
                    fail("FLYWHEEL DID NOT STOP"); return 0;
                }
                if (finite(signed) && Math.abs(signed) <= INTAKE_REVERSE_STOP_RPM
                        && Math.abs(rawSigned) <= INTAKE_REVERSE_STOP_RPM) {
                    if (stillSinceNs == 0) stillSinceNs = now;
                    if (now - stillSinceNs >= INTAKE_REVERSE_STOP_STABLE_NS) {
                        phase = Phase.WAIT_GATE;
                        phaseNs = now;
                    }
                } else stillSinceNs = 0;
                return 0;
            }
            if (phase == Phase.WAIT_GATE) {
                if (gateBusy || limited) return 0;
                if (!finite(signed) || Math.abs(signed) > INTAKE_REVERSE_STOP_RPM
                        || Math.abs(rawSigned) > INTAKE_REVERSE_STOP_RPM) {
                    phase = Phase.BRAKING; stillSinceNs = 0; return 0;
                }
                phase = Phase.REVERSE; phaseNs = now;
            }
            if (!finite(signed)) { fail("SIGNED ENCODER WINDOW LOST"); return 0; }
            if (signed > 80 || rawSigned > 180) { fail("WRONG ROTATION DIRECTION"); return 0; }
            if (signed < -(target + 150) || rawSigned < -(target + 250)) {
                fail("REVERSE OVERSPEED"); return 0;
            }
            double speed = -signed;
            // Speed hysteresis is diagnostic / stall protection ONLY.
            // It no longer enables or disables the intake motor.
            if (reverseSpeedReady && speed < target * 0.25) reverseSpeedReady = false;
            if (speed >= target * 0.65) { reverseSpeedReady = true; reachedReverseSpeed = true; }
            if (speed < target * 0.25 || !reverseSpeedReady) {
                if (slowSinceNs == 0) slowSinceNs = now;
            } else slowSinceNs = 0;
            if ((!reachedReverseSpeed && now - phaseNs > INTAKE_REVERSE_SPIN_TIMEOUT_NS)
                    || (slowSinceNs != 0 && now - slowSinceNs > INTAKE_REVERSE_SPIN_TIMEOUT_NS)) {
                fail("REVERSE SPEED NOT REACHED"); return 0;
            }
            if (limited || gateBusy) { return 0; }
            double error = target - speed;
            // Bounded PI with anti-windup. Low-voltage, low-duty reverse only.
            double base = 0.8 + 0.003 * error;
            double candidate = base + integralV;
            if ((candidate < maxV || error < 0) && (candidate > 0 || error > 0))
                integralV = Range.clip(integralV + 0.006 * error * Math.min(dt, 0.08), -1.0, maxV);
            return Range.clip(base + integralV, 0.0, maxV);
        }
    }

    private void syncIntakeShooter() {
        // Preserve the existing 10-second intake timeout, including brake time.
        if (intakeMode != IntakeMode.OFF && intakeTimer.seconds() >= INTAKE_TIMEOUT_S) {
            intakeMode = IntakeMode.OFF;
            intakeTimedOut = true;
            intakeRequireRelease = true;
            intakeReversalPending = false;
        }
        if (shooterCalActive || calibrationBlockedThisLoop) {
            if (gamepad1.x || gamepad2.x) intakeRequireRelease = true;
            intakeMode = IntakeMode.OFF;
        }
        // Defense in depth: intake cannot take ownership of an active shooter.
        boolean requested = !shooterOn && intakeMode != IntakeMode.OFF && !shooterFault;
        if (requested && !intakeReverseActive) {
            // Disable shooting immediately. Do not reset or save calibration.
            shooterOn = false;
            resetShooterControl();
            shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            intakeReverseActive = true;
            intakeReverseStopping = false;
            intakeReverseStoppedSinceNs = 0;
            intakeReverse.begin(System.nanoTime());
            intakeSignedRPM = Double.NaN;
            intakeOverCurrentSinceNs = 0;
            shotTracking = false;
            shotTestEligible = false;
            shotStatus = "INTAKE - SHOT TEST CANCELLED";
        } else if (!requested && intakeReverseActive) {
            stopIntakeReverse();
        }
    }

    private void stopIntakeReverse() {
        shooterOn = false;
        shooterPower = requestedShooterV = 0;
        shooter.setPower(0);
        // BRAKE at zero after intake stops; A explicitly restores normal FLOAT.
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        ballPusher.setPower(0);
        intakeMotorCommand = 0;
        intakeReverseActive = false;
        intakeReverseStopping = true;
        intakeReverseStoppedSinceNs = 0;
        if (intakeReverse.phase != IntakeReverseControl.Phase.FAULT) intakeReverse.stop();
        intakeSignedRPM = Double.NaN;
        speedObserver.reset();
        modelHealth.pause();
        rpmHistoryHead = rpmHistorySize = 0;
        priorEncoderSampleNs = 0;
        filterInitialized = false;
        actualRPM = filteredRPM = fastMeasuredRPM = averageRPM = Double.NaN;
        resetReadiness();
        controlTimer.reset();
        interferenceSinceSample = true;
    }

    private void updateIntakeReverseSample(long now, long sampleStartNs, long encoderSampleNs,
                                           double elapsed, double rawTicks, int position, boolean valid, double previousPower) {
        modelDisturbance = true;
        modelHealth.pause();
        predictedRPM = Double.NaN;
        speedObserver.reset();
        if (valid) {
            if (priorEncoderSampleNs != 0) sampleGapMs = (encoderSampleNs - priorEncoderSampleNs) / 1e6;
            priorEncoderSampleNs = encoderSampleNs;
            actualRPM = Math.abs(rawTicks) * 60.0 / TICKS_PER_MOTOR_REV;
            updateRPMEstimates(encoderSampleNs, position);
            intakeSignedRPM = estimateSignedRPM(INTAKE_REVERSE_WINDOW_NS);
        } else {
            intakeSignedRPM = actualRPM = filteredRPM = fastMeasuredRPM = averageRPM = Double.NaN;
            rpmHistoryHead = rpmHistorySize = 0;
            filterInitialized = false;
        }
        updateShooterVoltage(now);
        boolean voltageValid = validShooterVoltage(shooterBatteryV) && lastValidVoltageNs != 0
                && System.nanoTime() - lastValidVoltageNs <= VOLTAGE_MAX_AGE_NS
                && shooterBatteryV >= SHOOTER_LOW_BATTERY_STOP_V;
        currentLimited = finite(shooterCurrentA) && shooterCurrentA > SHOOTER_CURRENT_SOFT_A;
        if (currentLimited) {
            if (intakeOverCurrentSinceNs == 0) intakeOverCurrentSinceNs = now;
        } else intakeOverCurrentSinceNs = 0;
        if (!valid || !voltageValid || !finite(shooterCurrentA) || shooterCurrentA < 0)
            intakeReverse.fail("ENCODER / BATTERY / CURRENT SENSOR");
        else if (intakeOverCurrentSinceNs != 0 && now - intakeOverCurrentSinceNs >= SHOOTER_CURRENT_TRIP_NS)
            intakeReverse.fail("OVER CURRENT");
        double reverseV = intakeReverse.step(now, elapsed, rawTicks * 60.0 / TICKS_PER_MOTOR_REV,
                intakeSignedRPM, INTAKE_REVERSE_SHOOTER_RPM,
                voltageValid ? Math.min(INTAKE_REVERSE_MAX_V, INTAKE_REVERSE_MAX_DUTY * shooterBatteryV) : 0,
                gatePushing || gateResetting(now), currentLimited);
        requestedShooterV = -reverseV;
        shooterPower = voltageValid ? -Range.clip(reverseV / shooterBatteryV, 0, INTAKE_REVERSE_MAX_DUTY) : 0;
        if (intakeReverse.phase == IntakeReverseControl.Phase.FAULT) {
            shooterFault = true;
            shooterFaultReason = intakeReverse.status();
            intakeMode = IntakeMode.OFF;
            intakeRequireRelease = true;
            shooterPower = requestedShooterV = 0;
        }
        long writeStart = System.nanoTime();
        sampleToCommandMs = valid ? (writeStart - encoderSampleNs) / 1e6 : Double.NaN;
        shooter.setPower(shooterPower);
        powerWriteMs = (System.nanoTime() - writeStart) / 1e6;
        shotAssist.reset(gateOpenCommandNs, "INTAKE REVERSE");
        resetReadiness();
        logShooterSample(now, sampleStartNs, encoderSampleNs, elapsed, rawTicks,
                position, valid, previousPower, voltageValid);
        if (shooterFault) stopIntakeReverse();
    }

    private void updateIntakeAndServos() {
        updateGate(System.nanoTime());
        // Intake does NOT wait for the flywheel to stop or reach reverse RPM.
        // Keep the existing independent gate, current, and fault interlocks.
        double requestedIntakePower = !shooterOn && intakeReverseActive
                && !currentLimited && !shooterFault && !gatePushing && !gateResetting(System.nanoTime())
                && intakeMode == IntakeMode.FORWARD ? 1.0 : 0.0;
        ballPusher.setPower(requestedIntakePower);
        intakeMotorCommand = requestedIntakePower;
        // CSV records actual intake permission, not reverse RPM readiness.
        intakeReverse.feedAllowed = requestedIntakePower != 0.0;
    }

    private boolean gateResetting(long now) {
        return !gatePushing && gateClosedCommandNs != 0
                && now - gateClosedCommandNs < GATE_RESET_MS * 1_000_000L;
    }

    // Original fixed gate pulse/reset. No lift, pre-shot or adjustment.
    // A Y press during intake or shake is ignored, not queued.
    private void updateGate(long now) {
        boolean held = gateRequested();
        boolean pressed = held && !gateYWasHeld && !shakeActive()
                && !jamClear.active && !jamClear.failed
                && !intakeReverseActive && !intakeReverseStopping
                && (shooterOn || !(gamepad1.x || gamepad2.x));
        shakeYBlocked = held && (shakeActive() || shakeYBlocked);
        gateYWasHeld = held;
        if (gatePushing) {
            if (now - gateOpenCommandNs >= GATE_OPEN_MS * 1_000_000L) {
                commandGatePosition(GATE_CLOSED);
                gateClosedCommandNs = System.nanoTime();
                lastGatePulseMs = (gateClosedCommandNs - gateOpenCommandNs) / 1e6;
                gatePushing = false;
                interferenceSinceSample = true;
            }
            return;
        }
        if (gateResetting(now)) return;
        if (pressed) {
            commandGatePosition(gateOpenPosition());
            gateOpenCommandNs = System.nanoTime();
            gatePushing = true;
            interferenceSinceSample = true;
        } else commandGatePosition(GATE_CLOSED);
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
        // Keep existing stick-button precision modes; R2 overrides both below.
        precisionDrive = gamepad1.left_stick_button || gamepad2.left_stick_button;
        precisionTurn = gamepad1.right_stick_button || gamepad2.right_stick_button;

        long now = System.nanoTime();
        readImu(now);
        boolean movingManually = p1 > DRIVE_DEADBAND || p2 > DRIVE_DEADBAND;
        boolean aimHeld = gamepad1.dpad_right || gamepad2.dpad_right;
        if (movingManually) lastManualMotionNs = now;

        if (updateShakeDrive(now, movingManually, aimHeld)) return;

        if (!aimHeld) {
            if (aimWasHeld || aimPhase != AimPhase.IDLE) cancelAim(now);
            aimNeedsRelease = false;
            aimWasHeld = false;
            aimPhase = AimPhase.IDLE;
            aimStatus = "MANUAL";
            lockedHive = null;
        } else if (movingManually || gatePushing || gateRequested()) {
            aimNeedsRelease = true;
            cancelAim(now);
            aimStatus = movingManually ? "MANUAL OVERRIDE" : "GATE REQUEST";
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
            boolean r2Precision = gamepad1.right_trigger > 0.10 || gamepad2.right_trigger > 0.10;
            applyDrive(forward, strafe, turn, r2Precision);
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

    private boolean updateShakeDrive(long now, boolean movingManually, boolean aimHeld) {
        // L2 owns the drivetrain only during an accepted, bounded shake.
        // Joysticks always win; a shake cannot start while the gate is busy.
        boolean shakeHeld = shakeRequested();
        boolean shakePressed = shakeHeld && !shakeWasHeld;
        shakeWasHeld = shakeHeld;
        if (shakeActive()) {
            if (movingManually) {
                finishShake("CANCELLED - MANUAL / RE-AIM", now);
            } else {
                aimNeedsRelease = aimHeld;
                aimWasHeld = false;
                lastManualMotionNs = now;
                runShake(now);
                updateVision(now, false);
                return true;
            }
        } else if (shakePressed) {
            shakeFinalError = Double.NaN;
            if (movingManually) {
                shakeStatus = "CENTER STICKS - PRESS L2 AGAIN";
            } else if (gateRequested() || gatePushing || gateResetting(now)) {
                shakeStatus = "GATE BUSY - PRESS L2 AGAIN";
            } else if (!shakeImuFresh(now)) {
                shakeStatus = "IMU UNAVAILABLE - NO SHAKE";
            } else if (aimPhase == AimPhase.TURN_STEP || aimPhase == AimPhase.STEP_SETTLE) {
                shakeStatus = "AIM BUSY - PRESS L2 AGAIN";
            } else {
                // Cancel vision steering and preserve the original zero-power
                // mode. A still robot can shake even with aim held at DONE.
                cancelAim(now);
                aimNeedsRelease = aimHeld;
                aimWasHeld = false;
                lockedHive = null;
                aimStatus = "SHAKE - HEADING CONTROL";
                lastManualMotionNs = now;
                beginShake(now);
                updateVision(now, false);
                return true;
            }
        }

        return false;
    }

    private boolean shakeRequested() {
        return gamepad1.left_trigger > SHAKE_TRIGGER_THRESHOLD
                || gamepad2.left_trigger > SHAKE_TRIGGER_THRESHOLD;
    }

    private boolean shakeActive() {
        return shakePhase != ShakePhase.IDLE;
    }

    private boolean shakeInterfering(long now) {
        return shakeActive() || (!shooterCalActive && shakeRequested() && !shakeWasHeld)
                || (shakeFinishedNs != 0 && now - shakeFinishedNs < SHAKE_DISTURBANCE_NS);
    }

    private boolean shakeImuFresh(long now) {
        return imuValid && imuReadNs != 0 && now >= imuReadNs
                && now - imuReadNs <= IMU_MAX_AGE_NS && finite(imuYaw) && finite(imuRate);
    }

    private void beginShake(long now) {
        precisionDrive = precisionTurn = false;
        applyDrive(0, 0, 0);
        enableAimBrake();
        shakePhase = ShakePhase.CAPTURE;
        shakeStartNs = shakePhaseStartNs = now;
        shakeStableSinceNs = shakeLastImuNs = 0;
        shakeReferenceYaw = shakeFinalError = Double.NaN;
        shakePhaseOriginYaw = Double.NaN;
        shakePeakExcursion = 0;
        shakeIncomplete = false;
        shakeStatus = "SHAKE: CAPTURING IMU HEADING";
        interferenceSinceSample = true;
        clearPoseWindow();
    }

    private void startShakePhase(ShakePhase phase, long now) {
        shakePhase = phase;
        shakePhaseStartNs = now;
        shakePhaseOriginYaw = imuYaw;
        shakeStableSinceNs = 0;
        shakeLastImuNs = 0;
        shakeStatus = phase == ShakePhase.RIGHT ? "SHAKE: RIGHT"
                : phase == ShakePhase.LEFT ? "SHAKE: LEFT" : "SHAKE: RETURNING";
    }

    // Only newly received IMU samples can advance the stability timer.
    private boolean shakeStable(long minimumNs, boolean inBand) {
        if (!inBand) {
            shakeStableSinceNs = 0;
            return false;
        }
        if (imuReadNs == shakeLastImuNs) return false;
        shakeLastImuNs = imuReadNs;
        if (shakeStableSinceNs == 0) shakeStableSinceNs = imuReadNs;
        return imuReadNs - shakeStableSinceNs >= minimumNs;
    }

    // Called each drive loop; no sleeping and no separate IMU sampling thread.
    private void runShake(long now) {
        precisionDrive = precisionTurn = false;
        if (!shakeImuFresh(now)) {
            finishShake("IMU LOST - STOP / RE-AIM", now);
            return;
        }
        if (now - shakeStartNs >= SHAKE_SESSION_TIMEOUT_NS) {
            finishShake("SHAKE TIMEOUT - RE-AIM", now);
            return;
        }
        if (shakePhase == ShakePhase.CAPTURE) {
            applyDrive(0, 0, 0);
            if (now - shakePhaseStartNs >= SHAKE_CAPTURE_TIMEOUT_NS) {
                finishShake("NOT STILL - PRESS L2 AGAIN", now);
                return;
            }
            // Capture a fresh, settled heading AFTER braking, before moving.
            if (imuReadNs >= shakeStartNs
                    && shakeStable(SHAKE_CAPTURE_STABLE_NS,
                    Math.abs(imuRate) <= SHAKE_STILL_RATE_DEG_S)) {
                shakeReferenceYaw = imuYaw;
                startShakePhase(ShakePhase.LEFT, now);
            } else return;
        }

        double offset = headingDelta(imuYaw, shakeReferenceYaw);
        shakePeakExcursion = Math.max(shakePeakExcursion, Math.abs(offset));
        if (Math.abs(offset) > SHAKE_MAX_EXCURSION_DEG) {
            finishShake("SHAKE ANGLE LIMIT - RE-AIM", now);
            return;
        }

        if (shakePhase == ShakePhase.RIGHT || shakePhase == ShakePhase.LEFT) {
            double direction = shakePhase == ShakePhase.RIGHT ? -1.0 : 1.0;
            double progress = direction * headingDelta(imuYaw, shakePhaseOriginYaw);
            // Allow normal inertia immediately after reversing, but stop if
            // the robot is clearly rotating opposite to the intended command.
            if (now - shakePhaseStartNs > 150_000_000L && progress < -2.0) {
                finishShake("IMU WRONG DIRECTION - RE-AIM", now);
                return;
            }
            if (now - shakePhaseStartNs >= SHAKE_SWEEP_TIMEOUT_NS) {
                shakeIncomplete = true; // Return if heading remains reliable.
                startShakePhase(ShakePhase.RETURN, now);
            } else if (direction * offset >= SHAKE_ANGLE_DEG - SHAKE_SWEEP_TOLERANCE_DEG) {
                startShakePhase(shakePhase == ShakePhase.LEFT
                        ? ShakePhase.RIGHT : ShakePhase.RETURN, now);
            }
        }
        if (shakePhase == ShakePhase.RIGHT || shakePhase == ShakePhase.LEFT) {
            // An intentionally quick reversal helps seat the ball.
            // Positive manual turn = right; positive IMU yaw = left.
            double direction = shakePhase == ShakePhase.RIGHT ? -1.0 : 1.0;
            applyDrive(0, 0, AIM_TURN_SIGN * direction * SHAKE_SWEEP_POWER);
            return;
        }

        if (shakePhase == ShakePhase.RETURN) {
            double error = headingDelta(shakeReferenceYaw, imuYaw);
            if (now - shakePhaseStartNs >= SHAKE_RETURN_TIMEOUT_NS) {
                finishShake("RETURN TIMEOUT - RE-AIM", now);
                return;
            }
            boolean inBand = Math.abs(error) <= SHAKE_RETURN_TOLERANCE_DEG;
            if (shakeStable(SHAKE_RETURN_STABLE_NS,
                    inBand && Math.abs(imuRate) <= SHAKE_STILL_RATE_DEG_S)) {
                finishShake(shakeIncomplete ? "HEADING RESTORED - SHAKE INCOMPLETE"
                        : "SHAKE DONE - HEADING RESTORED", now);
                return;
            }
            // Brake inside the tolerance; do not chase gyro noise. If it
            // drifts outside, use a bounded, rate-damped correction either way.
            double direction = Math.signum(error);
            double alongRate = direction * imuRate;
            double stopLead = Math.min(1.0, Math.max(0, alongRate) * SHAKE_RETURN_COAST_S);
            if (inBand || Math.abs(error) <= SHAKE_RETURN_TOLERANCE_DEG + stopLead) {
                applyDrive(0, 0, 0);
            } else {
                double power = Range.clip(SHAKE_RETURN_KP * Math.abs(error)
                        - SHAKE_RETURN_KD * alongRate, SHAKE_RETURN_MIN_POWER, SHAKE_RETURN_MAX_POWER);
                applyDrive(0, 0, AIM_TURN_SIGN * direction * power);
            }
        }
    }

    private void finishShake(String result, long now) {
        applyDrive(0, 0, 0);
        restoreDriveZeroBehavior();
        shakeFinalError = shakeImuFresh(now) && finite(shakeReferenceYaw)
                ? headingDelta(shakeReferenceYaw, imuYaw) : Double.NaN;
        shakePhase = ShakePhase.IDLE;
        shakeFinishedNs = now;
        shakeStatus = result;
        aimStatus = "SHAKE FINISHED - CHECK AIM";
        settleEndNs = now + AIM_SETTLE_NS;
        lastManualMotionNs = now;
        interferenceSinceSample = true;
        clearPoseWindow();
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
        applyDrive(forward, strafe, turn, false);
    }

    private void applyDrive(double forward, double strafe, double turn, boolean r2Precision) {
        double ds = !r2Precision && precisionDrive ? PRECISION_SPEED : NORMAL_SPEED;
        double ts = !r2Precision && precisionTurn ? PRECISION_SPEED : NORMAL_SPEED;
        // Apply each gain only to the longitudinal component, before shared
        // normalization so no motor exceeds +/-1 and wheel ratios are preserved.
        double fl = forward * ds * FRONT_LEFT_FORWARD_GAIN + turn * ts + strafe * ds;
        double bl = forward * ds * BACK_LEFT_FORWARD_GAIN + turn * ts - strafe * ds;
        double fr = forward * ds * FRONT_RIGHT_FORWARD_GAIN - turn * ts - strafe * ds;
        double br = forward * ds * BACK_RIGHT_FORWARD_GAIN - turn * ts + strafe * ds;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(bl)),
                Math.max(Math.abs(fr), Math.abs(br))));
        // Scale AFTER normalization so R2 caps every wheel at 25%, even
        // during combined translation and rotation.
        if (r2Precision) max /= PRECISION_SPEED;
        frontLeft.setPower(fl / max);
        backLeft.setPower(bl / max);
        frontRight.setPower(fr / max);
        backRight.setPower(br / max);
    }

    // Never start camera just to calibrate the empty shooter. If an alliance
    // was already chosen and the portal exists, leave it alone until SDK stop.
    private void maybeInitializeVisionInInit() {
        if (cameraInitAttempted) return;
        if (shooterCalArmed || recoveredModelArmed) {
            cameraStatus = "OFF - SHOOTER CALIBRATION";
            return;
        }
        if (alliance == Alliance.NOT_SELECTED) {
            cameraStatus = "OFF - SELECT ALLIANCE";
            return;
        }
        cameraInitAttempted = true;
        initializeVision();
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
                if (visionPortal == null || aprilTags == null) {
                    calibrationStatus = "CAMERA OFF - USE VISION INIT";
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

        boolean flowerSettled = lastFlowerMoveNs == 0
                || now - lastFlowerMoveNs >= AIM_SETTLE_NS;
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
        double volts = lastValidVoltageNs != 0
                && System.nanoTime() - lastValidVoltageNs <= VOLTAGE_MAX_AGE_NS
                ? shooterBatteryV : Double.NaN;
        double amps = detailsPage ? shooterCurrentA : Double.NaN;
        long displayNowNs = System.nanoTime();
        updateDriverReadiness(displayNowNs);
        String reason = driverReadyStatus(displayNowNs);
        String stateColor = "READY TO SHOOT".equals(reason) ? "#51DF99"
                : shooterFault ? "#FF5964" : (shooterOn || intakeReverseActive) ? "#FFD166" : "#9BA9BB";
        String batteryState = Double.isNaN(volts) ? "N/A"
                : volts < CRITICAL_BATTERY_V ? "CRITICAL"
                  : volts < LOW_BATTERY_V ? "LOW" : "OK";
        String batteryColor = Double.isNaN(volts) ? "#9BA9BB"
                : volts < CRITICAL_BATTERY_V ? "#FF5964"
                  : volts < LOW_BATTERY_V ? "#FFD166" : "#51DF99";

        telemetry.clearAll();
        // The two critical driver lines come FIRST, with larger HTML text.
        telemetry.addLine(color("<big><big><b>" + reason + "</b></big></big>", stateColor));
        // 200 ms count-based measured RPM, never the target/model prediction.
        double displayRPM = driverSampleFresh(displayNowNs)
                ? (intakeReverseActive ? intakeSignedRPM : estimateRPM(RPM_DISPLAY_NS)) : Double.NaN;
        String measText = finite(displayRPM) ? String.format(Locale.US, "%.0f", displayRPM) : "--";
        telemetry.addLine(color("<big><big><b>MEAS <big>" + measText
                + "</big> RPM</b></big></big>", stateColor));
        telemetry.addLine(mono(String.format(Locale.US, "TARGET %.0f | AVG %s",
                intakeReverseActive ? -INTAKE_REVERSE_SHOOTER_RPM : targetRPM,
                finite(averageRPM) ? String.format(Locale.US, "%.0f", intakeReverseActive ? intakeSignedRPM : averageRPM) : "--")));
        telemetry.addLine(color("<b>25879 | " + alliance + "</b> " + CAL_BUILD, "#55BBFF"));
        telemetry.addLine(color("L2 | " + shakeStatus + (finite(shakeFinalError) && !shakeActive()
                        ? String.format(Locale.US, " | err %+.1f deg", shakeFinalError) : ""),
                shakeActive() ? "#FFD166" : shakeStatus.contains("RESTORED") ? "#51DF99" : "#55BBFF"));
        if (shooterFault) telemetry.addLine(color(shooterFaultReason, "#FF5964"));
        if (jamClear.attempts > 0) telemetry.addLine(color("JAM " + jamClear.attempts
                + " | " + jamClear.status, jamClear.failed ? "#FF5964" : "#FFD166"));
        telemetry.addLine(color("SHOOTER STORAGE: " + shooterStorageStatus,
                shooterModelSaved ? "#51DF99" : "#FFD166"));
        if (shooterCalActive) {
            telemetry.addLine(modelStatus);
            telemetry.addLine(shooterCalStatus);
            telemetry.addLine(String.format(Locale.US, "CAL %s %.3f V | %s RPM | blocks %d/3",
                    calPhase, calPhase == CalPhase.MODEL_LOW ? lowVoltage : calVoltage, finite(calMeasuredRPM) ? String.format(Locale.US, "%.1f", calMeasuredRPM) : "--",
                    calEvidence.blocks));
            telemetry.addLine(calEvidence.status + " | A CANCELS | keep clear");
            if (calVerifyRestarts > 0) telemetry.addLine(String.format(Locale.US,
                    "VERIFY: %d restart | %d trims | settle %.1fs",
                    calVerifyRestarts, calVerifyCorrections, calVerifySettleNs / 1e9));
            if (calModelRetries > 0) telemetry.addLine("Retry " + calModelRetries + "/"
                    + CAL_MAX_MODEL_RETRIES + ": " + calRetryReason);
            telemetry.addLine(String.format(Locale.US,
                    "CAL %.0f/240s | battery %.3f V (min %.1f) | current %.2f A",
                    Math.max(0, (System.nanoTime() - calStartNs) / 1e9),
                    shooterBatteryV, CAL_EVIDENCE_MIN_BATTERY_V, shooterCurrentA));
        } else if (!shooterOn || detailsPage) {
            telemetry.addLine(shooterCalStatus);
        }
        if (shooterOn && !shooterCalActive) telemetry.addLine("MODEL HEALTH: "
                + modelHealth.status(!shooterFault, modelVerified, modelDisturbance, timingSlow));
        addVisionTelemetry(detailsPage);
        telemetry.addLine("INTAKE " + intakeStatusText() + " " + intakeCountdownText()
                + " | GATE " + (gatePushing ? "OPEN"
                : gateResetting(System.nanoTime()) ? "RESET"
                  : intakeReverseActive ? "CLOSED - INTAKE" : gateRequested() ? "RELEASE Y" : "READY")
                + " | STICK " + status(stickOpen, "OPEN", "CLOSED"));
        telemetry.addLine(color("FLOWERS: " + flowerStatus,
                flowerServosReady ? "#51DF99" : "#FF5964"));
        telemetry.addLine("B: BOTH UP/DOWN | LB+B: STICK");
        telemetry.addLine(mono(String.format(Locale.US, "PWR %.0f%% | BAT %sV ",
                shooterPower * 100, fmt(volts, 1))) + color(batteryState, batteryColor));
        if (detailsPage) {
            telemetry.addLine("CAL BUILD: " + CAL_BUILD);
            telemetry.addLine("CAL MATH SELF-TEST: " + calMathSelfTest);
            if (!"NOT ATTEMPTED".equals(lastHoldCheck.failure)) {
                telemetry.addLine("HOLD: " + lastHoldCheck.status());
                telemetry.addLine(String.format(Locale.US,
                        "Hold %.5fV | old %.5fV | headroom %.3fV",
                        lastHoldCheck.candidate, lastHoldCheck.primitiveCandidate, lastHoldCheck.headroom));
            }
            if (!lastFitStatus.equals("NOT ATTEMPTED")) {
                telemetry.addLine("FIT: " + calFitSource + " | " + lastFitStatus);
                telemetry.addLine(String.format(Locale.US,
                        "Trial Kv %.6f | tau %.3fs | best tau %.3fs", lastFitKv, lastFitTau, lastFitBestTau));
                telemetry.addLine(String.format(Locale.US,
                        "RMSE %.4f rev | abs %.4f | dynamic %.4f | N %d",
                        modelFitRmse, MODEL_MAX_POSITION_RMSE_REV, lastFitDynamicRmseLimit, lastFitSamples));
                telemetry.addLine(String.format(Locale.US,
                        "Step %.1f -> %.1f RPM | %s", lastFitLowRPM, lastFitHighRPM, lastFitArithmetic));
                telemetry.addLine(String.format(Locale.US,
                        "Trace %.3fs | max gap %.3fs | bad sample %d",
                        lastFitTraceSpanS, lastFitTraceMaxGapS, lastFitBadSample));
            }
            telemetry.addLine(mono(String.format(Locale.US, "Estimate %.1f | measured fast %s | %sA",
                    filteredRPM, fmt(fastMeasuredRPM, 1), fmt(amps, 1))));
            telemetry.addLine(mono("RAW SDK RPM " + fmt(actualRPM, 1)));
            telemetry.addLine(String.format(Locale.US, "Recovery %d/5 | LB+UP faster / DOWN gentler",
                    recoveryStrength));
            telemetry.addLine(String.format(Locale.US, "Model %s | tau %.3fs | slope %.5f V/RPM",
                    modelTrial ? "TRIAL" : modelVerified ? "VERIFIED" : "FALLBACK",
                    modelTrial ? trialTau : modelTau, modelTrial ? trialKv : modelKv));
            telemetry.addLine(String.format(Locale.US, "Predicted %.1f | gain %.5f | %s",
                    predictedRPM, modelGainV, currentLimited || currentDutyCap < 0.99 ? "CURRENT LIMIT" : "NORMAL"));
            if (!modelVerified || modelHealth.latched)
                telemetry.addLine("P+FF fallback: STOP, INIT, LB, START, A to learn model");
            telemetry.addLine(String.format(Locale.US, "Timing gap %sms | count read %sms | sample->cmd %sms",
                    fmt(sampleGapMs, 1), fmt(encoderReadMs, 1), fmt(sampleToCommandMs, 1)));
            telemetry.addLine(String.format(Locale.US, "Cmd write %sms | assumed delay %.0fms | NIS %s",
                    fmt(powerWriteMs, 1), MODEL_PREDICT_DELAY_S * 1000, fmt(speedObserver.quietNis, 2)));
            telemetry.addLine(String.format(Locale.US, "Quiet bias %s ticks | mean NIS %s | bad %ss",
                    fmt(modelHealth.meanError, 2), fmt(modelHealth.meanNis, 2), fmt(modelHealth.badSeconds, 1)));
            telemetry.addLine(mono(String.format(Locale.US, "Hold %.3fV@2550 | FF %.3fV | Cmd %.3fV",
                    holdingVoltage, feedforwardVoltage(), requestedShooterV)));
            telemetry.addLine(mono(String.format(Locale.US, "Hold trim %+.3fV | updates %d | %s",
                    liveTrimV, liveTrimSteps, liveStatus)));
            if (finite(liveEstimatedTargetV)) telemetry.addLine(mono(String.format(Locale.US,
                    "Estimated target V %.3f | applied %.3f | trend %+.1f RPM/s",
                    liveEstimatedTargetV, liveWindowAppliedV, liveWindowTrend)));
            if (finite(liveMeasuredRPM)) telemetry.addLine(String.format(Locale.US,
                    "Last accepted count-block RPM: %.1f", liveMeasuredRPM));
            telemetry.addLine(mono(String.format(Locale.US, "Shot assist +%.3fV | %s",
                    shotAssist.boostV, shotAssist.status)));
            if (!shotStatus.equals("--")) {
                telemetry.addLine(mono(String.format(Locale.US,
                        "Gate shot min %.0f max %.0f OS %+.0f | %s",
                        shotMinRPM, shotMaxRPM, Math.max(0, shotMaxRPM - shotTargetRPM), shotStatus)));
                if (finite(shotTimeMs)) telemetry.addLine(String.format(Locale.US,
                        "Stable recovery after gate close: %.0f ms", shotTimeMs));
                telemetry.addLine(String.format(Locale.US, "Count-measured dip %.0f / overshoot %.0f RPM",
                        Math.max(0, shotTargetRPM - shotMeasuredMinRPM),
                        Math.max(0, shotMeasuredMaxRPM - shotTargetRPM)));
            }
            if (modelVerified) {
                int i = recoveryStrength - 1;
                telemetry.addLine("TEST: stay still, wait READY, Y once; do 3 balls/level");
                telemetry.addLine(testShots[i] == 0 ? "Level " + recoveryStrength + ": 0/3 scored"
                        : String.format(Locale.US, "Level %d: %d shots | avg %.0fms | peak +%.0f RPM | timeouts %d",
                        recoveryStrength, testShots[i], testRecoverySum[i] / testShots[i],
                        testPeakOvershoot[i], testTimeouts[i]));
                int best = recommendedLevel();
                telemetry.addLine(best == 0 ? "BEST: need 3 clean, low-overshoot shots"
                        : "BEST TESTED LEVEL: " + best + " (<=40 RPM peak, no timeout)");
            }
            telemetry.addLine("CSV: " + logName);
            telemetry.addLine(mono(String.format(Locale.US,
                    "Driver ready: +/-%.0f avg, +/-%.0f fast | %dms",
                    DRIVER_READY_ENTER_AVG_RPM, DRIVER_READY_ENTER_FAST_RPM, DRIVER_READY_ENTER_NS / 1_000_000L)));
            telemetry.addLine(mono(String.format(Locale.US,
                    "Hold ready: +/-%.0f avg, +/-%.0f fast | %dms",
                    DRIVER_READY_EXIT_AVG_RPM, DRIVER_READY_EXIT_FAST_RPM, DRIVER_READY_EXIT_NS / 1_000_000L)));
            telemetry.addLine("Strict shot-score readiness: " + rpmWaitReason());
            telemetry.addLine(mono(String.format(Locale.US, "Gate fixed %.3f | %d ms pulse",
                    gateOpenPosition(), GATE_OPEN_MS)));
            telemetry.addLine(mono(String.format(Locale.US,
                    "Reverse target %.0f | signed RPM %.0f | intake cmd %+.0f",
                    -INTAKE_REVERSE_SHOOTER_RPM, intakeSignedRPM, intakeMotorCommand)));
            if (finite(lastGatePulseMs)) telemetry.addLine(String.format(Locale.US,
                    "Last commanded gate pulse: %.0f ms", lastGatePulseMs));
            telemetry.addLine(mono(String.format(Locale.US,
                    "Drive gains FL %.2f BL %.2f FR %.2f BR %.2f",
                    FRONT_LEFT_FORWARD_GAIN, BACK_LEFT_FORWARD_GAIN,
                    FRONT_RIGHT_FORWARD_GAIN, BACK_RIGHT_FORWARD_GAIN)));
            telemetry.addLine(String.format(Locale.US,
                    "SHAKE %s | yaw %+.2f | reference %+.2f | peak %.1f deg",
                    shakePhase, imuYaw, shakeReferenceYaw, shakePeakExcursion));
            telemetry.addLine("GP" + driveController + " | L2 shake | R2 25% | X intake + reverse");
        }
        telemetry.addLine("BACK: " + (detailsPage ? "MATCH" : "DETAILS") + " | Y: ONE SHOT");
        telemetry.update();
    }

    private String intakeStatusText() {
        if (shooterOn) return "DISABLED - SHOOTER ON";
        if (intakeRequireRelease && !intakeTimedOut && !shooterFault) return "RELEASE X";
        if (intakeTimedOut) return "AUTO OFF (10s)";
        if (shooterFault && (gamepad1.x || gamepad2.x)) return "BLOCKED - SHOOTER FAULT";
        if (intakeReverseActive && currentLimited) return "PAUSED - CURRENT LIMIT";
        if (intakeReverseActive && (gatePushing || gateResetting(System.nanoTime())))
            return "PAUSED - GATE RESET";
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

    private void stopAllMotors() {
        stopMotorSafely(shooter, "shooter");
        stopMotorSafely(ballPusher, "ballPusher");
        stopMotorSafely(frontLeft, "frontLeft");
        stopMotorSafely(backLeft, "backLeft");
        stopMotorSafely(frontRight, "frontRight");
        stopMotorSafely(backRight, "backRight");
    }

    private void stopMotorSafely(DcMotor motor, String name) {
        if (motor == null) return;
        try { motor.setPower(0); }
        catch (RuntimeException e) { android.util.Log.e("FTC25879", "STOP: " + name, e); }
    }
}
