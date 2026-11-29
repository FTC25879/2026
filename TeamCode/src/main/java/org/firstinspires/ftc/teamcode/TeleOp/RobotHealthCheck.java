package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.*;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import java.util.*;

@TeleOp(name = "Robot Health Check", group = "Diagnostics")
public class RobotHealthCheck extends LinearOpMode {
    // EDIT THESE TO MATCH YOUR COMPETITION ROBOT.
    private static final int EXPECTED_HUBS = 2;
    private static final int MIN_MOTORS = 6; // four drive + shooter + at least one intake
    private static final int MIN_SERVOS = 2;
    private static final String[] REQUIRED_MOTORS = {"shooter"};
    // Every configured motor/encoder port must show movement unless explicitly exempted.
    // Put only ports that physically have NO encoder cable in NO_ENCODER.
    private static final boolean REQUIRE_ALL_ENCODERS = true;
    private static final String[] REQUIRED_ENCODERS = {"shooter"};
    private static final String[] NO_ENCODER = {};
    private static final String[] REQUIRED_SERVOS = {}; // exact positional servo names
    private static final String[] REQUIRED_SENSORS = {}; // exact configured sensor names
    private static final boolean REQUIRE_IMU = false; // true if used in match code
    private static final boolean REQUIRE_CAMERA = true; // require a valid pose for the camera test
    private static final boolean TEST_CAMERA = true;
    private static final RevHubOrientationOnRobot.LogoFacingDirection LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    private static final RevHubOrientationOnRobot.UsbFacingDirection USB =
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
    private static final double BATTERY_WARNING = 12.0; // team policy, not a FIRST rule
    private static final double BATTERY_LOW = 11.5;
    private static final long ENCODER_TICKS = 8;

    // OFF by default. Enable only for supervised tests on a secured robot.
    // Do NOT whitelist a passive odometry port or a mechanism that cannot safely move.
    private static final boolean ALLOW_POWERED_TEST = false;
    private static final String[] PULSE_WHITELIST = {}; // exact configured names
    private static final double PULSE_POWER = 0.15;
    private static final long PULSE_MS = 150;
    private static final double PULSE_CURRENT_LIMIT_A = 3.0; // advisory software cutoff

    private final List<MotorCheck> motors = new ArrayList<>();
    private final List<LynxModule> hubs = new ArrayList<>();
    private final List<String> setupIssues = new ArrayList<>();
    private final List<SensorCheck> sensors = new ArrayList<>();
    private final Map<LynxModule,LynxModule.BulkCachingMode> oldCache = new HashMap<>();
    private IMU imu;
    private boolean imuInitialized, imuBaseline, imuMoved;
    private double initialYaw;
    private VisionPortal portal;
    private AprilTagProcessor tags;
    private boolean sawTag, sawValidPose;
    private String cameraStatus = "not configured";
    private int selected = 0;
    private int servoCount;
    private final List<String> servoNames = new ArrayList<>();

    private interface Reader { double read(); }
    private static class SensorCheck {
        String name; Reader reader; double threshold, baseline; boolean hasBaseline, changed;
        SensorCheck(String n, Reader r, double t) { name=n; reader=r; threshold=t; }
    }
    private static class MotorCheck {
        DcMotorEx motor; String name; boolean required, baselineSet, moved, readOk;
        int baseline, position; long excursion; double amps, velocity;
        String pulse = "NOT TESTED";
        MotorCheck(DcMotorEx m, String n, boolean r) { motor=m; name=n; required=r; }
        void sample() {
            position=motor.getCurrentPosition();
            velocity=motor.getVelocity();
            amps=motor.getCurrent(CurrentUnit.AMPS);
            readOk=finite(velocity) && finite(amps) && amps>=0;
            if (!baselineSet && readOk) { baseline=position; baselineSet=true; }
            if (baselineSet && readOk) {
                excursion=Math.max(excursion,Math.abs((long)position-baseline));
                if (excursion>=ENCODER_TICKS) moved=true;
            }
        }
    }
    private static boolean finite(double x) { return !Double.isNaN(x) && !Double.isInfinite(x); }
    private boolean named(HardwareDevice d, String[] names) {
        for (String n:names) if (hardwareMap.getNamesOf(d).contains(n)) return true;
        return false;
    }
    private String name(HardwareDevice d) {
        Set<String> names=hardwareMap.getNamesOf(d);
        return names.isEmpty()?d.getDeviceName():new TreeSet<>(names).first();
    }
    private <T extends HardwareDevice> List<T> discover(Class<T> type) {
        try { return hardwareMap.getAll(type); }
        catch (RuntimeException e) {
            setupIssues.add(type.getSimpleName()+" discovery failed: "+e.getClass().getSimpleName());
            return Collections.emptyList();
        }
    }
    private <T extends HardwareDevice> void require(Class<T> type, String[] names) {
        for (String n:names) {
            try { hardwareMap.get(type,n); }
            catch (RuntimeException e) { setupIssues.add("Missing/unavailable: "+n); }
        }
    }
    private void setup() {
        hubs.addAll(discover(LynxModule.class));
        if(hubs.size()!=EXPECTED_HUBS) setupIssues.add("Expected "+EXPECTED_HUBS+" hubs; found "+hubs.size());
        for(LynxModule h:hubs) {
            try { oldCache.put(h,h.getBulkCachingMode()); h.setBulkCachingMode(LynxModule.BulkCachingMode.OFF); }
            catch(RuntimeException e) { setupIssues.add("Hub cache setup failed"); }
        }
        require(DcMotorEx.class,REQUIRED_MOTORS);
        require(DcMotorEx.class,REQUIRED_ENCODERS);
        require(Servo.class,REQUIRED_SERVOS);
        require(HardwareDevice.class,REQUIRED_SENSORS);
        for(DcMotorEx m:discover(DcMotorEx.class)) {
            motors.add(new MotorCheck(m,name(m),named(m,REQUIRED_ENCODERS)
                    || (REQUIRE_ALL_ENCODERS && !named(m,NO_ENCODER))));
        }
        Collections.sort(motors,(a,b)->a.name.compareTo(b.name));
        if(motors.size()<MIN_MOTORS) setupIssues.add("Too few motor/encoder ports: "+motors.size());
        for(Servo s:discover(Servo.class)) { servoCount++; servoNames.add(name(s)); }
        for(CRServo s:discover(CRServo.class)) { servoCount++; servoNames.add(name(s)+" (CR)"); }
        if(servoCount<MIN_SERVOS) setupIssues.add("Too few servos: "+servoCount);

        List<IMU> imus=discover(IMU.class);
        if(!imus.isEmpty()) {
            try {
                imu=imus.get(0);
                imuInitialized=imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(LOGO,USB)));
                if(!imuInitialized) setupIssues.add("IMU initialization failed");
            } catch(RuntimeException e) { setupIssues.add("IMU initialization error"); }
        } else if(REQUIRE_IMU) setupIssues.add("Required IMU missing");

        for(DistanceSensor d:discover(DistanceSensor.class))
            sensors.add(new SensorCheck(name(d)+" distance cm",()->d.getDistance(DistanceUnit.CM),2));
        for(TouchSensor d:discover(TouchSensor.class))
            sensors.add(new SensorCheck(name(d)+" touch",()->d.isPressed()?1:0,1));
        for(ColorSensor d:discover(ColorSensor.class))
            sensors.add(new SensorCheck(name(d)+" color alpha",()->d.alpha(),5));
        for(AnalogInput d:discover(AnalogInput.class))
            sensors.add(new SensorCheck(name(d)+" analog V",()->d.getVoltage(),0.05));
        for(DigitalChannel d:discover(DigitalChannel.class)) {
            try {
                if(d.getMode()==DigitalChannel.Mode.INPUT)
                    sensors.add(new SensorCheck(name(d)+" digital",()->d.getState()?1:0,1));
            } catch(RuntimeException e) { setupIssues.add("Digital channel read failed: "+name(d)); }
        }
        List<WebcamName> webcams=discover(WebcamName.class);
        if(webcams.isEmpty()) {
            if(REQUIRE_CAMERA) setupIssues.add("Required webcam missing");
        } else if(TEST_CAMERA) {
            try {
                tags=new AprilTagProcessor.Builder()
                        .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                        .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                        .setDrawTagOutline(true)
                        .setDrawTagID(true)
                        .build();
                portal=new VisionPortal.Builder().setCamera(webcams.get(0))
                        .addProcessor(tags).enableLiveView(true).build();
                cameraStatus="opening: "+name(webcams.get(0));
            } catch(RuntimeException e) { cameraStatus="ERROR opening webcam"; setupIssues.add(cameraStatus); }
        } else { cameraStatus="configured; test disabled"; }
    }

    private void report(boolean started) {
        int faults=setupIssues.size(), pending=0, warnings=0;
        telemetry.addLine(started?"ACTIVE DIAGNOSTIC (pit only)":"INIT: NO commanded actuator movement");
        // Camera telemetry is first so it is easy to see on the Driver Hub.
        if(portal!=null) {
            try {
                VisionPortal.CameraState state=portal.getCameraState();
                if(state==VisionPortal.CameraState.STREAMING) {
                    List<AprilTagDetection> detections=tags.getDetections();
                    telemetry.addData("AprilTag targets",detections.size());
                    if(!detections.isEmpty()) sawTag=true;
                    if(detections.isEmpty()) telemetry.addLine("No target visible in latest processed frame");
                    for(AprilTagDetection detection:detections) {
                        if(reportTag(detection)) sawValidPose=true;
                    }
                    cameraStatus="STREAMING | "+(sawValidPose?"POSE VERIFIED":sawTag?"ID ONLY; POSE REQUIRED":"SHOW KNOWN TAG");
                    if(REQUIRE_CAMERA&&!sawValidPose) pending++;
                } else {
                    cameraStatus=state.toString();
                    if("ERROR".equals(cameraStatus)) faults++; else if(REQUIRE_CAMERA) pending++;
                }
            } catch(RuntimeException e) { cameraStatus="READ ERROR"; faults++; }
        } else if(REQUIRE_CAMERA) faults++;
        telemetry.addData("Camera",cameraStatus);
        double minVoltage=Double.POSITIVE_INFINITY;
        for(LynxModule h:hubs) {
            try {
                double v=h.getInputVoltage(VoltageUnit.VOLTS);
                double t=h.getTemperature(TempUnit.CELSIUS);
                boolean ok=finite(v)&&v>0&&finite(t)&&t> -20&&t<120;
                if(!ok||v<BATTERY_LOW) faults++;
                else if(v<BATTERY_WARNING) warnings++;
                if(ok) minVoltage=Math.min(minVoltage,v);
                telemetry.addData("Hub "+h.getModuleAddress(),"%s %.2f V / %.1f C",!ok?"READ ERROR":v<BATTERY_LOW?"LOW":v<BATTERY_WARNING?"WARN":"READ OK",v,t);
            } catch(RuntimeException e) { faults++; telemetry.addLine("Hub read exception"); }
        }
        if(!finite(minVoltage)) { faults++; telemetry.addLine("Battery: NO VALID READING"); }
        else telemetry.addData("Battery (lowest hub)","%.2f V",minVoltage);

        for(int i=0;i<motors.size();i++) {
            MotorCheck m=motors.get(i);
            try { m.sample(); } catch(RuntimeException e) { m.readOk=false; }
            if(!m.readOk) faults++;
            else if(m.required&&!m.moved) pending++;
            telemetry.addData((i==selected?"> ":"  ")+m.name,
                    "%s | pos %d | delta %d | %.1f t/s | %.2f A",
                    !m.readOk?"READ ERROR":m.moved?"ENC RESPONSE":m.required?"TEST REQUIRED":"ENC OPTIONAL",
                    m.position,m.excursion,m.velocity,m.amps);
        }
        if(imuInitialized) {
            try {
                double yaw=imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
                if(!finite(yaw)) throw new IllegalStateException("Invalid yaw");
                if(!imuBaseline) { initialYaw=yaw; imuBaseline=true; }
                double delta=Math.abs(Math.IEEEremainder(yaw-initialYaw,360));
                if(delta>=5) imuMoved=true;
                telemetry.addData("IMU", "yaw %.1f deg | %s",yaw,imuMoved?"RESPONSE":"rotate robot manually");
                if(REQUIRE_IMU&&!imuMoved) pending++;
            } catch(RuntimeException e) { faults++; telemetry.addLine("IMU: READ ERROR"); }
        } else {
            telemetry.addLine("IMU: not initialized / not configured");
            if(REQUIRE_IMU) faults++;
        }
        for(SensorCheck s:sensors) {
            try {
                double val=s.reader.read();
                if(!finite(val)) { pending++; telemetry.addData(s.name,"NO VALID TARGET/READING"); continue; }
                if(!s.hasBaseline) { s.baseline=val; s.hasBaseline=true; }
                if(Math.abs(val-s.baseline)>=s.threshold) s.changed=true;
                if(!s.changed) pending++;
                telemetry.addData(s.name,"%.2f | %s",val,s.changed?"RESPONSE":"stimulate sensor");
            } catch(RuntimeException e) { faults++; telemetry.addData(s.name,"READ ERROR"); }
        }
        telemetry.addData("Servos (config only)",servoNames.toString());
        for(String issue:setupIssues) telemetry.addLine("ISSUE: "+issue);
        telemetry.addData("ELECTRONIC SCREEN",faults>0?"CHECK ERRORS ("+faults+")":pending>0?"TESTS PENDING ("+pending+")":warnings>0?"VOLTAGE WARNING":"SCREEN COMPLETE - NOT MATCH READY CERTIFICATION");
        telemetry.addLine("Motor power wiring, servo operation and mechanics require separate verification.");
        telemetry.addLine("Dpad up/down: select motor; X: reset response evidence");
        if(!motors.isEmpty()) telemetry.addData("Selected pulse",motors.get(selected).pulse);
        telemetry.addLine(ALLOW_POWERED_TEST&&started?"Hold both bumpers + tap A for one approved pulse":"Powered pulses disabled / unavailable in INIT");
        telemetry.update();
    }

    // FTC SDK 12.0: a cluster has a name, not a single numeric ID.
    // All positions below are in the camera coordinate frame, NOT the robot frame.
    private boolean reportTag(AprilTagDetection detection) {
        String target;
        if(detection instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection cluster=(AprilTagClusterDetection)detection;
            target=cluster.metadata.name;
            telemetry.addLine("HIVE CLUSTER: "+target+" | visible "+cluster.percentClusterFound+"%");
        } else if(detection instanceof AprilTagSingleDetection) {
            AprilTagSingleDetection single=(AprilTagSingleDetection)detection;
            target="ID "+single.id;
            if(single.metadata==null) {
                telemetry.addLine(target+": UNKNOWN SIZE / NO POSE");
                return false;
            }
            telemetry.addLine("TAG "+target+": "+single.metadata.name);
        } else {
            telemetry.addLine("Unrecognized AprilTag detection type");
            return false;
        }
        if(detection.ftcPose==null) {
            telemetry.addLine("Pose unavailable");
            return false;
        }
        double x=detection.ftcPose.x; // right positive
        double y=detection.ftcPose.y; // forward positive
        double z=detection.ftcPose.z; // up positive
        double bearing=detection.ftcPose.bearing; // left positive
        double elevation=detection.ftcPose.elevation;
        double yaw=detection.ftcPose.yaw;
        double pitch=detection.ftcPose.pitch;
        double roll=detection.ftcPose.roll;
        if(!finite(x)||!finite(y)||!finite(z)||!finite(bearing)||!finite(elevation)
                ||!finite(yaw)||!finite(pitch)||!finite(roll)) {
            telemetry.addLine("Invalid pose");
            return false;
        }
        // SDK range is horizontal XY. Compute actual camera-to-target distance in 3D.
        double horizontal=Math.hypot(x,y);
        double distance3D=Math.hypot(horizontal,z);
        telemetry.addLine(String.format(Locale.US,
                "Distance %.1f in (3D) | XY %.1f in",distance3D,horizontal));
        telemetry.addLine(String.format(Locale.US,
                "Bearing %+.1f deg | %s | Elev %+.1f deg",bearing,
                Math.abs(bearing)<1.0?"CENTER":bearing>0?"LEFT":"RIGHT",elevation));
        telemetry.addLine(String.format(Locale.US,
                "XYZ %+.1f / %+.1f / %+.1f in",x,y,z));
        telemetry.addLine(String.format(Locale.US,
                "Yaw %+.1f | Pitch %+.1f | Roll %+.1f deg",yaw,pitch,roll));
        return true;
    }

    private void resetEvidence() {
        for(MotorCheck m:motors) { m.baselineSet=false; m.moved=false; m.excursion=0; m.pulse="NOT TESTED"; }
        for(SensorCheck s:sensors) { s.hasBaseline=false; s.changed=false; }
        imuBaseline=false; imuMoved=false; sawTag=false; sawValidPose=false;
    }

    // Never runs during INIT. Explicit one-motor, open-loop test only.
    private void pulse(MotorCheck m) {
        if(!ALLOW_POWERED_TEST||!opModeIsActive()||!named(m.motor,PULSE_WHITELIST)) {
            m.pulse="BLOCKED (not enabled/whitelisted)"; return;
        }
        if(!m.readOk || !setupIssues.isEmpty() || hubs.size()!=EXPECTED_HUBS) {
            m.pulse="BLOCKED (read/setup error)"; return;
        }
        try {
            for (LynxModule h:hubs) {
                double v=h.getInputVoltage(VoltageUnit.VOLTS);
                if(!finite(v)||v<BATTERY_LOW) { m.pulse="BLOCKED (low/invalid voltage)"; return; }
            }
        } catch(RuntimeException e) { m.pulse="BLOCKED (hub read error)"; return; }
        DcMotorEx motor=m.motor;
        int start=0; long delta=0; double peak=0;
        boolean cutoff=false, released=false, failed=false;
        try {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            start=motor.getCurrentPosition();
            motor.setPower(PULSE_POWER);
            long end=System.nanoTime()+PULSE_MS*1000000L;
            while(opModeIsActive()&&System.nanoTime()<end) {
                if(!gamepad1.left_bumper||!gamepad1.right_bumper) { released=true; break; }
                double current=motor.getCurrent(CurrentUnit.AMPS);
                if(!finite(current)||current<0) { failed=true; break; }
                peak=Math.max(peak,current);
                delta=Math.max(delta,Math.abs((long)motor.getCurrentPosition()-start));
                if(current>PULSE_CURRENT_LIMIT_A) { cutoff=true; break; }
                sleep(10);
            }
        } catch(RuntimeException e) { failed=true; }
        finally {
            try { motor.setPower(0); } catch(RuntimeException e) { failed=true; }
        }
        // Keep motor in open-loop at zero power; match OpModes must initialize their own modes.
        m.pulse=String.format(Locale.US,"%s | %d ticks | peak %.2f A",
                failed?"ERROR":cutoff?"CURRENT CUTOFF":released||!opModeIsActive()?"ABORTED":delta>=ENCODER_TICKS?"RESPONSE":"NO RESPONSE / INCONCLUSIVE",delta,peak);
    }

    @Override public void runOpMode() {
        telemetry.setMsTransmissionInterval(150);
        telemetry.addLine("Robot Health Check: keep all mechanisms clear; INIT is read-only for actuators.");
        telemetry.update();
        try {
            setup();
            boolean oldUp=false,oldDown=false,oldX=false,oldA=false;
            while(!isStopRequested()&&(opModeInInit()||opModeIsActive())) {
                boolean started=opModeIsActive();
                if(!motors.isEmpty()) {
                    if(gamepad1.dpad_up&&!oldUp) selected=(selected+motors.size()-1)%motors.size();
                    if(gamepad1.dpad_down&&!oldDown) selected=(selected+1)%motors.size();
                }
                if(gamepad1.x&&!oldX) resetEvidence();
                if(started&&gamepad1.a&&!oldA&&gamepad1.left_bumper&&gamepad1.right_bumper&&!motors.isEmpty()) pulse(motors.get(selected));
                oldUp=gamepad1.dpad_up; oldDown=gamepad1.dpad_down; oldX=gamepad1.x; oldA=gamepad1.a;
                report(started);
                sleep(75);
            }
        } finally {
            // No actuator writes in default mode. Pulse itself has its own finally stop.
            if(portal!=null) try { portal.close(); } catch(RuntimeException ignored) {}
            for(Map.Entry<LynxModule,LynxModule.BulkCachingMode> e:oldCache.entrySet())
                try { e.getKey().setBulkCachingMode(e.getValue()); } catch(RuntimeException ignored) {}
        }
    }
}
