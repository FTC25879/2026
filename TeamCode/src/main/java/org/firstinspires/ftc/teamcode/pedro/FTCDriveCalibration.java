package org.firstinspires.ftc.teamcode.pedro;

import android.util.AtomicFile;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import java.io.*;
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.*;

/** FTC25879 calibration with atomic, validated checkpoints. No follower, shooter, intake.
 *  A is a hold-to-run deadman after START. Only a complete, independently verified
 *  calibration is published to DriveCalibrationProfile. */
@TeleOp(name="FTC Drive Calibration", group="Diagnostics")
public final class FTCDriveCalibration extends LinearOpMode {
    private static final double P = 0.25, WHEEL_P=0.18;
    private static final int[] LEFT = {-1,1,1,-1}, TURN = {-1,1,-1,1};
    private static final int[] FWD = {1,1,1,1};
    private final DcMotorEx[] motor = new DcMotorEx[4];
    private final double[] power = new double[4];
    private final int[] signs = new int[4];
    private final ArrayList<Double> fSamples = new ArrayList<>(), sSamples = new ArrayList<>();
    private IMU imu;
    private BufferedWriter log;
    private long runStart, sampleTime, lastFlush, lastMotion, armedAt, pulseAt;
    private int[] base = new int[4], prev = new int[4], ticks = new int[4];
    private double yaw, lastYaw, totalYaw, baseYaw, dt, fVelocity, sVelocity;
    private double fScale, sScale, localX, localY, baseX, baseY, omega, peak;
    private boolean armed, pressedA, oldLeft, oldRight, oldX, oldY, oldUp, oldDown, pulseReleased, profileSaved;
    private int stage, distance = 48;
    // Separate from the published Pedro calibration profile; never read by Pedro.
    private static final String CHECKPOINT_FILE = "FTC25879-drive-progress.properties";
    private static final String CHECKPOINT_VERSION = "resume-1";
    private String sessionId = Long.toString(System.currentTimeMillis());
    private String checkpointStatus = "";
    private enum InitMode { CHOOSE, NEW, RESUME, DYNAMIC }
    private static final String[] FULL_WHEEL_NAMES = {"FRONT LEFT", "FRONT RIGHT", "BACK LEFT", "BACK RIGHT"};
    private String message = "Raise wheels safely, then START.";
    private DriveCalibrationProfile profile;
    private boolean dynamic;
    private double dynPower = 0.25;
    private boolean dynLeft, coast;
    private boolean reverseDynamic;
    private double dynSeconds = 1.0, dynStartSpeed, dynEndSpeed, dynCoastStartPosition, dynTravel;
    private long coastAt;
    // Stages 0..3: wheel test; 4: floor; 5: stationary.
    // 6..13: 2 forward/back and 2 left/right pairs, 14..15: turn tests.
    // 16..19: independent translations; 20..21: independent rotation; 22: review/save.
    private static final String[] MOVES = {"FORWARD","BACKWARD","LEFT","RIGHT","FORWARD","BACKWARD","LEFT","RIGHT",
            "CCW 90","CW 90","FORWARD","BACKWARD","LEFT","RIGHT","CCW 90","CW 90"};
    private void resetSessionState(){
        // FTC/Sinister may reuse an OpMode instance. Start with no active motion
        // or results; restore only a checkpoint explicitly selected in INIT.
        stage=0;distance=48;profileSaved=armed=dynamic=coast=false;
        pressedA=oldLeft=oldRight=oldX=oldY=oldUp=oldDown=pulseReleased=false;
        Arrays.fill(signs,0);Arrays.fill(power,0);
        fSamples.clear();sSamples.clear();profile=null;log=null;
        runStart=sampleTime=lastFlush=lastMotion=armedAt=pulseAt=coastAt=0;
        fScale=sScale=localX=localY=baseX=baseY=totalYaw=baseYaw=yaw=lastYaw=dt=omega=peak=fVelocity=sVelocity=0;
        base=new int[4];prev=new int[4];ticks=new int[4];
        dynPower=0.25;dynLeft=reverseDynamic=false;dynSeconds=1;
        dynStartSpeed=dynEndSpeed=dynCoastStartPosition=dynTravel=0;
    }
    @Override public void runOpMode() throws InterruptedException {
        try {
            resetSessionState();
            String[] names = DriveCalibrationProfile.names();
            if (new HashSet<>(Arrays.asList(names)).size()!=4) throw new IllegalStateException("Duplicate drive motor name");
            for(int i=0;i<4;i++) {
                motor[i]=hardwareMap.get(DcMotorEx.class,names[i]);
                motor[i].setPower(0);
                motor[i].setDirection(DriveCalibrationProfile.directions()[i]);
                motor[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
            imu=hardwareMap.get(IMU.class,DriveCalibrationProfile.IMU_NAME);
            if(!imu.initialize(new IMU.Parameters(DriveCalibrationProfile.ORIENTATION)))
                throw new IllegalStateException("IMU init failed");
            lastYaw=readYaw();
            Checkpoint saved = findCheckpoint();
            InitMode mode = saved == null ? InitMode.NEW : InitMode.CHOOSE;
            int newDistance = 48;
            while(!isStarted()&&!isStopRequested()){
                if(gamepad1.x) mode=InitMode.NEW;
                else if(gamepad1.y) mode=InitMode.DYNAMIC;
                else if(gamepad1.a && saved!=null) mode=InitMode.RESUME;
                if(mode==InitMode.NEW){
                    if(gamepad1.dpad_up) newDistance=48;
                    if(gamepad1.dpad_down) newDistance=24;
                }
                telemetry.addLine("FTC DRIVE CALIBRATION - RESUME EDITION");
                telemetry.addLine("GAMEPAD 1: A = RESUME | X = NEW | Y = DIAGNOSTICS");
                if(saved!=null){
                    telemetry.addData("Saved progress", "Next: "+stepName(saved.stage, saved.distance));
                    telemetry.addData("Saved step", (saved.stage+1)+"/23");
                }else telemetry.addLine("Resume unavailable: "+checkpointStatus);
                switch(mode){
                    case CHOOSE:
                        telemetry.addLine("SELECT A, X OR Y BEFORE START.");
                        break;
                    case RESUME:
                        telemetry.addData("Selected", "RESUME (saved "+saved.distance+" inch tape)");
                        telemetry.addLine("Resume ONLY if wheels, wiring, load, gearing, hub and floor are unchanged.");
                        telemetry.addLine(saved.stage<4 ? "Raise ALL wheels safely before START." :
                                "Robot on floor; mark position/angle before START.");
                        telemetry.addLine("Press START to continue at the saved step.");
                        break;
                    case NEW:
                        telemetry.addData("Selected", "NEW calibration");
                        telemetry.addData("Tape", newDistance+" in | D-PAD UP=48 / DOWN=24");
                        telemetry.addLine("Raise ALL wheels safely before START.");
                        if(saved!=null) telemetry.addLine("START replaces unfinished progress (not your last PASS profile).");
                        break;
                    case DYNAMIC:
                        telemetry.addLine("Selected: DYNAMIC DIAGNOSTICS (requires a saved PASS profile).");
                        telemetry.addLine("Robot on floor; leave clear space.");
                        break;
                }
                telemetry.addLine("IMU: Logo UP / USB BACKWARD; verify physically.");
                telemetry.addData("Battery", "%.2f V", voltage());
                telemetry.update(); sleep(75);
            }
            if(isStopRequested()) return;
            if(mode==InitMode.CHOOSE)
                throw new IllegalStateException("Press STOP, INIT, then A=RESUME, X=NEW or Y=DIAGNOSTICS before START.");
            dynamic=mode==InitMode.DYNAMIC;
            if(dynamic){
                if(!Double.isFinite(voltage()) || voltage()<11.0) throw new IllegalStateException("Use a charged battery for dynamic diagnostics.");
                profile=DriveCalibrationProfile.load();
                System.arraycopy(profile.signs,0,signs,0,4);
                fScale=profile.forward; sScale=profile.strafe;
            }else if(mode==InitMode.RESUME){
                restoreCheckpoint(saved);
            }else{
                distance=newDistance;
                sessionId=Long.toString(System.currentTimeMillis());
                persistCheckpoint(); // New run replaces old partial progress only at START.
            }
            openLog(); runStart=System.nanoTime(); sampleTime=runStart;
            prev=readTicks(); ticks=prev.clone(); base=prev.clone();
            totalYaw=0; lastYaw=readYaw(); yaw=lastYaw;
            oldLeft=gamepad1.dpad_left;oldRight=gamepad1.dpad_right;oldX=gamepad1.x;oldY=gamepad1.y;
            oldUp=gamepad1.dpad_up;oldDown=gamepad1.dpad_down;pressedA=gamepad1.a;
            pulseReleased=!pressedA; lastMotion=runStart;
            // Every resumed measurement starts with fresh encoder, yaw and time baselines.
            zero(runStart);
            if(mode==InitMode.RESUME) event("RESUME next stage="+stage+" session="+sessionId);
            else if(!dynamic) event("NEW_CALIBRATION session="+sessionId);
            message=dynamic?"D-PAD UP/DOWN power; X axis; Y direction; D-PAD LEFT arms.":
                    (mode==InitMode.RESUME?"Resumed. ":"")+initialInstruction();
            while(opModeIsActive()){
                long now=System.nanoTime();
                measure(now);
                boolean l=gamepad1.dpad_left,r=gamepad1.dpad_right,x=gamepad1.x,y=gamepad1.y,a=gamepad1.a;
                boolean up=gamepad1.dpad_up,down=gamepad1.dpad_down;
                boolean left=l&&!oldLeft,right=r&&!oldRight,retry=x&&!oldX,confirm=y&&!oldY;
                boolean inc=up&&!oldUp,dec=down&&!oldDown, newA=a&&!pressedA;
                oldLeft=l;oldRight=r;oldX=x;oldY=y;oldUp=up;oldDown=down;pressedA=a;
                if(dynamic) dynamicLoop(now,a,newA,left,retry,confirm,inc,dec);
                else calibrationLoop(now,a,newA,left,right,retry,confirm);
                writeRow(now);
                show(now);
                sleep(20);
            }
        } catch (Exception e) {
            stopDrive();
            telemetry.addLine("STOPPED - NO NEW CALIBRATION SAVED");
            telemetry.addData("Reason",e.toString()); telemetry.update();
            while(!isStopRequested()) sleep(100);
        } finally {
            stopDrive();
            try { setBrake(); } catch(RuntimeException ignored) {}
            if(log!=null) try { log.close(); } catch(IOException ignored){}
        }
    }
    private void calibrationLoop(long now, boolean a, boolean newA, boolean left, boolean right, boolean retry, boolean confirm) throws IOException {
        if(stage<4){
            if(retry && !a){ pulseAt=0; zero(now); message="Wheel reset. Hold A to retry. Wrong direction? STOP and fix RobotConfig."; }
            if(newA && pulseReleased){ pulseAt=now; pulseReleased=false; }
            if(!a) pulseReleased=true;
            if(a && pulseAt>0 && now-pulseAt<900_000_000L) {
                for(int i=0;i<4;i++) set(i,i==stage?WHEEL_P:0);
                lastMotion=now;
            } else stopDrive();
            if(right && !a && now-lastMotion>300_000_000L){
                int[] d=delta();
                if(Math.abs(d[stage])<10){message="FAIL: too few encoder ticks. Test cable, then retry."; return;}
                for(int i=0;i<4;i++) if(i!=stage && Math.abs(d[i])>Math.max(5,Math.abs(d[stage])*0.2)){
                    message="FAIL: other encoder moved. Check motor mapping; X to restart wheel."; return;
                }
                // RIGHT is the operator's physical confirmation that the correct wheel spins forward.
                signs[stage]=d[stage]>0?1:-1;
                event("WHEEL_PASS "+DriveCalibrationProfile.LABELS[stage]+" sign="+signs[stage]);
                stage++; zero(now); pulseAt=0; persistCheckpoint();
                message=stage==4?"Lower safely. Align at tape; D-PAD RIGHT when ready.":"Next wheel. Hold A and check physically.";
            }
            return;
        }
        if(stage==4){
            stopDrive();
            if(right&&!a){stage++; zero(now);persistCheckpoint();message="Park still. D-PAD LEFT starts 30-second check.";}
            return;
        }
        if(stage==22){
            stopDrive();
            if(confirm&&!a&&!profileSaved){
                DriveCalibrationProfile p=new DriveCalibrationProfile(sessionId,signs,fScale,sScale);
                p.save(); profile=DriveCalibrationProfile.load();
                if(!p.id.equals(profile.id))throw new IOException("Profile readback mismatch");
                profileSaved=true; event("PROFILE_SAVED "+profile.id);
                // Keep the completed checkpoint as a receipt. findCheckpoint() recognizes
                // its matching PASS profile and refuses to resume it or issue a new ID.
                message="PASS - profile saved and verified! STOP, then open Pedro Localization.";
            }
            return;
        }
        if(retry&&!a){ armed=false; stopDrive(); message="Retry: align at start mark; D-PAD LEFT starts this sample."; return; }
        if(left&&!a){
            zero(now); armed=true; armedAt=now; lastMotion=now; pulseReleased=true;
            message=stage==5?"Leave robot untouched for 30 seconds.":"Hold A and move using indicated stick. Release at measured mark.";
        }
        if(!armed){stopDrive();return;}
        if(stage==5){
            stopDrive();
            if(now-armedAt>=30_000_000_000L){
                int[] d=delta();
                boolean stable=Math.abs(totalYaw-baseYaw)<=Math.toRadians(1);
                for(int i:d)stable&=Math.abs(i)<=5;
                if(!stable){armed=false;message="FAIL stationary: IMU drift or encoder movement. Retry D-PAD LEFT.";return;}
                event("STATIONARY_PASS"); next(now);
            }
            return;
        }
        int m=stage-6, kind=kind(m), dir=direction(m);
        double def=kind==0?-gamepad1.left_stick_y:kind==1?-gamepad1.left_stick_x:-gamepad1.right_stick_x;
        double p=Math.abs(def)<0.12?0:def*P;
        // Only the measured axis can move. Reverse stick is allowed for tiny alignment corrections.
        if(a && !left && Math.abs(p)>0) {
            if(now-armedAt>60_000_000_000L){armed=false;stopDrive();message="Sample timed out. D-PAD LEFT to restart.";return;}
            if(kind!=2 && Math.abs(totalYaw-baseYaw)>Math.toRadians(8)){
                armed=false;stopDrive();message="FAIL: heading changed >8 deg; fix drift; D-PAD LEFT retries.";return;
            }
            driveAxis(kind,p);lastMotion=now;
        } else stopDrive();
        if(right&&!a){
            if(now-lastMotion<400_000_000L || Math.abs(omega)>Math.toRadians(3)){message="Wait until fully stopped, then D-PAD RIGHT again.";return;}
            for(DcMotorEx motorCheck:motor) if(Math.abs(motorCheck.getVelocity())>20){message="Wheel still moving. Stop fully; press D-PAD RIGHT again.";return;}
            int[] d=delta();
            double fw=axis(d,FWD),st=axis(d,LEFT),rot=axis(d,TURN);
            double h=Math.toDegrees(totalYaw-baseYaw);
            if(kind==2){
                double transX=fScale>0?localX-baseX:0,transY=sScale>0?localY-baseY:0;
                if(Math.abs(h-dir*90)>3 || Math.abs(transX)>3 || Math.abs(transY)>3){
                    message="FAIL turn: expected "+(dir*90)+" deg, keep center fixed. D-PAD LEFT retry.";return;
                }
            }else{
                double wanted=(kind==0?fw:st)*dir;
                if(Math.abs(h)>3){
                    message=String.format(Locale.US,"FAIL: heading changed %.1f deg (max 3). Fix drift. D-PAD LEFT retries.",h);return;
                }
                if(wanted<20){message="FAIL: wrong direction or too little movement. Reposition; D-PAD LEFT retries.";return;}
                int[] pattern=kind==0?FWD:LEFT;
                for(int i=0;i<4;i++){
                    double v=signs[i]*(double)d[i]*pattern[i]*dir;
                    if(v<wanted*0.45||v>wanted*1.55){
                        message="FAIL: wheel "+DriveCalibrationProfile.LABELS[i]+" inconsistent. D-PAD LEFT retry.";return;
                    }
                }
                if(Math.abs(kind==0?st:fw)>wanted*0.25 || Math.abs(rot)>wanted*0.25){
                    message="FAIL: mixed motion. Align wheels/chassis, D-PAD LEFT retry.";return;
                }
                if(stage<=13){
                    (kind==0?fSamples:sSamples).add(wanted/distance);
                } else {
                    double x=localX-baseX,y=localY-baseY;
                    double along=kind==0?x:y,cross=kind==0?y:x;
                    double tolerance=kind==0?2:3;
                    if(Math.abs(along-dir*distance)>tolerance||Math.abs(cross)>3){
                        message=String.format(Locale.US,"FAIL holdout: X %.1f Y %.1f. X cancel; D-PAD LEFT retry.",x,y);return;
                    }
                }
            }
            event("ACCEPT "+MOVES[m]+" ticks="+Arrays.toString(d)+" yaw="+h);
            if(stage==13){
                fScale=median(fSamples); sScale=median(sSamples);
                if(!consistent(fSamples,fScale,0.08)||!consistent(sSamples,sScale,0.12)){
                    event("REJECT inconsistent repeats F="+fSamples+" S="+sSamples);
                    fSamples.clear();sSamples.clear();fScale=sScale=0;stage=6;armed=false;persistCheckpoint();
                    message="FAIL repeatability: translation samples disagree. D-PAD LEFT restarts translations.";
                    return;
                }
                // Reset integrated position before independent holdout samples.
                localX=localY=0;
                event("CANDIDATE F="+fScale+" S="+sScale);
            }
            next(now);
        }
    }
    private void next(long now)throws IOException{
        armed=false;stage++;zero(now);persistCheckpoint();
        message=stage==22?"All tests passed. Press Y to SAVE profile; old profile replaced only now.":
                "PASS saved. Align at start; D-PAD LEFT starts next sample.";
    }
    /** The checkpoint is an unfinished session, not a calibration profile.
     *  Store only accepted samples, signs and next stage. No encoder baselines,
     *  timestamps of motion, motor powers, or in-progress data are restored.
     */
    private static final class Checkpoint {
        final String id;
        final int stage, distance;
        final int[] signs;
        final ArrayList<Double> forward, strafe;
        Checkpoint(String id,int stage,int distance,int[] signs,List<Double> forward,List<Double> strafe) {
            if(id==null || !id.matches("[0-9]{1,19}") || stage<0 || stage>22
                    || (distance!=24&&distance!=48) || signs.length!=4)
                throw new IllegalArgumentException("Invalid progress header");
            this.id=id; this.stage=stage; this.distance=distance; this.signs=signs.clone();
            this.forward=new ArrayList<>(forward); this.strafe=new ArrayList<>(strafe);
            for(int i=0;i<4;i++){
                boolean tested=i<Math.min(4,stage);
                if(tested ? (signs[i]!=1&&signs[i]!=-1) : signs[i]!=0)
                    throw new IllegalArgumentException("Invalid saved wheel test results");
            }
            int expectedF=0, expectedS=0;
            for(int i=6;i<Math.min(14,stage);i++){
                if(kind(i-6)==0) expectedF++; else expectedS++;
            }
            if(forward.size()!=expectedF || strafe.size()!=expectedS)
                throw new IllegalArgumentException("Saved movement count does not match step");
            for(double value:forward) validateSample(value,distance);
            for(double value:strafe) validateSample(value,distance);
            if(stage>=14){
                double f=median(this.forward), l=median(this.strafe);
                if(!consistent(this.forward,f,0.08)||!consistent(this.strafe,l,0.12))
                    throw new IllegalArgumentException("Saved translation samples do not repeat");
                // Apply the same final profile range/sign validation without publishing anything.
                new DriveCalibrationProfile(id,this.signs,f,l);
            }
        }
        private static void validateSample(double value,int distance){
            if(!Double.isFinite(value) || value<20.0/distance)
                throw new IllegalArgumentException("Invalid saved measured sample");
        }
    }
    private static File checkpointPath(){
        return org.firstinspires.ftc.robotcore.internal.system.AppUtil.getInstance()
                .getSettingsFile(CHECKPOINT_FILE);
    }
    private static AtomicFile checkpointFile(){return new AtomicFile(checkpointPath());}
    private static String sampleText(List<Double> values){
        StringJoiner j=new StringJoiner(",");
        for(double v:values) j.add(Double.toString(v));
        return j.toString();
    }
    private static ArrayList<Double> parseSamples(String value){
        if(value==null) throw new IllegalArgumentException("Missing measured samples");
        ArrayList<Double> result=new ArrayList<>();
        if(!value.isEmpty()){
            String[] pieces=value.split(",",-1);
            if(pieces.length>4) throw new IllegalArgumentException("Too many saved samples");
            for(String piece:pieces) result.add(Double.parseDouble(piece));
        }
        return result;
    }
    // Detect a truncated/corrupted/edited progress file before trusting its step index.
    private static String checksum(Properties p) throws IOException {
        try{
            MessageDigest digest=MessageDigest.getInstance("SHA-256");
            TreeSet<String> keys=new TreeSet<>(p.stringPropertyNames());
            keys.remove("checksum");
            for(String key:keys){
                String value=p.getProperty(key);
                digest.update((key.length()+":"+key+value.length()+":"+value).getBytes(StandardCharsets.UTF_8));
            }
            StringBuilder result=new StringBuilder();
            for(byte b:digest.digest()) result.append(String.format(Locale.US,"%02x",b&0xff));
            return result.toString();
        }catch(NoSuchAlgorithmException e){throw new IOException("Checkpoint checksum unavailable",e);}
    }
    private Checkpoint readCheckpoint() throws IOException {
        Properties p=new Properties();
        try(FileInputStream in=checkpointFile().openRead()){p.load(in);}
        if(!checksum(p).equals(p.getProperty("checksum")))
            throw new IOException("Corrupted or edited progress");
        if(!CHECKPOINT_VERSION.equals(p.getProperty("version")))
            throw new IOException("Different checkpoint format");
        if(!DriveCalibrationProfile.signature().equals(p.getProperty("hardware")))
            throw new IOException("Motor mapping, directions or IMU changed; start NEW");
        int[] signed=new int[4];
        for(int i=0;i<4;i++) signed[i]=Integer.parseInt(p.getProperty(DriveCalibrationProfile.LABELS[i]));
        return new Checkpoint(p.getProperty("sessionId"),Integer.parseInt(p.getProperty("nextStage")),
                Integer.parseInt(p.getProperty("distance")), signed,
                parseSamples(p.getProperty("forwardSamples")),parseSamples(p.getProperty("strafeSamples")));
    }
    private Checkpoint findCheckpoint(){
        try{
            Checkpoint cp=readCheckpoint();
            if(cp.stage==0){checkpointStatus="No passed steps yet.";return null;}
            if(cp.stage==22){
                DriveCalibrationProfile published=null;
                try{published=DriveCalibrationProfile.load();}catch(IllegalStateException ignored){}
                if(published!=null && cp.id.equals(published.id)){
                    checkpointStatus="Last calibration already completed.";
                    return null;
                }
            }
            checkpointStatus="Ready";
            return cp;
        }catch(FileNotFoundException e){checkpointStatus="No saved progress.";}
        catch(IOException | RuntimeException e){checkpointStatus="Invalid/mismatched progress. Start NEW.";}
        return null;
    }
    private void restoreCheckpoint(Checkpoint cp){
        if(cp==null) throw new IllegalStateException("No valid progress to resume");
        stage=cp.stage; distance=cp.distance; sessionId=cp.id;
        System.arraycopy(cp.signs,0,signs,0,4);
        fSamples.clear();fSamples.addAll(cp.forward);
        sSamples.clear();sSamples.addAll(cp.strafe);
        fScale=stage>=14?median(fSamples):0;
        sScale=stage>=14?median(sSamples):0;
        armed=false; pulseAt=0; profileSaved=false;
        totalYaw=localX=localY=baseX=baseY=0;
    }
    private void persistCheckpoint() throws IOException {
        Checkpoint cp=new Checkpoint(sessionId,stage,distance,signs,fSamples,sSamples);
        Properties p=new Properties();
        p.setProperty("version",CHECKPOINT_VERSION);
        p.setProperty("hardware",DriveCalibrationProfile.signature());
        p.setProperty("sessionId",cp.id);
        p.setProperty("nextStage",Integer.toString(cp.stage));
        p.setProperty("distance",Integer.toString(cp.distance));
        for(int i=0;i<4;i++)p.setProperty(DriveCalibrationProfile.LABELS[i],Integer.toString(cp.signs[i]));
        p.setProperty("forwardSamples",sampleText(cp.forward));
        p.setProperty("strafeSamples",sampleText(cp.strafe));
        p.setProperty("checksum",checksum(p));
        File dir=checkpointPath().getParentFile();
        if(dir!=null && !dir.isDirectory() && !dir.mkdirs()) throw new IOException("Cannot create settings directory");
        AtomicFile file=checkpointFile();
        FileOutputStream out=file.startWrite();
        try{
            p.store(out,"UNFINISHED FTC25879 calibration progress - not a PASS profile");
            file.finishWrite(out);
        }catch(IOException | RuntimeException e){file.failWrite(out);throw e;}
        Checkpoint check=readCheckpoint();
        if(!cp.id.equals(check.id)||cp.stage!=check.stage||cp.distance!=check.distance
                ||!Arrays.equals(cp.signs,check.signs)||!cp.forward.equals(check.forward)||!cp.strafe.equals(check.strafe))
            throw new IOException("Progress readback mismatch; stop and restart from saved step");
    }
    private static String stepName(int stage,int distance){
        if(stage<4) return "Wheel "+(stage+1)+"/4 "+FULL_WHEEL_NAMES[stage];
        if(stage==4) return "Lower robot onto floor";
        if(stage==5) return "30-second IMU and encoder check";
        if(stage==22) return "Review and SAVE completed calibration";
        int m=stage-6;
        String move=kind(m)==2?(direction(m)>0?"TURN LEFT 90 degrees":"TURN RIGHT 90 degrees"):
                (kind(m)==1?"STRAFE ":"")+MOVES[m]+" "+distance+" inches";
        return (stage<=13?"Measure ": "Verify ")+move;
    }
    private String initialInstruction(){
        if(stage<4) return "Hold A briefly. Confirm physical wheel and forward direction.";
        if(stage==4) return "Lower safely. Press D-PAD RIGHT only when on floor.";
        if(stage==5) return "Keep robot still. Press D-PAD LEFT to begin.";
        if(stage==22) return "All checks passed. Press Y to SAVE profile.";
        return "Align at start mark. Press D-PAD LEFT to begin this step.";
    }
    private static int kind(int m){ if(m==8||m==9||m>=14)return 2;if(m>=10)return m>=12?1:0;return (m%4>=2)?1:0; }
    private static int direction(int m){return m%2==0?1:-1;}
    private double axis(int[] d,int[] pattern){
        double s=0;for(int i=0;i<4;i++)s+=(double)signs[i]*d[i]*pattern[i];return s/4;
    }
    private static double median(ArrayList<Double> list){
        ArrayList<Double> copy=new ArrayList<>(list);Collections.sort(copy);int n=copy.size();
        return (copy.get((n-1)/2)+copy.get(n/2))/2;
    }
    private static boolean consistent(ArrayList<Double> list,double center,double limit){
        if(list.size()!=4||!Double.isFinite(center)||center<=0.5)return false;
        for(double v:list)if(Math.abs(v-center)>limit*center)return false;return true;
    }
    private void dynamicLoop(long now,boolean a,boolean newA,boolean left,boolean retry,boolean confirm,boolean inc,boolean dec){
        if(!armed&&!coast&&!a){
            if(inc)dynPower=Math.min(0.75,dynPower+0.25);
            if(dec)dynPower=Math.max(0.25,dynPower-0.25);
            if(retry)dynLeft=!dynLeft;
            if(confirm)reverseDynamic=!reverseDynamic;
            if(left){zero(now);armed=true;armedAt=now;pulseAt=0;message="Hold A to run for max 1 second; release anytime.";}
        }
        if(armed && pulseAt==0 && newA) pulseAt=now;
        if(armed && pulseAt==0 && now-armedAt>10_000_000_000L){armed=false;message="Arm expired; LEFT again.";}
        double travel=dynLeft?axis(delta(),LEFT)/sScale:axis(delta(),FWD)/fScale;
        double speed=Math.abs(dynLeft?sVelocity:fVelocity);
        if(armed && pulseAt>0){
            if(a && now-pulseAt<dynSeconds*1e9 && Math.abs(travel)<30 && Math.abs(totalYaw-baseYaw)<Math.toRadians(10)){
                driveAxis(dynLeft?1:0,(reverseDynamic?-1:1)*dynPower);
                peak=Math.max(peak,speed);
            }else{
                armed=false;
                if(a && Math.abs(travel)<30 && Math.abs(totalYaw-baseYaw)<Math.toRadians(10)){
                    setFloat();stopDrive();
                    coast=true;coastAt=now;dynStartSpeed=speed;dynCoastStartPosition=travel;message="Coasting briefly; KEEP A held, release to brake.";
                }else {stopDrive();setBrake();message="Stopped early; re-arm to retry.";}
            }
        }else if(coast){
            stopDrive();
            if(!a||now-coastAt>1_300_000_000L||Math.abs(travel)>42||Math.abs(totalYaw-baseYaw)>Math.toRadians(10)){
                coast=false;setBrake();dynEndSpeed=speed;dynTravel=travel-dynCoastStartPosition;
                event(String.format(Locale.US,"DYNAMIC power=%.2f axis=%s peak=%.2f coastStart=%.2f coastEnd=%.2f coastDistance=%.2f",dynPower,dynLeft?"left":"forward",peak,dynStartSpeed,dynEndSpeed,dynTravel));
                message="Done. CSV has velocity/braking trace. Reposition; LEFT to re-arm.";
            }
        }else stopDrive();
    }
    private void measure(long now){
        ticks=readTicks(); yaw=readYaw(); double dYaw=wrap(yaw-lastYaw);lastYaw=yaw;totalYaw+=dYaw;
        dt=(now-sampleTime)/1e9;sampleTime=now;
        int[] d=new int[4];for(int i=0;i<4;i++)d[i]=ticks[i]-prev[i];prev=ticks.clone();
        double f=fScale>0?axis(d,FWD)/fScale:0,s=sScale>0?axis(d,LEFT)/sScale:0;
        if(dt>0){
            double alpha=dt/(dt+0.045);
            fVelocity+=alpha*(f/dt-fVelocity);sVelocity+=alpha*(s/dt-sVelocity);omega+=alpha*(dYaw/dt-omega);
        }
        double h=totalYaw-baseYaw-dYaw/2; // local coordinates relative to current test baseline
        double sinc=Math.abs(dYaw)<1e-8?1:Math.sin(dYaw/2)/(dYaw/2);
        localX+=sinc*(Math.cos(h)*f-Math.sin(h)*s);
        localY+=sinc*(Math.sin(h)*f+Math.cos(h)*s);
    }
    private void zero(long now){
        base=readTicks();prev=base.clone();ticks=base.clone();baseYaw=totalYaw;lastYaw=readYaw();
        sampleTime=now;baseX=localX;baseY=localY;fVelocity=sVelocity=omega=peak=0;
    }
    private double readYaw(){
        double h=imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        if(!Double.isFinite(h))throw new IllegalStateException("Invalid IMU reading");
        return h;
    }
    private static double wrap(double a){return Math.atan2(Math.sin(a),Math.cos(a));}
    private int[] readTicks(){int[] a=new int[4];for(int i=0;i<4;i++)a[i]=motor[i].getCurrentPosition();return a;}
    private int[] delta(){int[] d=new int[4];for(int i=0;i<4;i++)d[i]=ticks[i]-base[i];return d;}
    private void driveAxis(int kind,double p){int[] pattern=kind==0?FWD:kind==1?LEFT:TURN;for(int i=0;i<4;i++)set(i,p*pattern[i]);}
    private void set(int i,double p){if(power[i]!=p){motor[i].setPower(p);power[i]=p;}}
    private void stopDrive(){for(int i=0;i<4;i++)if(motor[i]!=null)try{motor[i].setPower(0);power[i]=0;}catch(RuntimeException ignored){}}
    private void setFloat(){for(DcMotorEx m:motor)m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);}
    private void setBrake(){for(DcMotorEx m:motor)if(m!=null)m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);}
    private double voltage(){double v=Double.POSITIVE_INFINITY;for(VoltageSensor s:hardwareMap.voltageSensor){double x=s.getVoltage();if(x>0)v=Math.min(v,x);}return Double.isFinite(v)?v:Double.NaN;}
    private void openLog()throws IOException{
        File f=org.firstinspires.ftc.robotcore.internal.system.AppUtil.getInstance().getSettingsFile("FTC25879-drive-"+System.currentTimeMillis()+".csv");
        log=new BufferedWriter(new FileWriter(f));log.write("elapsed_s,dt_s,stage,fl_ticks,fr_ticks,bl_ticks,br_ticks,fl_tps,fr_tps,bl_tps,br_tps,fl_power,fr_power,bl_power,br_power,yaw_deg,omega_deg_s,x_in,y_in,forward_ips,strafe_ips,voltage,event\n");
    }
    private void event(String s){if(log!=null)try{log.write(String.format(Locale.US,"%.3f,,,,,,,,,,,,,,,,,,,,,,\"%s\"%n",(System.nanoTime()-runStart)/1e9,s.replace("\"","'")));log.flush();}catch(IOException e){throw new IllegalStateException(e);}}
    private void writeRow(long now)throws IOException{
        log.write(String.format(Locale.US,"%.4f,%.4f,%s,%d,%d,%d,%d,%.1f,%.1f,%.1f,%.1f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%n",
            (now-runStart)/1e9,dt,dynamic?"DYNAMIC":Integer.toString(stage),ticks[0],ticks[1],ticks[2],ticks[3],
            motor[0].getVelocity(),motor[1].getVelocity(),motor[2].getVelocity(),motor[3].getVelocity(),
            power[0],power[1],power[2],power[3],Math.toDegrees(totalYaw-baseYaw),Math.toDegrees(omega),
            localX-baseX,localY-baseY,fVelocity,sVelocity,voltage()));
        if(now-lastFlush>500_000_000L){log.flush();lastFlush=now;}
    }
    private void show(long now){
        if(dynamic){
            telemetry.addLine("DYNAMIC DIAGNOSTICS - not Foresight coefficients");
            telemetry.addData("Axis / direction", (dynLeft?"STRAFE":"FORWARD")+" / "+(reverseDynamic?"negative":"positive"));
            telemetry.addData("Power", "%.0f %%", dynPower*100);
            telemetry.addData("Peak / coast start / end","%.1f / %.1f / %.1f in/s",peak,dynStartSpeed,dynEndSpeed);
            telemetry.addData("Coast distance","%.1f in",dynTravel);
            telemetry.addLine("UP/DOWN power | X axis | Y direction | LEFT arm | hold A");
        }else if(stage<4){
            telemetry.addData("STEP", (stage+1)+"/23");
            telemetry.addData("WHEEL", FULL_WHEEL_NAMES[stage]+" ("+(stage+1)+"/4)");
            telemetry.addData("Motor name",DriveCalibrationProfile.names()[stage]);
            telemetry.addLine("ALL WHEELS RAISED. HOLD A briefly to spin only this wheel.");
            telemetry.addLine("FORWARD = bottom of wheel moves toward REAR.");
            telemetry.addLine("Release A. D-PAD RIGHT (right arrow) = YES, next wheel.");
            telemetry.addLine("X = repeat. Wrong direction? STOP and fix RobotConfig.");
        }else if(stage==4){
            telemetry.addLine("ALL 4 WHEELS PASSED AND SAVED.");
            telemetry.addLine("Lower the robot safely onto the floor.");
            telemetry.addLine("D-PAD RIGHT (right arrow) = robot on floor, continue.");
        }else if(stage==5){
            telemetry.addLine("STATIONARY IMU AND ENCODER TEST");
            telemetry.addLine(armed?"KEEP HANDS OFF. Do not move the robot.":"D-PAD LEFT (left arrow) = start 30-second test.");
            telemetry.addData("Seconds",armed?(now-armedAt)/1e9:0);
        }else if(stage<22){
            int m=stage-6;
            telemetry.addData("STEP", (stage+1)+"/23");
            telemetry.addData("DO THIS",stepName(stage,distance));
            if(!armed)telemetry.addLine("Align at starting mark. D-PAD LEFT (left arrow) = start.");
            else{
                String stick=kind(m)==0?(direction(m)>0?"LEFT JOYSTICK UP":"LEFT JOYSTICK DOWN"):
                        kind(m)==1?(direction(m)>0?"LEFT JOYSTICK LEFT":"LEFT JOYSTICK RIGHT"):
                        (direction(m)>0?"RIGHT JOYSTICK LEFT":"RIGHT JOYSTICK RIGHT");
                telemetry.addLine("Hold A + "+stick+". Release A at tape/90 degrees.");
                telemetry.addLine("D-PAD RIGHT (right arrow) = YES, actual endpoint correct.");
            }
            telemetry.addLine("X = cancel/retry ONLY this step. Prior passes are saved.");
            telemetry.addLine("Confirm physical distance and angle, not just encoder counts.");
            telemetry.addLine("Translation: cross-track <=3 in, heading <=3 deg.");
        }else{
            telemetry.addLine(profileSaved?"PASS - SAVED":"ALL TESTS PASSED - press Y to SAVE profile");
            telemetry.addData("Calibration ID",profileSaved?profile.id:"not published yet");
        }
        if(!dynamic && !profileSaved)telemetry.addLine("Passed steps saved. STOP anytime; INIT + A resumes.");
        telemetry.addData("FL FR BL BR delta",Arrays.toString(delta()));
        telemetry.addData("Heading","%.1f deg",Math.toDegrees(totalYaw-baseYaw));
        if(fScale>0)telemetry.addData("Fwd / strafe scale","%.4f / %.4f ticks/in",fScale,sScale);
        if(fScale>0)telemetry.addData("Estimated X / Y","%.2f / %.2f",localX-baseX,localY-baseY);
        telemetry.addData("Battery","%.2f V",voltage());
        telemetry.addLine(message);telemetry.update();
    }
}
