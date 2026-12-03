package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.*;
import java.util.Locale;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.curve;

/** Bounded, one-shot Foresight verification; hold A, release or STOP to abort. */
@TeleOp(name="FTC Pedro Verification", group="Diagnostics")
public final class PedroVerification extends LinearOpMode {
    private static final String[] NAMES={"Hold 3 sec","Forward 24 in","Forward 48 in","Left 24 in","24 in square","24 in curve"};
    private Mecanum drive;
    private final DcMotorEx[] wheels=new DcMotorEx[4];
    @Override public void runOpMode() throws InterruptedException {
        BufferedWriter log=null;
        int selected=1;
        Double oldCap=null;
        try {
            Constants.requireForesightCalibration();
            DriveCalibrationProfile p=DriveCalibrationProfile.load();
            drive=new Mecanum(hardwareMap,Constants.drivetrainConfig);
            for(int i=0;i<4;i++)wheels[i]=hardwareMap.get(DcMotorEx.class,DriveCalibrationProfile.names()[i]);
            MecanumIMULocalizer loc=new MecanumIMULocalizer(hardwareMap,Constants.drivetrainConfig);
            // This OpMode uses a deliberately conservative path power cap.
            oldCap=Constants.foresightConfig.maxPathSpeed.get();
            Constants.foresightConfig.maxPathSpeed.set(0.25);
            Follower follower=new Follower(loc,drive,Constants.createMeasuredAlgorithm());
            boolean up=false,down=false;
            while(!isStarted()&&!isStopRequested()){
                if(gamepad1.dpad_up&&!up)selected=(selected+1)%NAMES.length;
                if(gamepad1.dpad_down&&!down)selected=(selected+NAMES.length-1)%NAMES.length;
                up=gamepad1.dpad_up;down=gamepad1.dpad_down;
                telemetry.addLine("PEDRO VERIFICATION - one shot, not continuous");
                telemetry.addData("Profile",p.id);telemetry.addData("Test",NAMES[selected]);
                telemetry.addLine("UP/DOWN select. Clear space. START then HOLD A to run; release to abort.");
                telemetry.update();sleep(70);
            }
            if(isStopRequested())return;
            while(opModeIsActive()&&gamepad1.a){telemetry.addLine("Release A before arming.");telemetry.update();sleep(50);}
            while(opModeIsActive()&&!gamepad1.a){telemetry.addLine("Hold A to run "+NAMES[selected]);telemetry.update();sleep(50);}
            if(!opModeIsActive())return;
            File f=AppUtil.getInstance().getSettingsFile("FTC25879-pedro-"+System.currentTimeMillis()+".csv");
            log=new BufferedWriter(new FileWriter(f));
            log.write("time_s,segment,target_x,target_y,target_h_deg,estimated_x,estimated_y,estimated_h_deg,forward_ips,strafe_ips,fl_power,fr_power,bl_power,br_power,fl_ticks,fr_ticks,bl_ticks,br_ticks,voltage,status\n");
            Pose zero=Pose.zero(), a=new Pose(24,0,0), b=new Pose(24,24,0), c=new Pose(0,24,0);
            Pose[] ends;
            if(selected==0)ends=new Pose[]{zero};
            else if(selected==1)ends=new Pose[]{a};
            else if(selected==2)ends=new Pose[]{new Pose(48,0,0)};
            else if(selected==3)ends=new Pose[]{c};
            else if(selected==4)ends=new Pose[]{a,b,c,zero};
            else ends=new Pose[]{b};
            follower.setPose(zero);
            follower.update();
            long start=System.nanoTime(),segStart=start,settleAt=0,flush=start;
            int seg=0;Pose from=zero,target=ends[0];
            if(selected==0)follower.hold(zero);
            else follower.follow(selected==5?curve(zero,a,b).constant(0):line(from,target).constant(0));
            String result="ABORTED - A released";
            while(opModeIsActive()&&gamepad1.a){
                long now=System.nanoTime();
                if((now-start)/1e9>35||(now-segStart)/1e9>10){result="FAIL timeout";break;}
                follower.update();
                Pose pose=loc.pose();
                double x=pose.x(),y=pose.y(),h=Math.atan2(Math.sin(pose.heading()),Math.cos(pose.heading()));
                double ex=target.x()-x,ey=target.y()-y;
                double error=Math.hypot(ex,ey);
                double vx=loc.twist().toVector2D().x(),vy=loc.twist().toVector2D().y();
                if(x < -12 || y < -12 || x > (selected==2?60:36) || y >36 || Math.abs(h)>Math.toRadians(35)){
                    result="FAIL estimated safety envelope";break;
                }
                log.write(String.format(Locale.US,"%.4f,%d,%.3f,%.3f,0,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%d,%d,%d,%.2f,RUN%n",
                        (now-start)/1e9,seg+1,target.x(),target.y(),x,y,Math.toDegrees(h),vx,vy,
                        wheels[0].getPower(),wheels[1].getPower(),wheels[2].getPower(),wheels[3].getPower(),
                        wheels[0].getCurrentPosition(),wheels[1].getCurrentPosition(),wheels[2].getCurrentPosition(),wheels[3].getCurrentPosition(),voltage()));
                if(now-flush>500_000_000L){log.flush();flush=now;}
                telemetry.addData("Test",NAMES[selected]);telemetry.addData("Target","%.1f, %.1f",target.x(),target.y());
                telemetry.addData("Estimated","%.1f, %.1f; %.1f deg",x,y,Math.toDegrees(h));
                telemetry.addData("Error","%.2f in",error);telemetry.addLine("Hold A; release immediately if motion is wrong");telemetry.update();
                boolean stable=error<=1.5&&Math.abs(h)<=Math.toRadians(3)&&Math.hypot(vx,vy)<=2;
                if(selected==0){
                    if(now-start>=3_000_000_000L){result=stable?"ESTIMATED PASS - check tape":"FAIL hold";break;}
                }else if(stable&&follower.atParametricEnd()){
                    if(settleAt==0)settleAt=now;
                    if(now-settleAt>=300_000_000L){
                        if(seg==ends.length-1){result="ESTIMATED PASS - check actual tape endpoint";break;}
                        from=target;target=ends[++seg];segStart=now;settleAt=0;
                        follower.follow(line(from,target).constant(0));
                    }
                }else settleAt=0;
                sleep(20);
            }
            drive.stop();log.flush();
            telemetry.addLine(result);telemetry.addData("Saved log",f.getName());
            telemetry.addLine("PASS is not proof of physical accuracy: measure actual endpoint.");
            telemetry.update();
            while(opModeIsActive())sleep(100);
        }catch(Exception e){
            if(drive!=null)drive.stop();
            telemetry.addLine("STOPPED");telemetry.addData("Reason",e.toString());telemetry.update();
            while(!isStopRequested())sleep(100);
        }finally{
            if(drive!=null)drive.stop();
            if(oldCap!=null)Constants.foresightConfig.maxPathSpeed.set(oldCap);
            if(log!=null)try{log.close();}catch(IOException ignored){}
        }
    }
    private double voltage(){double v=Double.POSITIVE_INFINITY;for(VoltageSensor s:hardwareMap.voltageSensor){double x=s.getVoltage();if(x>0)v=Math.min(v,x);}return Double.isFinite(v)?v:Double.NaN;}
}
