package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/** Pedro 3 adapter: validated calibration supplies encoder signs and ticks/inch. */
public final class MecanumIMULocalizer implements Localizer {
    private final DcMotorEx[] wheels = new DcMotorEx[4];
    private final IMU imu;
    private final DriveCalibrationProfile profile;
    private int[] lastTicks;
    private double lastYaw, vf, vs, omega;
    private long lastTimeNanos;
    private MotionState state = MotionState.zero();

    public MecanumIMULocalizer(HardwareMap map, MecanumConfig config) {
        String[] names={config.frontLeftName.get(),config.frontRightName.get(),
                config.backLeftName.get(),config.backRightName.get()};
        DcMotorSimple.Direction[] dirs={config.frontLeftDirection.get(),config.frontRightDirection.get(),
                config.backLeftDirection.get(),config.backRightDirection.get()};
        profile=DriveCalibrationProfile.load(DriveCalibrationProfile.signature(names,dirs));
        // Some AutoTune procedures construct localizer BEFORE drivetrain.
        // SDK encoder position incorporates the motor direction; set it before first baseline.
        for(int i=0;i<4;i++){
            wheels[i]=map.get(DcMotorEx.class,names[i]);
            wheels[i].setDirection(dirs[i]);
        }
        imu=map.get(IMU.class,DriveCalibrationProfile.IMU_NAME);
        if(!imu.initialize(new IMU.Parameters(DriveCalibrationProfile.ORIENTATION)))
            throw new IllegalStateException("IMU init failed");
        setPose(Pose.zero());
    }
    private int[] readTicks(){
        int[] t=new int[4]; for(int i=0;i<4;i++) t[i]=wheels[i].getCurrentPosition(); return t;
    }
    private double yaw(){
        double h=imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        if(!Double.isFinite(h))throw new IllegalStateException("IMU yaw invalid");
        return h;
    }
    @Override public void setPose(Pose pose){
        lastTicks=readTicks();lastYaw=yaw();lastTimeNanos=System.nanoTime();
        vf=vs=omega=0;
        state=MotionState.ofTwist(pose,Twist.zero());
    }
    @Override public void update(){
        long now=System.nanoTime();
        double dt=(now-lastTimeNanos)/1e9;
        // No differentiation of multiple reads inside one very short SDK loop.
        if(dt<0.015)return;
        int[] t=readTicks(),d=new int[4];
        for(int i=0;i<4;i++)d[i]=t[i]-lastTicks[i];
        double h=yaw(),dh=Math.atan2(Math.sin(h-lastYaw),Math.cos(h-lastYaw));
        double f=profile.forwardTicks(d)/profile.forward;
        double s=profile.leftTicks(d)/profile.strafe;
        Pose next=state.pose().exp(new Twist(f,s,dh));
        // Light velocity-only filtering; never filter integrated position.
        double a=dt/(dt+0.045);
        vf+=a*(f/dt-vf);vs+=a*(s/dt-vs);omega+=a*(dh/dt-omega);
        state=MotionState.ofTwist(next,new Twist(vf,vs,omega));
        lastYaw=h;lastTicks=t;lastTimeNanos=now;
    }
    @Override public MotionState state(){return state;}
    @Override public void reset(){setPose(Pose.zero());}
}
