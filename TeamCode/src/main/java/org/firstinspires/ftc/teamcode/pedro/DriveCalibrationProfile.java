package org.firstinspires.ftc.teamcode.pedro;

import android.util.AtomicFile;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.util.Arrays;
import java.util.Properties;

/** Single source of truth for calibration and the Pedro localizer. */
public final class DriveCalibrationProfile {
    private static final String VERSION = "1";
    private static final String FILE = "FTC25879-drive-calibration.properties";
    public static final RevHubOrientationOnRobot.LogoFacingDirection IMU_LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    public static final RevHubOrientationOnRobot.UsbFacingDirection IMU_USB =
            RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD;
    public static final RevHubOrientationOnRobot ORIENTATION =
            new RevHubOrientationOnRobot(IMU_LOGO, IMU_USB);
    public static final String IMU_NAME = "imu";
    public static final String[] LABELS = {"FL", "FR", "BL", "BR"};

    public static String[] names() {
        return new String[]{RobotConfig.FRONT_LEFT, RobotConfig.FRONT_RIGHT,
                RobotConfig.BACK_LEFT, RobotConfig.BACK_RIGHT};
    }
    public static DcMotorSimple.Direction[] directions() {
        return new DcMotorSimple.Direction[]{RobotConfig.FL_DIRECTION, RobotConfig.FR_DIRECTION,
                RobotConfig.BL_DIRECTION, RobotConfig.BR_DIRECTION};
    }
    public static String signature(String[] names, DcMotorSimple.Direction[] directions) {
        return Arrays.toString(names) + "|" + Arrays.toString(directions)
                + "|" + IMU_NAME + "|" + IMU_LOGO + "|" + IMU_USB;
    }
    public static String signature() { return signature(names(), directions()); }
    public final String id;
    public final int[] signs;
    public final double forward, strafe;
    public DriveCalibrationProfile(String id, int[] signs, double forward, double strafe) {
        if (id == null || !id.matches("[0-9]+") || signs.length != 4
                || !validScale(forward) || !validScale(strafe))
            throw new IllegalArgumentException("Invalid calibration values");
        for (int s : signs) if (s != 1 && s != -1)
            throw new IllegalArgumentException("Invalid encoder sign");
        this.id = id;
        this.signs = signs.clone();
        this.forward = forward;
        this.strafe = strafe;
    }
    private static boolean validScale(double x) {
        return Double.isFinite(x) && x > 0.5 && x < 10000;
    }
    public static File file() { return AppUtil.getInstance().getSettingsFile(FILE); }
    public static DriveCalibrationProfile load() {
        return load(signature());
    }
    public static DriveCalibrationProfile load(String expectedSignature) {
        Properties p = new Properties();
        try (FileInputStream in = new AtomicFile(file()).openRead()) {
            p.load(in);
            if (!VERSION.equals(p.getProperty("version"))
                    || !expectedSignature.equals(p.getProperty("hardware")))
                throw new IOException("Hardware/IMU changed; recalibrate");
            if (!"PASS".equals(p.getProperty("validation")))
                throw new IOException("Calibration not validated");
            int[] signs = new int[4];
            for (int i = 0; i < 4; i++) signs[i] = Integer.parseInt(p.getProperty(LABELS[i]));
            return new DriveCalibrationProfile(p.getProperty("id"), signs,
                    Double.parseDouble(p.getProperty("forwardTicksPerInch")),
                    Double.parseDouble(p.getProperty("strafeTicksPerInch")));
        } catch (IOException | RuntimeException e) {
            throw new IllegalStateException("No valid drive profile. Run FTC Drive Calibration. " + e.getMessage(), e);
        }
    }
    public void save() throws IOException {
        Properties p = new Properties();
        p.setProperty("version", VERSION);
        p.setProperty("hardware", signature());
        p.setProperty("validation", "PASS");
        p.setProperty("id", id);
        for (int i = 0; i < 4; i++) p.setProperty(LABELS[i], Integer.toString(signs[i]));
        p.setProperty("forwardTicksPerInch", Double.toString(forward));
        p.setProperty("strafeTicksPerInch", Double.toString(strafe));
        File dest = file();
        File dir = dest.getParentFile();
        if (dir != null && !dir.isDirectory() && !dir.mkdirs()) throw new IOException("Cannot create settings directory");
        AtomicFile atomic = new AtomicFile(dest);
        FileOutputStream out = atomic.startWrite();
        try {
            p.store(out, "Validated FTC 25879 drive calibration; generate using OpMode");
            atomic.finishWrite(out);
        } catch (IOException | RuntimeException e) {
            atomic.failWrite(out);
            throw e;
        }
    }
    public double forwardTicks(int[] ticks) {
        return (signs[0]*ticks[0]+signs[1]*ticks[1]+signs[2]*ticks[2]+signs[3]*ticks[3])/4.0;
    }
    public double leftTicks(int[] ticks) {
        return (-signs[0]*ticks[0]+signs[1]*ticks[1]+signs[2]*ticks[2]-signs[3]*ticks[3])/4.0;
    }
}
