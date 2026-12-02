package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

/**
 * Pedro 3 AutoTune registration for Team 25879.
 * Uses the SAME four-drive-encoder + IMU localizer as Constants.create().
 * No Pinpoint, dead wheels or AprilTag camera needed.
 */
public class Tuning {
    @Tuner
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner(
                map -> new MecanumIMULocalizer(map, Constants.drivetrainConfig),
                map -> new Mecanum(map, Constants.drivetrainConfig));
    }

    @Tuner
    public static Procedure tests() {
        return new Tests(
                map -> new Mecanum(map, Constants.drivetrainConfig),
                map -> new MecanumIMULocalizer(map, Constants.drivetrainConfig),
                () -> new Foresight(Constants.foresightConfig));
    }
}
