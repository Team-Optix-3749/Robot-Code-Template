package frc.robot.subsystems.swerve.gyro;

import com.ctre.phoenix6.configs.GyroTrimConfigs;

import edu.wpi.first.math.geometry.Rotation3d;

public class GyroConstants {
    public static final Rotation3d MOUNT_ORIENTATION = new Rotation3d(90, 0, 0);
    public static final GyroTrimConfigs TRIM_CONFIG = new GyroTrimConfigs().withGyroScalarX(-1.21);
}
