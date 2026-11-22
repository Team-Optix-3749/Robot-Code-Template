package frc.robot.subsystems.drive;

import choreo.trajectory.SwerveSample;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.config.AutoDriveConfig;
import frc.robot.config.DriveConstants;
import frc.robot.config.RuntimeConfig;
import frc.robot.utils.HolonomicAutoController;
import frc.robot.utils.MiscUtils;
import java.util.ArrayDeque;
import org.littletonrobotics.junction.Logger;

/** REV swerve, CANcoder steering, measured odometry and bounded vision fusion. */
public final class Drive extends SubsystemBase implements AutoCloseable {
  private record VisionMeasurement(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {}

  private final GyroIO gyro;
  private final GyroInputsAutoLogged gyroInputs = new GyroInputsAutoLogged();
  private final ModuleIO[] modules;
  private final ModuleInputsAutoLogged[] inputs = new ModuleInputsAutoLogged[4];
  private final PIDController[] driveControllers = new PIDController[4],
      turnControllers = new PIDController[4];
  private final SwerveDriveKinematics kinematics =
      new SwerveDriveKinematics(DriveConstants.MODULE_TRANSLATIONS);
  private final SwerveDrivePoseEstimator estimator;
  private final SwerveDriveOdometry simulationOdometry;
  private final HolonomicAutoController autoController = new HolonomicAutoController();
  private final ArrayDeque<VisionMeasurement> vision = new ArrayDeque<>();
  private final double driveKV;
  private ChassisSpeeds requested = new ChassisSpeeds(), measured = new ChassisSpeeds();
  private boolean moving;
  private String fault = "";
  private long rejectedVision;

  public Drive(GyroIO gyro, RuntimeConfig.Mode mode, ModuleIO... modules) {
    if (modules.length != 4)
      throw new IllegalArgumentException("Drive requires FL, FR, BL, BR modules");
    this.gyro = gyro;
    this.modules = modules.clone();
    driveKV = DriveConstants.driveKV(mode);
    for (int i = 0; i < 4; i++) {
      inputs[i] = new ModuleInputsAutoLogged();
      driveControllers[i] = new PIDController(DriveConstants.driveKP(mode), 0, 0);
      turnControllers[i] = new PIDController(DriveConstants.turnKP(mode), 0, 0);
      turnControllers[i].enableContinuousInput(-Math.PI, Math.PI);
    }
    estimator =
        new SwerveDrivePoseEstimator(kinematics, new Rotation2d(), positions(), new Pose2d());
    simulationOdometry = new SwerveDriveOdometry(kinematics, new Rotation2d(), positions());
  }

  public boolean driveRobotRelative(ChassisSpeeds speeds) {
    if (speeds == null
        || !MiscUtils.allFinite(
            speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, speeds.omegaRadiansPerSecond)) {
      stopModules();
      fault = "Non-finite drive request";
      return false;
    }
    double norm = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
    double factor = norm > DriveConstants.MAX_SPEED_MPS ? DriveConstants.MAX_SPEED_MPS / norm : 1;
    requested =
        new ChassisSpeeds(
            speeds.vxMetersPerSecond * factor,
            speeds.vyMetersPerSecond * factor,
            MathUtil.clamp(
                speeds.omegaRadiansPerSecond,
                -DriveConstants.MAX_OMEGA_RADPS,
                DriveConstants.MAX_OMEGA_RADPS));
    moving = true;
    fault = "";
    return true;
  }

  public boolean driveFieldRelative(double vxMps, double vyMps, double omegaRadPerSec) {
    return driveRobotRelative(
        ChassisSpeeds.fromFieldRelativeSpeeds(
            vxMps, vyMps, omegaRadPerSec, getPose().getRotation()));
  }

  public void stopModules() {
    requested = new ChassisSpeeds();
    moving = false;
    for (int i = 0; i < 4; i++) {
      modules[i].setVoltage(0, 0);
      driveControllers[i].reset();
      turnControllers[i].reset();
    }
  }

  public void driveToSample(SwerveSample target) {
    if (!HolonomicAutoController.isFinite(target) || !isHealthy()) {
      stopModules();
      return;
    }
    driveRobotRelative(autoController.calculate(getPose(), target));
  }

  public void resetAutoControllers() {
    autoController.reset();
  }

  public Pose2d getPose() {
    return estimator.getEstimatedPosition();
  }

  public Pose2d getSimulationGroundTruth() {
    return simulationOdometry.getPoseMeters();
  }

  public ChassisSpeeds getChassisSpeeds() {
    return new ChassisSpeeds(
        measured.vxMetersPerSecond, measured.vyMetersPerSecond, measured.omegaRadiansPerSecond);
  }

  public boolean resetPose(Pose2d pose) {
    if (!HolonomicAutoController.isFinite(pose) || !isHealthy()) return false;
    stopModules();
    synchronized (vision) {
      vision.clear();
    }
    estimator.resetPosition(Rotation2d.fromRadians(gyroInputs.yawRad), positions(), pose);
    simulationOdometry.resetPosition(Rotation2d.fromRadians(gyroInputs.yawRad), positions(), pose);
    resetAutoControllers();
    return true;
  }

  public String getFault() {
    return fault;
  }

  public boolean isHealthy() {
    if (!gyroInputs.connected
        || !MiscUtils.allFinite(
            gyroInputs.yawRad, gyroInputs.yawVelocityRadPerSec, gyroInputs.latencySeconds)
        || gyroInputs.latencySeconds > DriveConstants.MAX_SIGNAL_LATENCY_SECONDS
        || gyroInputs.latencySeconds < 0) return false;
    for (var input : inputs) {
      if (!input.driveConnected
          || !input.turnConnected
          || !input.absoluteConnected
          || !input.configured
          || input.hardwareFault
          || input.resetDetected
          || !MiscUtils.allFinite(
              input.drivePositionMeters,
              input.driveVelocityMps,
              input.turnPositionRad,
              input.turnVelocityRadPerSec,
              input.driveAppliedVolts,
              input.turnAppliedVolts,
              input.driveCurrentAmps,
              input.turnCurrentAmps,
              input.absoluteLatencySeconds)
          || input.absoluteLatencySeconds > DriveConstants.MAX_SIGNAL_LATENCY_SECONDS
          || input.absoluteLatencySeconds < 0) return false;
    }
    return true;
  }

  public boolean setBrakeMode(boolean brake) {
    boolean success = true;
    for (var module : modules) success &= module.setBrakeMode(brake);
    Logger.recordOutput("Drive/BrakeConfigurationSuccess", success);
    return success;
  }

  /** Vision is consumed at the next odometry update, never from an asynchronous camera callback. */
  public void addVisionMeasurement(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {
    boolean valid =
        HolonomicAutoController.isFinite(pose) && Double.isFinite(timestamp) && stdDevs != null;
    if (valid)
      for (int i = 0; i < 3; i++) {
        double value = stdDevs.get(i, 0);
        valid &=
            value > 0 && (Double.isFinite(value) || (i == 2 && value == Double.POSITIVE_INFINITY));
      }
    synchronized (vision) {
      if (!valid) {
        rejectedVision++;
        return;
      }
      if (vision.size() >= AutoDriveConfig.MAX_QUEUED_VISION_MEASUREMENTS) {
        vision.removeFirst();
        rejectedVision++;
      }
      vision.addLast(new VisionMeasurement(pose, timestamp, stdDevs.copy()));
    }
  }

  private SwerveModulePosition[] positions() {
    SwerveModulePosition[] positions = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++)
      positions[i] =
          new SwerveModulePosition(
              inputs[i].drivePositionMeters, Rotation2d.fromRadians(inputs[i].turnPositionRad));
    return positions;
  }

  private SwerveModuleState[] states() {
    SwerveModuleState[] states = new SwerveModuleState[4];
    for (int i = 0; i < 4; i++)
      states[i] =
          new SwerveModuleState(
              inputs[i].driveVelocityMps, Rotation2d.fromRadians(inputs[i].turnPositionRad));
    return states;
  }

  @Override
  public void periodic() {
    gyro.updateInputs(gyroInputs);
    Logger.processInputs("Drive/Gyro", gyroInputs);
    for (int i = 0; i < 4; i++) {
      modules[i].updateInputs(inputs[i]);
      Logger.processInputs("Drive/Module" + i, inputs[i]);
    }
    // All inputs, including replay values, are processed before odometry or control uses them.
    if (isHealthy()) {
      measured = kinematics.toChassisSpeeds(states());
      gyro.setSimYawRate(measured.omegaRadiansPerSecond);
      estimator.updateWithTime(
          Timer.getTimestamp(), Rotation2d.fromRadians(gyroInputs.yawRad), positions());
      simulationOdometry.update(Rotation2d.fromRadians(gyroInputs.yawRad), positions());
      synchronized (vision) {
        while (!vision.isEmpty()) {
          var next = vision.removeFirst();
          double age = Timer.getTimestamp() - next.timestamp();
          if (age < -0.02 || age > 1.4) {
            rejectedVision++;
            continue;
          }
          estimator.addVisionMeasurement(next.pose(), next.timestamp(), next.stdDevs());
        }
      }
    } else {
      stopModules();
      fault = "Invalid/unconfigured/stale drivetrain inputs";
      synchronized (vision) {
        vision.clear();
      }
    }
    if (DriverStation.isDisabled()) stopModules();
    SwerveModuleState[] targets =
        kinematics.toSwerveModuleStates(
            ChassisSpeeds.discretize(requested, RuntimeConfig.LOOP_SECONDS));
    SwerveDriveKinematics.desaturateWheelSpeeds(targets, DriveConstants.MAX_SPEED_MPS);
    for (int i = 0; i < 4; i++) {
      double driveVolts = 0, turnVolts = 0;
      if (moving && isHealthy()) {
        double angle = targets[i].angle.getRadians();
        double error = MiscUtils.angleErrorRadians(angle, inputs[i].turnPositionRad);
        double velocity = targets[i].speedMetersPerSecond;
        if (Math.abs(error) > Math.PI / 2) {
          angle += Math.PI;
          velocity = -velocity;
        }
        velocity *=
            Math.max(0, Math.cos(MiscUtils.angleErrorRadians(angle, inputs[i].turnPositionRad)));
        if (Math.abs(targets[i].speedMetersPerSecond) < 1e-4) angle = inputs[i].turnPositionRad;
        driveVolts =
            driveControllers[i].calculate(inputs[i].driveVelocityMps, velocity)
                + driveKV * velocity;
        turnVolts = turnControllers[i].calculate(inputs[i].turnPositionRad, angle);
      }
      double guardedDrive = MiscUtils.voltageClamp(driveVolts);
      double guardedTurn = MiscUtils.voltageClamp(turnVolts);
      modules[i].setVoltage(guardedDrive, guardedTurn);
      Logger.recordOutput("Drive/Module" + i + "/DriveOutputVolts", guardedDrive);
      Logger.recordOutput("Drive/Module" + i + "/TurnOutputVolts", guardedTurn);
    }
    Logger.recordOutput("Drive/Pose", getPose());
    Logger.recordOutput("Drive/MeasuredStates", states());
    Logger.recordOutput("Drive/TargetStates", targets);
    Logger.recordOutput("Drive/RequestedSpeeds", requested);
    Logger.recordOutput("Drive/MeasuredSpeeds", measured);
    Logger.recordOutput("Drive/Healthy", isHealthy());
    Logger.recordOutput("Drive/Fault", fault);
    Logger.recordOutput("Drive/RejectedVision", rejectedVision);
  }

  @Override
  public void close() {
    stopModules();
    for (var module : modules) module.close();
    gyro.close();
  }
}
