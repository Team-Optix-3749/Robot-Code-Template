package frc.robot.subsystems.drive;

import choreo.trajectory.SwerveSample;
import frc.robot.config.DriveConstants;
import frc.robot.config.RobotHardware;
import frc.robot.config.RuntimeConfig;
import frc.robot.utils.HolonomicAutoController;
import frc.robot.utils.MiscUtils;
import java.util.Arrays;
import java.util.concurrent.locks.ReentrantLock;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveDriveOdometry;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.system.Notifier;
import org.wpilib.system.Timer;

/** REV swerve control, high-rate odometry capture, and delegated pose estimation. */
public final class Drive extends SubsystemBase implements AutoCloseable {
  private static final int ROW_LENGTH = 10;

  private final GyroIO gyro;
  private final GyroInputsAutoLogged gyroInputs = new GyroInputsAutoLogged();
  private final ModuleIO[] modules;
  private final ModuleInputsAutoLogged[] inputs = new ModuleInputsAutoLogged[4];
  private final PIDController[] driveControllers = new PIDController[4],
      turnControllers = new PIDController[4];
  private final SwerveDriveKinematics kinematics =
      new SwerveDriveKinematics(DriveConstants.MODULE_TRANSLATIONS);
  private final SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
  private final SwerveModuleVelocity[] moduleStates = new SwerveModuleVelocity[4];
  private final double[] driveOutputs = new double[4];
  private final double[] turnOutputs = new double[4];
  private final PoseEstimation poseEstimation;
  private final SwerveDriveOdometry simulationOdometry;
  private final HolonomicAutoController autoController = new HolonomicAutoController();
  private final OdometrySampler sampler;
  private final OdometryInputsAutoLogged odometryInputs = new OdometryInputsAutoLogged();
  private final ReentrantLock ioLock = new ReentrantLock();
  private final Notifier notifier;
  private final double driveKV;
  private final boolean captureScalarRows;
  private final OdometrySampler.OdometryInputs emptyOdometryInputs =
      new OdometrySampler.OdometryInputs();
  private final RuntimeConfig.Mode mode;
  private ChassisVelocities requested = new ChassisVelocities(), measured = new ChassisVelocities();
  private boolean moving;
  private String fault = "";

  public Drive(RuntimeConfig.Mode mode) {
    this(gyroFor(mode), mode, true, modulesFor(mode));
  }

  public Drive(GyroIO gyro, RuntimeConfig.Mode mode, ModuleIO... modules) {
    this(gyro, mode, false, modules);
  }

  private Drive(GyroIO gyro, RuntimeConfig.Mode mode, boolean production, ModuleIO... modules) {
    if (modules.length != 4)
      throw new IllegalArgumentException("Drive requires FL, FR, BL, BR modules");
    this.mode = mode;
    this.gyro = gyro;
    this.modules = modules.clone();
    driveKV = DriveConstants.driveKV(mode);
    for (int i = 0; i < 4; i++) {
      inputs[i] = new ModuleInputsAutoLogged();
      modulePositions[i] = new SwerveModulePosition();
      moduleStates[i] = new SwerveModuleVelocity();
      driveControllers[i] = new PIDController(DriveConstants.driveKP(mode), 0, 0);
      turnControllers[i] = new PIDController(DriveConstants.turnKP(mode), 0, 0);
      turnControllers[i].enableContinuousInput(-Math.PI, Math.PI);
    }
    poseEstimation = new PoseEstimation(kinematics);
    simulationOdometry =
        mode == RuntimeConfig.Mode.SIM
            ? new SwerveDriveOdometry(kinematics, new Rotation2d(), positions())
            : null;
    captureScalarRows = !production || mode == RuntimeConfig.Mode.SIM;
    boolean sampled = production && mode == RuntimeConfig.Mode.REAL && RobotHardware.DRIVE_ENABLED;
    sampler =
        sampled ? new OdometrySampler(gyro, this.modules, Timer::getMonotonicTimestamp) : null;
    if (sampled) {
      notifier =
          new Notifier(
              () -> {
                if (!ioLock.tryLock()) return;
                try {
                  sampler.sample();
                } finally {
                  ioLock.unlock();
                }
              });
      notifier.setName("DriveOdometrySampler");
      notifier.startPeriodic(0.010);
    } else {
      notifier = null;
    }
  }

  private static GyroIO gyroFor(RuntimeConfig.Mode mode) {
    return switch (mode) {
      case REAL ->
          RobotHardware.DRIVE_ENABLED ? new GyroIOPigeon(RobotHardware.PIGEON_ID) : new GyroIO() {};
      case SIM -> new GyroIOSim();
      case REPLAY -> new GyroIO() {};
    };
  }

  private static ModuleIO[] modulesFor(RuntimeConfig.Mode mode) {
    ModuleIO[] modules = new ModuleIO[4];
    for (int i = 0; i < modules.length; i++) {
      modules[i] =
          switch (mode) {
            case REAL -> RobotHardware.DRIVE_ENABLED ? new ModuleIOSpark(i) : new ModuleIO() {};
            case SIM -> new ModuleIOSim();
            case REPLAY -> new ModuleIO() {};
          };
    }
    return modules;
  }

  public boolean driveRobotRelative(ChassisVelocities speeds) {
    if (speeds == null || !MiscUtils.allFinite(speeds.vx, speeds.vy, speeds.omega)) {
      stopModules();
      fault = "Non-finite drive request";
      return false;
    }
    double norm = Math.hypot(speeds.vx, speeds.vy);
    double factor = norm > DriveConstants.MAX_SPEED_MPS ? DriveConstants.MAX_SPEED_MPS / norm : 1;
    requested =
        new ChassisVelocities(
            speeds.vx * factor,
            speeds.vy * factor,
            Math.clamp(
                speeds.omega, -DriveConstants.MAX_OMEGA_RADPS, DriveConstants.MAX_OMEGA_RADPS));
    moving = true;
    fault = "";
    return true;
  }

  public boolean driveFieldRelative(double vxMps, double vyMps, double omegaRadPerSec) {
    return driveRobotRelative(
        new ChassisVelocities(vxMps, vyMps, omegaRadPerSec)
            .toRobotRelative(getPose().getRotation()));
  }

  public void stopModules() {
    requested = new ChassisVelocities();
    moving = false;
    for (int i = 0; i < 4; i++) {
      driveControllers[i].reset();
      turnControllers[i].reset();
    }
    ioLock.lock();
    try {
      for (var module : modules) module.setVoltage(0, 0);
    } finally {
      ioLock.unlock();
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
    return poseEstimation.getPose();
  }

  public PoseEstimation poseEstimation() {
    return poseEstimation;
  }

  private SwerveModulePosition[] positions() {
    for (int i = 0; i < 4; i++) {
      modulePositions[i].distance = inputs[i].drivePositionMeters;
      modulePositions[i].angle = Rotation2d.fromRadians(inputs[i].turnPositionRad);
    }
    return modulePositions;
  }

  private SwerveModuleVelocity[] states() {
    for (int i = 0; i < 4; i++) {
      moduleStates[i].velocity = inputs[i].driveVelocityMps;
      moduleStates[i].angle = Rotation2d.fromRadians(inputs[i].turnPositionRad);
    }
    return moduleStates;
  }

  public Pose2d getSimulationGroundTruth() {
    if (simulationOdometry == null)
      throw new IllegalStateException("Simulation odometry is only available in SIM mode");
    return simulationOdometry.getPose();
  }

  public ChassisVelocities getChassisSpeeds() {
    return new ChassisVelocities(measured.vx, measured.vy, measured.omega);
  }

  public boolean resetPose(Pose2d pose) {
    if (!HolonomicAutoController.isFinite(pose) || !isHealthy()) return false;
    stopModules();
    double now = Timer.getTimestamp();
    poseEstimation.reset(pose, now);
    if (simulationOdometry != null)
      simulationOdometry.resetPosition(
          Rotation2d.fromRadians(gyroInputs.yawRad), positions(), pose);
    resetAutoControllers();
    return true;
  }

  public String getFault() {
    return fault;
  }

  public boolean isHealthy() {
    return isScalarHealthy() && poseEstimation.hasFreshOdometry(Timer.getTimestamp());
  }

  private boolean isScalarHealthy() {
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
    ioLock.lock();
    try {
      for (var module : modules) success &= module.setBrakeMode(brake);
    } finally {
      ioLock.unlock();
    }
    Logger.recordOutput("Drive/BrakeConfigurationSuccess", success);
    return success;
  }

  @Override
  public void periodic() {
    double now = Timer.getTimestamp();
    ioLock.lock();
    try {
      gyro.updateInputs(gyroInputs);
      for (int i = 0; i < 4; i++) modules[i].updateInputs(inputs[i]);
      if (sampler != null) sampler.drainThrough(now, odometryInputs);
    } finally {
      ioLock.unlock();
    }
    Logger.processInputs("Drive/Gyro", gyroInputs);
    for (int i = 0; i < 4; i++) Logger.processInputs("Drive/Module" + i, inputs[i]);

    boolean scalarHealthy = isScalarHealthy();
    if (scalarHealthy) {
      measured = kinematics.toChassisVelocities(states());
      gyro.setSimYawRate(measured.omega);
    }

    if (mode == RuntimeConfig.Mode.REPLAY) {
      odometryInputs.count = 0;
      Logger.processInputs("Drive/Odometry", odometryInputs);
    } else if (sampler != null) {
      Logger.processInputs("Drive/Odometry", odometryInputs);
    } else if (captureScalarRows) {
      buildScalarRow(now, scalarHealthy);
      Logger.processInputs("Drive/Odometry", odometryInputs);
    } else {
      odometryInputs.count = 0;
      Arrays.fill(odometryInputs.samples, 0);
      Logger.processInputs("Drive/Odometry", odometryInputs);
    }

    boolean batchValid = validOdometryBatch(odometryInputs);
    int applied;
    if (batchValid) {
      applied = poseEstimation.update(now, scalarHealthy, odometryInputs);
    } else {
      odometryInputs.count = 0;
      applied = poseEstimation.update(now, false, emptyOdometryInputs);
    }
    if (scalarHealthy && simulationOdometry != null)
      simulationOdometry.update(Rotation2d.fromRadians(gyroInputs.yawRad), positions());

    boolean healthy = scalarHealthy && batchValid && poseEstimation.hasFreshOdometry(now);
    if (!healthy) {
      stopModules();
      fault =
          !scalarHealthy
              ? "Invalid/unconfigured/stale drivetrain inputs"
              : !batchValid ? "Invalid odometry batch" : "Stale drivetrain odometry";
    }
    if (RobotState.isDisabled()) stopModules();

    SwerveModuleVelocity[] targets =
        kinematics.toSwerveModuleVelocities(requested.discretize(RuntimeConfig.LOOP_SECONDS));
    targets =
        SwerveDriveKinematics.desaturateWheelVelocities(targets, DriveConstants.MAX_SPEED_MPS);
    for (int i = 0; i < 4; i++) {
      double driveVolts = 0, turnVolts = 0;
      if (moving && healthy) {
        double angle = targets[i].angle.getRadians();
        double velocity = targets[i].velocity;
        if (Math.abs(MiscUtils.angleErrorRadians(angle, inputs[i].turnPositionRad)) > Math.PI / 2) {
          angle += Math.PI;
          velocity = -velocity;
        }
        velocity *=
            Math.max(0, Math.cos(MiscUtils.angleErrorRadians(angle, inputs[i].turnPositionRad)));
        if (Math.abs(targets[i].velocity) < 1e-4) angle = inputs[i].turnPositionRad;
        driveVolts =
            driveControllers[i].calculate(inputs[i].driveVelocityMps, velocity)
                + driveKV * velocity;
        turnVolts = turnControllers[i].calculate(inputs[i].turnPositionRad, angle);
      }
      driveOutputs[i] = MiscUtils.voltageClamp(driveVolts);
      turnOutputs[i] = MiscUtils.voltageClamp(turnVolts);
    }
    ioLock.lock();
    try {
      for (int i = 0; i < 4; i++) modules[i].setVoltage(driveOutputs[i], turnOutputs[i]);
    } finally {
      ioLock.unlock();
    }

    for (int i = 0; i < 4; i++) {
      Logger.recordOutput("Drive/Module" + i + "/DriveOutputVolts", driveOutputs[i]);
      Logger.recordOutput("Drive/Module" + i + "/TurnOutputVolts", turnOutputs[i]);
    }
    Logger.recordOutput("Drive/Pose", getPose());
    Logger.recordOutput("Drive/MeasuredStates", states());
    Logger.recordOutput("Drive/TargetStates", targets);
    Logger.recordOutput("Drive/RequestedSpeeds", requested);
    Logger.recordOutput("Drive/MeasuredSpeeds", measured);
    Logger.recordOutput("Drive/Healthy", healthy);
    Logger.recordOutput("Drive/Fault", fault);
    Logger.recordOutput("Drive/RejectedVision", poseEstimation.rejectedVision());
    Logger.recordOutput("Drive/OdometrySampleCount", applied);
    double lastApplied = poseEstimation.lastAppliedTimestamp();
    Logger.recordOutput(
        "Drive/OdometryAgeSeconds", Double.isFinite(lastApplied) ? now - lastApplied : Double.NaN);
  }

  private boolean validOdometryBatch(OdometrySampler.OdometryInputs batch) {
    return batch != null
        && batch.samples != null
        && batch.samples.length == 32 * ROW_LENGTH
        && batch.count >= 0
        && batch.count <= batch.samples.length / ROW_LENGTH;
  }

  /** SIM and injected drives publish one scalar row per robot loop, never upsampled. */
  private void buildScalarRow(double now, boolean scalarHealthy) {
    odometryInputs.droppedSamples = 0;
    Arrays.fill(odometryInputs.samples, 0);
    if (!scalarHealthy) {
      odometryInputs.count = 0;
      return;
    }
    double[] samples = odometryInputs.samples;
    samples[0] = now;
    samples[1] = gyroInputs.yawRad;
    for (int i = 0; i < 4; i++) {
      samples[2 + i * 2] = inputs[i].drivePositionMeters;
      samples[3 + i * 2] = inputs[i].turnPositionRad;
    }
    odometryInputs.count = 1;
  }

  @Override
  public void close() {
    if (notifier != null) notifier.close();
    ioLock.lock();
    try {
      requested = new ChassisVelocities();
      moving = false;
      for (int i = 0; i < 4; i++) {
        modules[i].setVoltage(0, 0);
        modules[i].close();
      }
      gyro.close();
    } finally {
      ioLock.unlock();
    }
  }
}
