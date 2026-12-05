package frc.robot.subsystems.drive;

import frc.robot.utils.HolonomicAutoController;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.MathUtil;

/** Owns the WPILib pose estimate and bounded camera queue; only Drive feeds this class. */
public final class PoseEstimation {
  private record VisionMeasurement(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {}

  private static final int ROW_LENGTH = 10;
  private static final int BATCH_SAMPLE_LENGTH = 32 * ROW_LENGTH;

  private static final int MAX_QUEUED_VISION_MEASUREMENTS = 128;
  private static final double MAX_HISTORY_SECONDS = 1.4;
  private static final double FUTURE_TOLERANCE_SECONDS = 0.02;
  private static final double MAX_ODOMETRY_AGE_SECONDS = 0.1;
  private static final double MAX_WHEEL_JUMP_METERS = 2.0;
  private static final double MAX_YAW_JUMP_RADIANS = 1.0;

  /** Matches the estimator's internal pose history duration. */
  private static final double ESTIMATOR_HISTORY_SECONDS = 1.5;

  private final SwerveDrivePoseEstimator estimator;
  private final SwerveModulePosition[] positions = new SwerveModulePosition[4];
  private final SwerveModulePosition[] previousPositions = new SwerveModulePosition[4];
  private final List<VisionMeasurement> vision = new ArrayList<>();

  /** Timestamps of the samples retained by the current estimator history, oldest first. */
  private final ArrayDeque<Double> historyTimestamps = new ArrayDeque<>();

  private double lastAppliedTimestamp = Double.NaN;
  private double previousYaw = Double.NaN;
  private double lastFusedVisionTimestamp = Double.NEGATIVE_INFINITY;
  private double discardCutoff = Double.NEGATIVE_INFINITY;
  private double historyStart = Double.NEGATIVE_INFINITY;
  private boolean hasBaseline;
  private boolean valid;
  private long rejectedVision;

  PoseEstimation(SwerveDriveKinematics kinematics) {
    for (int i = 0; i < 4; i++) {
      positions[i] = new SwerveModulePosition();
      previousPositions[i] = new SwerveModulePosition();
    }
    estimator = new SwerveDrivePoseEstimator(kinematics, new Rotation2d(), positions, new Pose2d());
  }

  public Pose2d getPose() {
    return estimator.getEstimatedPosition();
  }

  long rejectedVision() {
    return rejectedVision;
  }

  double lastAppliedTimestamp() {
    return lastAppliedTimestamp;
  }

  boolean hasFreshOdometry(double nowSeconds) {
    return valid
        && Double.isFinite(lastAppliedTimestamp)
        && nowSeconds >= lastAppliedTimestamp
        && nowSeconds - lastAppliedTimestamp <= MAX_ODOMETRY_AGE_SECONDS;
  }

  void reset(Pose2d pose, double nowSeconds) {
    discardCutoff = Math.max(discardCutoff, nowSeconds);
    hasBaseline = false;
    // The requested pose is held and the previous freshness timestamp is retained until a new
    // baseline arrives or that timestamp expires.
    estimator.resetPose(pose);
    clearHistory();
    synchronized (vision) {
      vision.clear();
    }
  }

  int update(double nowSeconds, boolean scalarHealthy, OdometrySampler.OdometryInputs batch) {
    if (!Double.isFinite(nowSeconds)
        || batch == null
        || batch.samples == null
        || batch.samples.length != BATCH_SAMPLE_LENGTH
        || batch.count < 0
        || batch.count > batch.samples.length / ROW_LENGTH) {
      return 0;
    }
    if (!scalarHealthy) {
      hasBaseline = false;
      valid = false;
      discardCutoff = Math.max(discardCutoff, nowSeconds);
      synchronized (vision) {
        vision.clear();
      }
      return 0;
    }
    if (valid
        && Double.isFinite(lastAppliedTimestamp)
        && nowSeconds - lastAppliedTimestamp > MAX_ODOMETRY_AGE_SECONDS) {
      // Stale input invalidates the baseline; a fresh row may reseed it below.
      hasBaseline = false;
      valid = false;
    }
    int applied = 0;
    for (int row = 0; row < batch.count; row++) {
      int offset = row * ROW_LENGTH;
      double timestamp = batch.samples[offset];
      if (!Double.isFinite(timestamp)
          || (Double.isFinite(lastAppliedTimestamp) && timestamp <= lastAppliedTimestamp)) continue;
      if (timestamp <= discardCutoff || timestamp > nowSeconds) continue;
      if (!Double.isFinite(batch.samples[offset + 1])) continue;
      boolean rowValid = true;
      for (int i = 0; i < 4; i++) {
        double distance = batch.samples[offset + 2 + i * 2];
        double angle = batch.samples[offset + 3 + i * 2];
        positions[i].distance = distance;
        positions[i].angle = Rotation2d.fromRadians(angle);
        if (!Double.isFinite(distance) || !Double.isFinite(angle)) rowValid = false;
      }
      if (!rowValid) continue;

      Rotation2d yaw = Rotation2d.fromRadians(batch.samples[offset + 1]);
      boolean stale =
          hasBaseline
              && Double.isFinite(lastAppliedTimestamp)
              && timestamp - lastAppliedTimestamp > MAX_ODOMETRY_AGE_SECONDS;
      boolean jump = hasBaseline && hasJump(yaw);
      if (stale || jump) {
        // Rebaseline at this row; the held pose does not move.
        hasBaseline = false;
      }

      if (hasBaseline) {
        estimator.updateWithTime(timestamp, yaw, positions);
        recordHistorySample(timestamp);
      } else {
        estimator.resetPosition(yaw, positions, estimator.getEstimatedPosition());
        hasBaseline = true;
        dropQueuedVision();
        clearHistory();
        estimator.updateWithTime(timestamp, yaw, positions);
        recordHistorySample(timestamp);
      }
      applyVisionThrough(timestamp, nowSeconds);
      for (int i = 0; i < 4; i++) {
        previousPositions[i].distance = positions[i].distance;
        previousPositions[i].angle = positions[i].angle;
      }
      previousYaw = yaw.getRadians();
      lastAppliedTimestamp = timestamp;
      valid = true;
      applied++;
    }
    return applied;
  }

  private boolean hasJump(Rotation2d yaw) {
    if (Double.isFinite(previousYaw)) {
      double delta = MathUtil.angleModulus(yaw.getRadians() - previousYaw);
      if (Math.abs(delta) > MAX_YAW_JUMP_RADIANS) return true;
    }
    for (int i = 0; i < 4; i++) {
      if (Math.abs(positions[i].distance - previousPositions[i].distance) > MAX_WHEEL_JUMP_METERS)
        return true;
    }
    return false;
  }

  public void addVisionMeasurement(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {
    boolean validMeasurement =
        HolonomicAutoController.isFinite(pose) && Double.isFinite(timestamp) && stdDevs != null;
    if (validMeasurement)
      for (int i = 0; i < 3; i++) {
        double value = stdDevs.get(i, 0);
        validMeasurement &=
            value > 0 && (Double.isFinite(value) || (i == 2 && value == Double.POSITIVE_INFINITY));
      }
    if (!validMeasurement) {
      rejectedVision++;
      return;
    }
    synchronized (vision) {
      if (vision.size() >= MAX_QUEUED_VISION_MEASUREMENTS) {
        vision.remove(0);
        rejectedVision++;
      }
      vision.add(new VisionMeasurement(pose, timestamp, stdDevs.copy()));
    }
  }

  /** Fuses pending camera measurements in timestamp order for the current odometry row. */
  private void applyVisionThrough(double rowTimestamp, double nowSeconds) {
    synchronized (vision) {
      while (true) {
        int bestIndex = -1;
        for (int i = 0; i < vision.size(); i++) {
          VisionMeasurement candidate = vision.get(i);
          if (candidate.timestamp() > rowTimestamp) continue;
          if (bestIndex < 0 || candidate.timestamp() < vision.get(bestIndex).timestamp()) {
            bestIndex = i;
          }
        }
        if (bestIndex < 0) break;
        VisionMeasurement next = vision.remove(bestIndex);
        double age = nowSeconds - next.timestamp();
        if (age < -FUTURE_TOLERANCE_SECONDS
            || age > MAX_HISTORY_SECONDS
            || next.timestamp() <= discardCutoff
            || next.timestamp() <= lastFusedVisionTimestamp
            || next.timestamp() < historyStart) {
          rejectedVision++;
          continue;
        }
        estimator.addVisionMeasurement(next.pose(), next.timestamp(), next.stdDevs());
        lastFusedVisionTimestamp = next.timestamp();
      }
    }
  }

  /** Mirrors the estimator history so vision older than it is rejected instead of rewinding. */
  private void recordHistorySample(double timestamp) {
    historyTimestamps.addLast(timestamp);
    while (historyTimestamps.size() > 1
        && timestamp - historyTimestamps.peekFirst() >= ESTIMATOR_HISTORY_SECONDS) {
      historyTimestamps.removeFirst();
    }
    historyStart = historyTimestamps.peekFirst();
  }

  /** Clears the mirrored history whenever the estimator's own history is cleared. */
  private void clearHistory() {
    historyTimestamps.clear();
    historyStart = Double.NEGATIVE_INFINITY;
  }

  private void dropQueuedVision() {
    synchronized (vision) {
      rejectedVision += vision.size();
      vision.clear();
    }
  }
}
