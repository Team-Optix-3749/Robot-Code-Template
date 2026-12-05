package frc.robot.config;

/**
 * Uncommissioned example IDs; enable a device group only after verifying IDs, gearing, offsets,
 * limits, and polarity (simulation ignores these flags).
 */
public final class RobotHardware {
  private RobotHardware() {}

  public static final boolean DRIVE_ENABLED = false;
  public static final boolean ROLLER_ENABLED = false;
  public static final boolean FEEDER_ENABLED = false;
  public static final boolean ELEVATOR_ENABLED = false;
  public static final boolean ARM_ENABLED = false;
  public static final boolean POWER_DISTRIBUTION_ENABLED = false;
  public static final org.wpilib.hardware.bus.CANPort DRIVE_CAN_PORT =
      org.wpilib.hardware.bus.CANPort.CAN_S0;
  public static final org.wpilib.hardware.bus.CANPort MECHANISM_CAN_PORT =
      org.wpilib.hardware.bus.CANPort.CAN_S0;
  public static final int PDH_ID = 1;
  public static final int PIGEON_ID = 41;
  // FL, FR, BL, BR. These are examples, not a hardware calibration.
  public static final int[] DRIVE_IDS = {2, 4, 6, 8};
  public static final int[] TURN_IDS = {3, 5, 7, 9};
  public static final int[] CANCODER_IDS = {11, 12, 13, 14};
  public static final int ROLLER_ID = 20;
  public static final int FEEDER_ID = 21;
  public static final int ELEVATOR_ID = 22;
  public static final int ELEVATOR_REFERENCE_DIO = 0;
  public static final int ARM_ID = 23;
}
