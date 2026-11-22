package frc.robot.utils;

/** A valid reference need not come from homing. Assumed zero is never logged as verified home. */
public enum ReferenceSource {
  UNREFERENCED,
  ABSOLUTE_SENSOR,
  RECONSTRUCTED_ABSOLUTE,
  VERIFIED_HOME,
  MANUAL_ASSUMPTION
}
