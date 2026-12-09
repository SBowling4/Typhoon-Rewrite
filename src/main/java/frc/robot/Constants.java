package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;

/** Robot-wide constants, including which AdvantageKit mode the code is running in. */
public final class Constants {
  private Constants() {}

  /**
   * Mode to use when not running on a real robot. SIM runs the code with no hardware (subsystems
   * use empty IO). REPLAY re-runs the code against a log file chosen with AdvantageScope.
   */
  public static final Mode simMode = Mode.SIM;

  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  public enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator (no hardware). */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }
}
