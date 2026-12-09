package frc.robot.util;

import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class TunablePIDF {
  private final LoggedNetworkNumber kPSubscriber;
  private final LoggedNetworkNumber kISubscriber;
  private final LoggedNetworkNumber kDSubscriber;
  private final LoggedNetworkNumber kSSubscriber;
  private final LoggedNetworkNumber kGSubscriber;
  private final LoggedNetworkNumber kVSubscriber;
  private final LoggedNetworkNumber kASubscriber;

  private static final double EPSILON = 1e-6;

  /** Record that contains all gains for the PIDF, and if they have changed */
  public record TunablePIDFGains(
      boolean hasChanged,
      double kP,
      double kI,
      double kD,
      double kS,
      double kG,
      double kV,
      double kA) {}

  private TunablePIDFGains lastGains = new TunablePIDFGains(false, 0, 0, 0, 0, 0, 0, 0);

  /**
   * Constructs a set of tunable NetworkTables numbers for all PID and Feedforward gains. Values are
   * published under /Tuning/{prefix}/Gains and are recorded by AdvantageKit, so they replay.
   *
   * @param prefix the prefix to be used for gains storing in NT
   */
  public TunablePIDF(String prefix) {
    prefix += "/Gains";
    kPSubscriber = new LoggedNetworkNumber("/Tuning/" + prefix + "/kP", 0.0);
    kISubscriber = new LoggedNetworkNumber("/Tuning/" + prefix + "/kI", 0.0);
    kDSubscriber = new LoggedNetworkNumber("/Tuning/" + prefix + "/kD", 0.0);
    kSSubscriber = new LoggedNetworkNumber("/Tuning/" + prefix + "/kS", 0.0);
    kGSubscriber = new LoggedNetworkNumber("/Tuning/" + prefix + "/kG", 0.0);
    kVSubscriber = new LoggedNetworkNumber("/Tuning/" + prefix + "/kV", 0.0);
    kASubscriber = new LoggedNetworkNumber("/Tuning/" + prefix + "/kA", 0.0);
  }

  /**
   * Gets all of the tuned PIDF gains.
   *
   * @return record of gains and if they have changed
   */
  public TunablePIDFGains getGains() {

    double kP = kPSubscriber.get();
    double kI = kISubscriber.get();
    double kD = kDSubscriber.get();
    double kS = kSSubscriber.get();
    double kG = kGSubscriber.get();
    double kV = kVSubscriber.get();
    double kA = kASubscriber.get();

    boolean hasChanged =
        Math.abs(lastGains.kP() - kP) > EPSILON
            || Math.abs(lastGains.kI() - kI) > EPSILON
            || Math.abs(lastGains.kD() - kD) > EPSILON
            || Math.abs(lastGains.kS() - kS) > EPSILON
            || Math.abs(lastGains.kG() - kG) > EPSILON
            || Math.abs(lastGains.kV() - kV) > EPSILON
            || Math.abs(lastGains.kA() - kA) > EPSILON;

    TunablePIDFGains gains = new TunablePIDFGains(hasChanged, kP, kI, kD, kS, kG, kV, kA);
    lastGains = gains;

    return gains;
  }
}
