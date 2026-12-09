package frc.robot.subsystems.intake.deploy;

import org.littletonrobotics.junction.AutoLog;

/** Hardware interface for the intake deploy arm (leader + follower motors, absolute encoder). */
public interface DeployIO {
  @AutoLog
  class DeployIOInputs {
    public boolean leaderConnected = false;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
    public double tempCelsius = 0.0;

    public boolean followerConnected = false;
    public double followerCurrentAmps = 0.0;
    public double followerTempCelsius = 0.0;

    public boolean encoderConnected = false;

    /** Raw absolute encoder reading, 0 to 1 rotation (wraps). */
    public double encoderRawRot = 0.0;
  }

  /** Reads the latest sensor values into {@code inputs}. */
  default void updateInputs(DeployIOInputs inputs) {}

  /** Runs the arm open loop at a voltage (the follower mirrors the leader). */
  default void setVoltage(double volts) {}

  default void stop() {}
}
