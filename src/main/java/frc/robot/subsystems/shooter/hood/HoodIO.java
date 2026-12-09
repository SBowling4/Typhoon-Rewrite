package frc.robot.subsystems.shooter.hood;

import org.littletonrobotics.junction.AutoLog;

/** Hardware interface for the hood motor. Positions are hood rotations (after gearing). */
public interface HoodIO {
  @AutoLog
  class HoodIOInputs {
    public boolean connected = false;
    public double positionRot = 0.0;
    public double velocityRotPerSec = 0.0;
    public double appliedVolts = 0.0;
    public double statorCurrentAmps = 0.0;
    public double supplyCurrentAmps = 0.0;
    public double tempCelsius = 0.0;
  }

  /** Reads the latest sensor values into {@code inputs}. */
  default void updateInputs(HoodIOInputs inputs) {}

  /** Runs closed-loop position control to a hood angle, in rotations. */
  default void setPosition(double positionRot) {}

  /** Runs the motor open loop at a voltage. */
  default void setVoltage(double volts) {}

  /** Tells the motor controller its current position is {@code positionRot} (used for zeroing). */
  default void resetPosition(double positionRot) {}

  default void stop() {}
}
