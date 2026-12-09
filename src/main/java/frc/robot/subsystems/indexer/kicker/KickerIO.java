package frc.robot.subsystems.indexer.kicker;

import org.littletonrobotics.junction.AutoLog;

/** Hardware interface for the kicker motor. */
public interface KickerIO {
  @AutoLog
  class KickerIOInputs {
    public boolean connected = false;
    public double velocityRotPerSec = 0.0;
    public double appliedVolts = 0.0;
    public double statorCurrentAmps = 0.0;
    public double supplyCurrentAmps = 0.0;
    public double tempCelsius = 0.0;
  }

  /** Reads the latest sensor values into {@code inputs}. */
  default void updateInputs(KickerIOInputs inputs) {}

  /** Runs the motor open loop at a duty cycle (-1 to 1). */
  default void setDutyCycle(double dutyCycle) {}

  default void stop() {}
}
