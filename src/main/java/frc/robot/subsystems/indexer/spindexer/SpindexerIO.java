package frc.robot.subsystems.indexer.spindexer;

import org.littletonrobotics.junction.AutoLog;

/** Hardware interface for the spindexer motor. Velocities are motor RPM. */
public interface SpindexerIO {
  @AutoLog
  class SpindexerIOInputs {
    public boolean connected = false;
    public double velocityRPM = 0.0;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
    public double tempCelsius = 0.0;
  }

  /** Reads the latest sensor values into {@code inputs}. */
  default void updateInputs(SpindexerIOInputs inputs) {}

  /** Runs the motor open loop at a duty cycle (-1 to 1). */
  default void setDutyCycle(double dutyCycle) {}

  default void stop() {}
}
