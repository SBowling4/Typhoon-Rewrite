package frc.robot.subsystems.intake.roller;

import org.littletonrobotics.junction.AutoLog;

/** Hardware interface for the intake roller motor. Velocities are motor RPM. */
public interface RollerIO {
  @AutoLog
  class RollerIOInputs {
    public boolean connected = false;
    public double velocityRPM = 0.0;
    public double appliedVolts = 0.0;
    public double busVoltage = 0.0;
    public double currentAmps = 0.0;
    public double tempCelsius = 0.0;
  }

  /** Reads the latest sensor values into {@code inputs}. */
  default void updateInputs(RollerIOInputs inputs) {}

  /** Runs closed-loop velocity control, in motor RPM. */
  default void setVelocity(double velocityRPM) {}

  default void stop() {}
}
