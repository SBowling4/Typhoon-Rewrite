package frc.robot.subsystems.shooter.flywheel;

import org.littletonrobotics.junction.AutoLog;

/** Hardware interface for the two flywheel motors (front = right motor, back = left motor). */
public interface FlywheelIO {
  @AutoLog
  class FlywheelIOInputs {
    public boolean frontConnected = false;
    public double frontVelocityRotPerSec = 0.0;
    public double frontAppliedVolts = 0.0;
    public double frontStatorCurrentAmps = 0.0;
    public double frontSupplyCurrentAmps = 0.0;
    public double frontTempCelsius = 0.0;

    public boolean backConnected = false;
    public double backVelocityRotPerSec = 0.0;
    public double backAppliedVolts = 0.0;
    public double backStatorCurrentAmps = 0.0;
    public double backSupplyCurrentAmps = 0.0;
    public double backTempCelsius = 0.0;
  }

  /** Reads the latest sensor values into {@code inputs}. */
  default void updateInputs(FlywheelIOInputs inputs) {}

  /** Runs both wheels at closed-loop velocity targets, in rotations per second. */
  default void setVelocity(double frontRotPerSec, double backRotPerSec) {}

  /** Runs only the front wheel at a duty cycle (-1 to 1). The back wheel is left as it was. */
  default void setFrontDutyCycle(double dutyCycle) {}

  /** Stops the front wheel. The back wheel is left as it was. */
  default void stopFront() {}
}
