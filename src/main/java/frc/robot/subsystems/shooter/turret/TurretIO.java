package frc.robot.subsystems.shooter.turret;

import org.littletonrobotics.junction.AutoLog;

/**
 * Hardware interface for the turret motor and its absolute encoder. Motor positions are turret
 * rotations in the motor frame (after gearing).
 */
public interface TurretIO {
  @AutoLog
  class TurretIOInputs {
    public boolean motorConnected = false;
    public double motorPositionRot = 0.0;
    public double motorVelocityRotPerSec = 0.0;
    public double appliedVolts = 0.0;
    public double statorCurrentAmps = 0.0;
    public double supplyCurrentAmps = 0.0;
    public double tempCelsius = 0.0;

    public boolean encoderConnected = false;

    /** Raw absolute encoder reading, 0 to 1 rotation (wraps). */
    public double encoderRawRot = 0.0;
  }

  /** Reads the latest sensor values into {@code inputs}. */
  default void updateInputs(TurretIOInputs inputs) {}

  /**
   * Runs Motion Magic to a motor-frame position, in rotations, with an added feedforward voltage.
   */
  default void setPosition(double positionRot, double feedforwardVolts) {}

  /** Runs the motor open loop at a duty cycle (-1 to 1). */
  default void setDutyCycle(double dutyCycle) {}

  /** Tells the motor controller its current position is {@code positionRot} (seeding). */
  default void setMotorPosition(double positionRot) {}

  /** Applies new slot 0 gains. */
  default void setGains(double kP, double kD, double kS, double kV) {}

  default void stop() {}
}
