package frc.robot.subsystems.shooter.flywheel;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;

/**
 * Physics sim of the two flywheels. Velocity control mimics the TalonFX VelocityVoltage loop using
 * the same gains (kS + kV feedforward, PID in volts per rot/s).
 */
public class FlywheelIOSim implements FlywheelIO {
  // Estimates: update these to match the real mechanism
  private static final DCMotor MOTOR = DCMotor.getKrakenX60(1);
  private static final double GEARING = 1.0;
  private static final double MOI_KG_M2 = 0.004;

  private static final double LOOP_PERIOD_SECS = 0.02;

  private enum ControlMode {
    OFF,
    VELOCITY,
    DUTY_CYCLE
  }

  private final Wheel front =
      new Wheel(
          FlywheelConstants.frontkP,
          FlywheelConstants.frontkI,
          FlywheelConstants.frontkD,
          FlywheelConstants.frontkS,
          FlywheelConstants.frontkV);
  private final Wheel back =
      new Wheel(
          FlywheelConstants.backkP,
          FlywheelConstants.backkI,
          FlywheelConstants.backkD,
          FlywheelConstants.backkS,
          FlywheelConstants.backkV);

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    front.update();
    back.update();

    inputs.frontConnected = true;
    inputs.frontVelocityRotPerSec = front.velocityRotPerSec();
    inputs.frontAppliedVolts = front.appliedVolts;
    inputs.frontStatorCurrentAmps = Math.abs(front.sim.getCurrentDrawAmps());
    inputs.frontSupplyCurrentAmps =
        Math.abs(front.sim.getCurrentDrawAmps() * front.appliedVolts) / 12.0;

    inputs.backConnected = true;
    inputs.backVelocityRotPerSec = back.velocityRotPerSec();
    inputs.backAppliedVolts = back.appliedVolts;
    inputs.backStatorCurrentAmps = Math.abs(back.sim.getCurrentDrawAmps());
    inputs.backSupplyCurrentAmps =
        Math.abs(back.sim.getCurrentDrawAmps() * back.appliedVolts) / 12.0;
  }

  @Override
  public void setVelocity(double frontRotPerSec, double backRotPerSec) {
    front.setVelocity(frontRotPerSec);
    back.setVelocity(backRotPerSec);
  }

  @Override
  public void setFrontDutyCycle(double dutyCycle) {
    front.mode = ControlMode.DUTY_CYCLE;
    front.dutyCycle = dutyCycle;
  }

  @Override
  public void stopFront() {
    front.mode = ControlMode.OFF;
  }

  /** One simulated wheel and its controller. */
  private static class Wheel {
    final FlywheelSim sim =
        new FlywheelSim(LinearSystemId.createFlywheelSystem(MOTOR, MOI_KG_M2, GEARING), MOTOR);
    final PIDController pid;
    final double kS;
    final double kV;

    ControlMode mode = ControlMode.OFF;
    double targetRotPerSec = 0.0;
    double dutyCycle = 0.0;
    double appliedVolts = 0.0;

    Wheel(double kP, double kI, double kD, double kS, double kV) {
      pid = new PIDController(kP, kI, kD, LOOP_PERIOD_SECS);
      this.kS = kS;
      this.kV = kV;
    }

    void setVelocity(double rotPerSec) {
      if (mode != ControlMode.VELOCITY) pid.reset();
      mode = ControlMode.VELOCITY;
      targetRotPerSec = rotPerSec;
    }

    double velocityRotPerSec() {
      return sim.getAngularVelocityRadPerSec() / (2 * Math.PI);
    }

    void update() {
      double volts =
          switch (mode) {
            case VELOCITY ->
                kS * Math.signum(targetRotPerSec)
                    + kV * targetRotPerSec
                    + pid.calculate(velocityRotPerSec(), targetRotPerSec);
            case DUTY_CYCLE -> dutyCycle * 12.0;
            case OFF -> 0.0;
          };

      // The real config limits reverse output to zero (PeakReverseDutyCycle = 0)
      appliedVolts = DriverStation.isEnabled() ? MathUtil.clamp(volts, 0.0, 12.0) : 0.0;

      sim.setInputVoltage(appliedVolts);
      sim.update(LOOP_PERIOD_SECS);
    }
  }
}
