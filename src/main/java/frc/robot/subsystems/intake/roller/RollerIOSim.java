package frc.robot.subsystems.intake.roller;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/**
 * Physics sim of the intake roller. Velocity control mimics the Spark's onboard loop with the same
 * gains (kS + kV feedforward in volts, kP on RPM error). Velocity is reported in motor RPM.
 */
public class RollerIOSim implements RollerIO {
  // Estimates: update these to match the real mechanism
  private static final DCMotor MOTOR = DCMotor.getNEO(1);
  private static final double MOI_KG_M2 = 0.0005;

  private static final double LOOP_PERIOD_SECS = 0.02;

  private final DCMotorSim sim =
      new DCMotorSim(LinearSystemId.createDCMotorSystem(MOTOR, MOI_KG_M2, 1.0), MOTOR);

  private boolean running = false;
  private double targetRPM = 0.0;

  @Override
  public void updateInputs(RollerIOInputs inputs) {
    double volts = 0.0;
    if (running) {
      volts =
          RollerConstants.kS * Math.signum(targetRPM)
              + RollerConstants.kV * targetRPM
              + RollerConstants.kP * (targetRPM - sim.getAngularVelocityRPM());
    }
    double appliedVolts = DriverStation.isEnabled() ? MathUtil.clamp(volts, -12.0, 12.0) : 0.0;
    sim.setInputVoltage(appliedVolts);
    sim.update(LOOP_PERIOD_SECS);

    inputs.connected = true;
    inputs.velocityRPM = sim.getAngularVelocityRPM();
    inputs.appliedVolts = appliedVolts;
    inputs.busVoltage = 12.0;
    inputs.currentAmps = Math.abs(sim.getCurrentDrawAmps());
  }

  @Override
  public void setVelocity(double velocityRPM) {
    running = true;
    targetRPM = velocityRPM;
  }

  @Override
  public void stop() {
    running = false;
  }
}
