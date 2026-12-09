package frc.robot.subsystems.indexer.spindexer;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/**
 * Physics sim of the spindexer, run open loop. Velocity is reported in motor RPM like the Spark.
 */
public class SpindexerIOSim implements SpindexerIO {
  // Estimates: update these to match the real mechanism
  private static final DCMotor MOTOR = DCMotor.getNEO(1);
  private static final double GEARING = 20.0;
  private static final double MOI_KG_M2 = 0.01;

  private static final double LOOP_PERIOD_SECS = 0.02;

  private final DCMotorSim sim =
      new DCMotorSim(LinearSystemId.createDCMotorSystem(MOTOR, MOI_KG_M2, GEARING), MOTOR);

  private double dutyCycle = 0.0;

  @Override
  public void updateInputs(SpindexerIOInputs inputs) {
    double appliedVolts =
        DriverStation.isEnabled() ? MathUtil.clamp(dutyCycle * 12.0, -12.0, 12.0) : 0.0;
    sim.setInputVoltage(appliedVolts);
    sim.update(LOOP_PERIOD_SECS);

    inputs.connected = true;
    inputs.velocityRPM = sim.getAngularVelocityRPM() * GEARING;
    inputs.appliedVolts = appliedVolts;
    inputs.currentAmps = Math.abs(sim.getCurrentDrawAmps());
  }

  @Override
  public void setDutyCycle(double dutyCycle) {
    this.dutyCycle = dutyCycle;
  }

  @Override
  public void stop() {
    dutyCycle = 0.0;
  }
}
