package frc.robot.subsystems.indexer.kicker;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/** Physics sim of the kicker roller, run open loop. */
public class KickerIOSim implements KickerIO {
  // Estimates: update these to match the real mechanism
  private static final DCMotor MOTOR = DCMotor.getKrakenX60(1);
  private static final double GEARING = 3.0; // matches SensorToMechanismRatio on the real motor
  private static final double MOI_KG_M2 = 0.001;

  private static final double LOOP_PERIOD_SECS = 0.02;

  private final DCMotorSim sim =
      new DCMotorSim(LinearSystemId.createDCMotorSystem(MOTOR, MOI_KG_M2, GEARING), MOTOR);

  private double dutyCycle = 0.0;

  @Override
  public void updateInputs(KickerIOInputs inputs) {
    double appliedVolts =
        DriverStation.isEnabled() ? MathUtil.clamp(dutyCycle * 12.0, -12.0, 12.0) : 0.0;
    sim.setInputVoltage(appliedVolts);
    sim.update(LOOP_PERIOD_SECS);

    inputs.connected = true;
    inputs.velocityRotPerSec = sim.getAngularVelocityRadPerSec() / (2 * Math.PI);
    inputs.appliedVolts = appliedVolts;
    inputs.statorCurrentAmps = Math.abs(sim.getCurrentDrawAmps());
    inputs.supplyCurrentAmps = Math.abs(sim.getCurrentDrawAmps() * appliedVolts) / 12.0;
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
