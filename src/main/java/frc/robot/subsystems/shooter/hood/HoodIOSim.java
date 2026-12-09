package frc.robot.subsystems.shooter.hood;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/**
 * Physics sim of the hood. Position control mimics the TalonFX PositionVoltage loop with the same
 * kP (volts per hood rotation of error). Hard stops are modeled at both ends of travel.
 */
public class HoodIOSim implements HoodIO {
  // Estimates: update these to match the real mechanism
  private static final DCMotor MOTOR = DCMotor.getKrakenX60(1);
  private static final double MOI_KG_M2 = 0.005;
  private static final double MIN_ANGLE_ROT = 0.0; // hard stop the hood zeroes against
  private static final double MAX_ANGLE_ROT = Units.degreesToRotations(60.0);

  private static final double LOOP_PERIOD_SECS = 0.02;

  private final DCMotorSim sim =
      new DCMotorSim(
          LinearSystemId.createDCMotorSystem(MOTOR, MOI_KG_M2, HoodConstants.GEAR_RATIO_MOTOR),
          MOTOR);

  private boolean closedLoop = false;
  private double targetRot = 0.0;
  private double openLoopVolts = 0.0;
  private double appliedVolts = 0.0;

  /** Difference between the position the motor reports and the true hood position. */
  private double positionOffsetRot = 0.0;

  @Override
  public void updateInputs(HoodIOInputs inputs) {
    double volts =
        closedLoop ? HoodConstants.kP * (targetRot - reportedPositionRot()) : openLoopVolts;
    appliedVolts = DriverStation.isEnabled() ? MathUtil.clamp(volts, -12.0, 12.0) : 0.0;

    sim.setInputVoltage(appliedVolts);
    sim.update(LOOP_PERIOD_SECS);

    // Hard stops
    double truePositionRot = sim.getAngularPositionRotations();
    if (truePositionRot < MIN_ANGLE_ROT || truePositionRot > MAX_ANGLE_ROT) {
      sim.setState(
          Units.rotationsToRadians(MathUtil.clamp(truePositionRot, MIN_ANGLE_ROT, MAX_ANGLE_ROT)),
          0.0);
    }

    inputs.connected = true;
    inputs.positionRot = reportedPositionRot();
    inputs.velocityRotPerSec = sim.getAngularVelocityRadPerSec() / (2 * Math.PI);
    inputs.appliedVolts = appliedVolts;
    inputs.statorCurrentAmps = Math.abs(sim.getCurrentDrawAmps());
    inputs.supplyCurrentAmps = Math.abs(sim.getCurrentDrawAmps() * appliedVolts) / 12.0;
  }

  private double reportedPositionRot() {
    return sim.getAngularPositionRotations() + positionOffsetRot;
  }

  @Override
  public void setPosition(double positionRot) {
    closedLoop = true;
    targetRot = positionRot;
  }

  @Override
  public void setVoltage(double volts) {
    closedLoop = false;
    openLoopVolts = volts;
  }

  @Override
  public void resetPosition(double positionRot) {
    positionOffsetRot = positionRot - sim.getAngularPositionRotations();
  }

  @Override
  public void stop() {
    setVoltage(0.0);
  }
}
