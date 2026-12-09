package frc.robot.subsystems.intake.deploy;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;

/**
 * Physics sim of the intake deploy arm, with gravity. Angles follow the subsystem's convention (0 =
 * horizontal, retracted is about 115 degrees). The absolute encoder is simulated so the subsystem's
 * unwrapping logic runs unchanged.
 */
public class DeployIOSim implements DeployIO {
  // Estimates: update these to match the real mechanism
  private static final DCMotor MOTORS = DCMotor.getNEO(2);
  private static final double MOTOR_TO_ARM_GEARING = 25.0;
  private static final double ARM_LENGTH_METERS = 0.35;
  private static final double ARM_MASS_KG = 4.0;
  private static final double MIN_ANGLE_RAD = Units.degreesToRadians(5.0);
  private static final double MAX_ANGLE_RAD = Units.degreesToRadians(120.0);

  private static final double LOOP_PERIOD_SECS = 0.02;

  private final SingleJointedArmSim sim =
      new SingleJointedArmSim(
          MOTORS,
          MOTOR_TO_ARM_GEARING,
          SingleJointedArmSim.estimateMOI(ARM_LENGTH_METERS, ARM_MASS_KG),
          ARM_LENGTH_METERS,
          MIN_ANGLE_RAD,
          MAX_ANGLE_RAD,
          true,
          DeployConstants.DeployGoal.RETRACT.getPosition().getRadians());

  private double requestedVolts = 0.0;
  private double appliedVolts = 0.0;

  @Override
  public void updateInputs(DeployIOInputs inputs) {
    appliedVolts = DriverStation.isEnabled() ? MathUtil.clamp(requestedVolts, -12.0, 12.0) : 0.0;
    sim.setInputVoltage(appliedVolts);
    sim.update(LOOP_PERIOD_SECS);

    double currentAmps = Math.abs(sim.getCurrentDrawAmps()) / 2.0; // split across both motors

    inputs.leaderConnected = true;
    inputs.appliedVolts = appliedVolts;
    inputs.currentAmps = currentAmps;

    inputs.followerConnected = true;
    inputs.followerCurrentAmps = currentAmps;

    // The subsystem computes arm rotations as (unwrapped / GEAR_RATIO - ENCODER_OFFSET), so the
    // encoder reads (arm rotations + ENCODER_OFFSET) * GEAR_RATIO, wrapped to 0..1.
    double armRot = Units.radiansToRotations(sim.getAngleRads());
    inputs.encoderConnected = true;
    inputs.encoderRawRot =
        MathUtil.inputModulus(
            (armRot + DeployConstants.ENCODER_OFFSET) * DeployConstants.GEAR_RATIO, 0.0, 1.0);
  }

  @Override
  public void setVoltage(double volts) {
    requestedVolts = volts;
  }

  @Override
  public void stop() {
    requestedVolts = 0.0;
  }
}
