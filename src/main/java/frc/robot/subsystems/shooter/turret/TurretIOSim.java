package frc.robot.subsystems.shooter.turret;

import static edu.wpi.first.units.Units.Rotations;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/**
 * Physics sim of the turret. Motion Magic is approximated with a trapezoid profile using the same
 * cruise velocity and acceleration, tracked with the real slot 0 gains (kP, kD, kS, kV). The
 * absolute encoder is simulated so the subsystem's unwrapping and seeding logic runs unchanged.
 */
public class TurretIOSim implements TurretIO {
  // Estimates: update these to match the real mechanism
  private static final DCMotor MOTOR = DCMotor.getKrakenX60(1);
  private static final double MOI_KG_M2 = 0.02;

  private static final double LOOP_PERIOD_SECS = 0.02;
  private static final double KS_DEADBAND_ROT = 0.001;

  private static final double MIN_ROT = TurretConstants.MIN_ANGLE.in(Rotations);
  private static final double MAX_ROT = TurretConstants.MAX_ANGLE.in(Rotations);

  private final DCMotorSim sim =
      new DCMotorSim(
          LinearSystemId.createDCMotorSystem(MOTOR, MOI_KG_M2, TurretConstants.GEAR_RATIO), MOTOR);

  private final TrapezoidProfile profile =
      new TrapezoidProfile(
          new TrapezoidProfile.Constraints(
              TurretConstants.MOTION_MAGIC_CRUISE_VELOCITY,
              TurretConstants.MOTION_MAGIC_ACCELERATION));

  private double kP = TurretConstants.kP;
  private double kD = TurretConstants.kD;
  private double kS = TurretConstants.kS;
  private double kV = TurretConstants.kV;

  private boolean closedLoop = false;
  private TrapezoidProfile.State setpoint = new TrapezoidProfile.State();
  private TrapezoidProfile.State goal = new TrapezoidProfile.State();
  private double feedforwardVolts = 0.0;
  private double dutyCycle = 0.0;
  private double appliedVolts = 0.0;

  /** Difference between the position the motor reports and the true turret position. */
  private double positionOffsetRot = 0.0;

  @Override
  public void updateInputs(TurretIOInputs inputs) {
    double positionRot = reportedPositionRot();
    double velocityRotPerSec = sim.getAngularVelocityRadPerSec() / (2 * Math.PI);

    double volts;
    if (closedLoop) {
      setpoint = profile.calculate(LOOP_PERIOD_SECS, setpoint, goal);
      double error = setpoint.position - positionRot;
      volts =
          kP * error
              + kD * (setpoint.velocity - velocityRotPerSec)
              + kV * setpoint.velocity
              + (Math.abs(error) > KS_DEADBAND_ROT ? kS * Math.signum(error) : 0.0)
              + feedforwardVolts;
    } else {
      volts = dutyCycle * 12.0;
    }

    // Software limits: no output that would drive further past a limit
    if ((positionRot >= MAX_ROT && volts > 0) || (positionRot <= MIN_ROT && volts < 0)) {
      volts = 0.0;
    }

    appliedVolts = DriverStation.isEnabled() ? MathUtil.clamp(volts, -12.0, 12.0) : 0.0;
    sim.setInputVoltage(appliedVolts);
    sim.update(LOOP_PERIOD_SECS);

    inputs.motorConnected = true;
    inputs.motorPositionRot = reportedPositionRot();
    inputs.motorVelocityRotPerSec = sim.getAngularVelocityRadPerSec() / (2 * Math.PI);
    inputs.appliedVolts = appliedVolts;
    inputs.statorCurrentAmps = Math.abs(sim.getCurrentDrawAmps());
    inputs.supplyCurrentAmps = Math.abs(sim.getCurrentDrawAmps() * appliedVolts) / 12.0;

    // The subsystem computes turret position as (ENCODER_OFFSET - unwrapped encoder), so the
    // encoder reads (ENCODER_OFFSET - turret position), wrapped to 0..1.
    inputs.encoderConnected = true;
    inputs.encoderRawRot =
        MathUtil.inputModulus(
            TurretConstants.ENCODER_OFFSET - sim.getAngularPositionRotations(), 0.0, 1.0);
  }

  private double reportedPositionRot() {
    return sim.getAngularPositionRotations() + positionOffsetRot;
  }

  @Override
  public void setPosition(double positionRot, double feedforwardVolts) {
    if (!closedLoop) {
      // Start the profile from where the turret actually is
      setpoint =
          new TrapezoidProfile.State(
              reportedPositionRot(), sim.getAngularVelocityRadPerSec() / (2 * Math.PI));
    }
    closedLoop = true;
    goal = new TrapezoidProfile.State(positionRot, 0.0);
    this.feedforwardVolts = feedforwardVolts;
  }

  @Override
  public void setDutyCycle(double dutyCycle) {
    closedLoop = false;
    this.dutyCycle = dutyCycle;
  }

  @Override
  public void setMotorPosition(double positionRot) {
    double shift = positionRot - reportedPositionRot();
    positionOffsetRot += shift;
    setpoint = new TrapezoidProfile.State(setpoint.position + shift, setpoint.velocity);
  }

  @Override
  public void setGains(double kP, double kD, double kS, double kV) {
    this.kP = kP;
    this.kD = kD;
    this.kS = kS;
    this.kV = kV;
  }

  @Override
  public void stop() {
    setDutyCycle(0.0);
  }
}
