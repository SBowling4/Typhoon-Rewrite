package frc.robot.subsystems.shooter.turret;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Rotations;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.Mode;
import frc.robot.RobotContainer;
import frc.robot.subsystems.shooter.ShotCalculator;
import frc.robot.util.TunablePIDF;
import frc.robot.util.TunablePIDF.TunablePIDFGains;
import org.littletonrobotics.junction.Logger;

public class TurretSubsystem extends SubsystemBase {
  private final TurretIO io;
  private final TurretIOInputsAutoLogged inputs = new TurretIOInputsAutoLogged();

  private final Alert motorDisconnectedAlert =
      new Alert("Turret motor disconnected!", AlertType.kError);
  private final Alert encoderDisconnectedAlert =
      new Alert("Turret absolute encoder disconnected!", AlertType.kError);

  // Encoder unwrapping state. Computed from the logged raw encoder reading, so it replays.
  private boolean encoderInitialized = false;
  private double lastEncoderRaw = 0;
  private double unwrappedEncoder = 0;

  // Current clamped target in motor frame
  private Rotation2d motorTarget;

  private final TunablePIDF tunablePIDF;

  public TurretSubsystem(TurretIO io) {
    this.io = io;

    tunablePIDF = new TunablePIDF("Turret");

    setDefaultCommand(setFieldRelativeAngleCommand());
  }

  public Rotation2d motorToField(Rotation2d motorAngle) {
    return motorAngle
        .minus(Rotation2d.fromDegrees(TurretConstants.ROBOT_RELATIVE_OFFSET_DEG))
        .plus(RobotContainer.getDrivetrain().getPose().getRotation());
  }

  public Rotation2d fieldToMotor(Rotation2d fieldAngle) {
    return fieldAngle
        .minus(RobotContainer.getDrivetrain().getPose().getRotation())
        .plus(Rotation2d.fromDegrees(TurretConstants.ROBOT_RELATIVE_OFFSET_DEG));
  }

  private void setMotorAngle(Rotation2d target, double velocityFFRotPerSec) {
    double rotations =
        MathUtil.clamp(
            target.getRotations(),
            TurretConstants.MIN_ANGLE.in(Rotations),
            TurretConstants.MAX_ANGLE.in(Rotations));

    motorTarget = Rotation2d.fromRotations(rotations);

    io.setPosition(rotations, velocityFFRotPerSec * TurretConstants.kV);
  }

  public void setFieldRelativeAngle() {
    Rotation2d fieldTarget = ShotCalculator.getInstance().calculateParameters().turretAngle();

    // Robot omega in rot/s — negate because if the robot spins CW the turret
    // must spin CCW at the same rate to hold its field-relative heading
    double robotOmegaRotPerSec =
        RobotContainer.getDrivetrain().getRobotRelativeSpeeds().omegaRadiansPerSecond
            / (2 * Math.PI);

    setMotorAngle(fieldToMotor(fieldTarget), -robotOmegaRotPerSec);
  }

  public void setRobotRelativeAngle(Rotation2d robotRelativeAngle) {
    setMotorAngle(
        robotRelativeAngle.plus(Rotation2d.fromDegrees(TurretConstants.ROBOT_RELATIVE_OFFSET_DEG)),
        0.0);
  }

  public void set(double dutyCycle) {
    io.setDutyCycle(dutyCycle);
  }

  public void stop() {
    io.stop();
  }

  public Command setFieldRelativeAngleCommand() {
    return Commands.run(this::setFieldRelativeAngle, this).finallyDo(this::stop);
  }

  public Command setRobotRelativeAngleCommand(Rotation2d angle) {
    return Commands.startEnd(() -> setRobotRelativeAngle(angle), this::stop, this);
  }

  public Rotation2d getMotorAngle() {
    return Rotation2d.fromRotations(inputs.motorPositionRot);
  }

  public Rotation2d getRobotRelativeAngle() {
    return getMotorAngle().minus(Rotation2d.fromDegrees(TurretConstants.ROBOT_RELATIVE_OFFSET_DEG));
  }

  public Rotation2d getFieldAngle() {
    return motorToField(getMotorAngle());
  }

  public Rotation2d getEncoderPosition() {
    double turretRot = -(unwrappedEncoder - TurretConstants.ENCODER_OFFSET);
    return Rotation2d.fromRotations(turretRot);
  }

  public boolean atTargetAngle() {
    if (motorTarget == null) return false;
    return Math.abs(motorTarget.getDegrees() - getMotorAngle().getDegrees()) < 5;
  }

  public void seedMotorFromAbsolute() {
    io.setMotorPosition(getEncoderPosition().getRotations());
  }

  private void updateEncoderUnwrap() {
    double raw = inputs.encoderRawRot;

    // First reading: start unwrapping from here and seed the motor from the absolute encoder
    if (!encoderInitialized) {
      lastEncoderRaw = raw;
      unwrappedEncoder = raw;
      encoderInitialized = true;
      seedMotorFromAbsolute();
      return;
    }

    double delta = raw - lastEncoderRaw;

    if (delta > 0.5) delta -= 1.0;
    else if (delta < -0.5) delta += 1.0;

    unwrappedEncoder += delta;
    lastEncoderRaw = raw;
  }

  // ---------------------------------------------------------------------------
  // Gains
  // ---------------------------------------------------------------------------

  public void updateGains() {
    TunablePIDFGains gains = tunablePIDF.getGains();
    if (!gains.hasChanged()) return;

    io.setGains(gains.kP(), gains.kD(), gains.kS(), gains.kV());
  }

  public void log() {
    Logger.recordOutput("Turret/Motor Angle (motor frame)", getMotorAngle().getDegrees(), Degrees);
    Logger.recordOutput(
        "Turret/Motor Angle (robot frame)", getRobotRelativeAngle().getDegrees(), Degrees);
    Logger.recordOutput("Turret/Motor Angle (field frame)", getFieldAngle().getDegrees(), Degrees);
    Logger.recordOutput("Turret/Encoder Position", getEncoderPosition().getDegrees(), Degrees);
    Logger.recordOutput(
        "Turret/Target (motor frame)",
        motorTarget == null ? 0.0 : motorTarget.getDegrees(),
        Degrees);
    Logger.recordOutput("Turret/At Setpoint", atTargetAngle());
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Turret", inputs);

    boolean real = Constants.currentMode == Mode.REAL;
    motorDisconnectedAlert.set(real && !inputs.motorConnected);
    encoderDisconnectedAlert.set(real && !inputs.encoderConnected);

    updateEncoderUnwrap();
    log();
    // updateGains();

    if (Math.abs(inputs.motorPositionRot - getEncoderPosition().getRotations())
        > Degrees.of(2.5).in(Rotations)) {
      seedMotorFromAbsolute();
    }
  }
}
