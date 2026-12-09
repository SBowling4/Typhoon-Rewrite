package frc.robot.subsystems.intake.deploy;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.Mode;
import frc.robot.subsystems.intake.deploy.DeployConstants.DeployGoal;
import org.littletonrobotics.junction.Logger;

public class DeploySubsystem extends SubsystemBase {
  private final DeployIO io;
  private final DeployIOInputsAutoLogged inputs = new DeployIOInputsAutoLogged();

  private final Alert leaderDisconnectedAlert =
      new Alert("Intake deploy left motor disconnected!", AlertType.kError);
  private final Alert followerDisconnectedAlert =
      new Alert("Intake deploy right motor disconnected!", AlertType.kError);
  private final Alert encoderDisconnectedAlert =
      new Alert("Intake deploy encoder disconnected!", AlertType.kError);

  private final PIDController intakePIDController;
  private final ArmFeedforward feedforward;

  private DeployGoal goal = DeployGoal.RETRACT;

  private Rotation2d deployTarget = goal.getPosition();

  // Encoder unwrapping state. Computed from the logged raw encoder reading, so it replays.
  private boolean encoderInitialized = false;
  private double lastEncoderRaw = 0.0;
  private double unwrappedEncoder = 0.0;

  private AgitationState agitationState = AgitationState.DOWN;

  // To tune these, swap the constants for LoggedNetworkNumbers, e.g.
  // new LoggedNetworkNumber("/Tuning/Intake/kP", DeployConstants.kP)

  public DeploySubsystem(DeployIO io) {
    this.io = io;

    intakePIDController = new PIDController(DeployConstants.kP, 0, DeployConstants.kD);
    intakePIDController.setTolerance(Degrees.of(10).in(Radians));

    feedforward = new ArmFeedforward(DeployConstants.kS, DeployConstants.kG, 0);
  }

  public void setGoal(DeployGoal goal) {
    this.goal = goal;
    this.deployTarget = goal.getPosition();

    if (goal == DeployGoal.AGITATE) {
      agitationState = AgitationState.DOWN; // reset cycle
    }
  }

  public DeployGoal getGoal() {
    return goal;
  }

  public Command deployCommand(DeployGoal goal) {
    return Commands.run(() -> setGoal(goal), this);
  }

  private enum AgitationState {
    UP,
    DOWN
  }

  public void agitate() {
    switch (agitationState) {
      case DOWN:
        setPosition(DeployConstants.DeployGoal.AGITATE.getPosition());

        if (atSetpoint()) {
          agitationState = AgitationState.UP;
        }
        break;

      case UP:
        setPosition(DeployConstants.DeployGoal.DEPLOY.getPosition());

        if (atSetpoint()) {
          agitationState = AgitationState.DOWN;
        }
        break;

      default:
        break;
    }
  }

  public Command agitateCommand() {
    return Commands.sequence(
            Commands.runOnce(() -> setGoal(DeployConstants.DeployGoal.AGITATE), this),
            Commands.waitUntil(this::atSetpoint),
            Commands.runOnce(() -> setGoal(DeployConstants.DeployGoal.DEPLOY), this),
            Commands.waitUntil(this::atSetpoint))
        .finallyDo(interrupted -> stopDeploy());
  }

  public Command delpoyCommandNoRequirements(DeployGoal state) {
    return Commands.runOnce(() -> setGoal(state));
  }

  public void stopDeploy() {
    io.stop();
  }

  private void updateEncoderUnwrap() {
    double raw = inputs.encoderRawRot;

    // First reading: pick the starting wrap. Near zero means the arm is retracted past the
    // encoder's wrap point, so start one full encoder rotation up.
    if (!encoderInitialized) {
      unwrappedEncoder = raw < .2 ? 1.0 : 0.0;
      lastEncoderRaw = 0.0;
      encoderInitialized = true;
    }

    double delta = raw - lastEncoderRaw;

    if (delta > 0.5) {
      delta -= 1.0;
    } else if (delta < -0.5) {
      delta += 1.0;
    }

    unwrappedEncoder += delta;
    lastEncoderRaw = raw;
  }

  public Rotation2d getPosition() {
    double armRotations =
        (unwrappedEncoder / DeployConstants.GEAR_RATIO) - DeployConstants.ENCODER_OFFSET;

    if (armRotations < 0) {
      armRotations += 1.0;
    }

    return Rotation2d.fromRotations(armRotations);
  }

  public boolean atSetpoint() {
    return Math.abs(getPosition().getRadians() - deployTarget.getRadians())
        < Degrees.of(5).in(Radians);
  }

  public Rotation2d getTargetPosition() {
    return deployTarget;
  }

  public void setPosition(Rotation2d deployTarget) {
    this.deployTarget = deployTarget;

    if (inputs.encoderConnected) {
      double pidOut =
          intakePIDController.calculate(getPosition().getRadians(), deployTarget.getRadians());
      double feedforwardOut = feedforward.calculateWithVelocities(getPosition().getRadians(), 0, 0);
      double totalOutput = pidOut + feedforwardOut;

      Logger.recordOutput("Intake/Deploy/Output Voltage", totalOutput);

      io.setVoltage(totalOutput);
    }
  }

  public void log() {
    Logger.recordOutput("Intake/Deploy/Position", getPosition().getDegrees(), Degrees);
    Logger.recordOutput("Intake/Deploy/Deploy Goal", goal);
    Logger.recordOutput("Intake/Deploy/Target", deployTarget.getDegrees(), Degrees);
    Logger.recordOutput("Intake/Deploy/At Setpoint", atSetpoint());
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Intake/Deploy", inputs);

    boolean real = Constants.currentMode == Mode.REAL;
    leaderDisconnectedAlert.set(real && !inputs.leaderConnected);
    followerDisconnectedAlert.set(real && !inputs.followerConnected);
    encoderDisconnectedAlert.set(real && !inputs.encoderConnected);

    updateEncoderUnwrap();

    log();

    switch (goal) {
      case AGITATE:
        agitate();
        break;
      default:
        setPosition(goal.getPosition());
        break;
    }
  }
}
