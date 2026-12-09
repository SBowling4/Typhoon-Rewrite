package frc.robot.subsystems.shooter.hood;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.Constants;
import frc.robot.Constants.Mode;
import frc.robot.subsystems.shooter.ShotCalculator;
import frc.robot.subsystems.shooter.ShotCalculator.ShotParameters;
import frc.robot.subsystems.shooter.hood.HoodConstants.HoodGoal;
import org.littletonrobotics.junction.Logger;

public class HoodSubsystem extends SubsystemBase {
  private final HoodIO io;
  private final HoodIOInputsAutoLogged inputs = new HoodIOInputsAutoLogged();

  private final Alert disconnectedAlert = new Alert("Hood motor disconnected!", AlertType.kError);

  private HoodGoal goal = HoodGoal.NEUTRAL;

  private Rotation2d targetPosition = Rotation2d.kZero;

  public HoodSubsystem(HoodIO io) {
    this.io = io;
  }

  public void setPosition(Rotation2d position) {
    targetPosition = position;
    io.setPosition(position.getRotations());
  }

  public Command setPositionCommand(Rotation2d position) {
    return Commands.startEnd(() -> setPosition(position), () -> stop(), this);
  }

  public Rotation2d getMotorPosition() {
    return Rotation2d.fromRotations(inputs.positionRot);
  }

  public Command applyVoltageCommand(double volts) {
    return Commands.run(() -> io.setVoltage(volts), this).finallyDo(() -> stop());
  }

  public void setGoal(HoodGoal goal) {
    this.goal = goal;
  }

  public void stop() {
    io.stop();
  }

  private double startTime = 0;
  private boolean zeroing = false;

  // thank you scream
  public Command zero() {
    return new SequentialCommandGroup(
        new InstantCommand(
            () -> {
              startTime = Timer.getFPGATimestamp();
              zeroing = true;
            }),
        applyVoltageCommand(-1.0)
            .withDeadline(
                new WaitUntilCommand(() -> ((Timer.getFPGATimestamp() - startTime) > 1.0))),
        new InstantCommand(
            () -> {
              io.resetPosition(0.0);
              zeroing = false;
            }));
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Hood", inputs);
    disconnectedAlert.set(Constants.currentMode == Mode.REAL && !inputs.connected);

    Logger.recordOutput("Hood/Goal", goal);
    Logger.recordOutput("Hood/Zeroing", zeroing);

    if (zeroing) return;

    switch (goal) {
      case PASSING:
      case SCORING:
        ShotParameters params = ShotCalculator.getInstance().calculateParameters();

        // When the shot is invalid the hood holds its last setpoint
        if (params.isValid()) {
          setPosition(params.hoodAngle());
        }
        break;
      case NEUTRAL:
        setPosition(Rotation2d.kZero);
        break;
      default:
        break;
    }

    Logger.recordOutput("Hood/Target Position", targetPosition);
  }

  private Rotation2d simPos = Rotation2d.kZero;

  public void setSimPosition(Rotation2d pos) {
    this.simPos = pos;
  }

  public Rotation2d getSimPos() {
    return this.simPos;
  }

  @Override
  public void simulationPeriodic() {
    ShotParameters params = ShotCalculator.getInstance().calculateParameters();

    setSimPosition(params.hoodAngle());
  }
}
