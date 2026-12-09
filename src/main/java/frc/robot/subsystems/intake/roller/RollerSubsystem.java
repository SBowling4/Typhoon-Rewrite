package frc.robot.subsystems.intake.roller;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.Mode;
import frc.robot.state.StateMachine;
import frc.robot.subsystems.intake.roller.RollerConstants.RollerGoal;
import org.littletonrobotics.junction.Logger;

public class RollerSubsystem extends SubsystemBase {
  private final RollerIO io;
  private final RollerIOInputsAutoLogged inputs = new RollerIOInputsAutoLogged();

  private final Alert disconnectedAlert =
      new Alert("Intake roller motor disconnected!", AlertType.kError);

  private RollerGoal goal = RollerGoal.STOP;

  public RollerSubsystem(RollerIO io) {
    this.io = io;
  }

  public void setGoal(RollerGoal goal) {
    this.goal = goal;
  }

  public Command rollerCommand(RollerGoal goal) {
    return Commands.run(() -> setGoal(goal), this).finallyDo(() -> stop());
  }

  public void stop() {
    io.stop();
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Intake/Roller", inputs);
    disconnectedAlert.set(Constants.currentMode == Mode.REAL && !inputs.connected);

    Logger.recordOutput("Intake/Roller/Goal", goal);
    Logger.recordOutput("Intake/Roller/Target Velocity", goal.getVelocity());

    switch (goal) {
      case STOP:
        io.stop();
        break;
      case SHOOTING:
        if (StateMachine.getInstance().shooterReady()) {
          io.setVelocity(RollerGoal.INTAKE.getVelocity());
        } else {
          io.stop();
        }
        break;
      default:
        io.setVelocity(goal.getVelocity());
        break;
    }
  }
}
