package frc.robot.state;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.RobotContainer;
import frc.robot.state.override.OverrideState;
import frc.robot.state.standard.Pass;
import frc.robot.state.standard.Score;
import frc.robot.subsystems.shooter.ShotCalculator;
import frc.robot.subsystems.shooter.ShotCalculator.ShotParameters;
import frc.robot.util.field.Region;
import java.util.Optional;

public class StateMachine {

  private State currentState;

  private boolean flywheelSpunUp = false;

  private static StateMachine instance;

  private OverrideState currentOverride = null;

  public void applyInput(InputEvent event) {
    OverrideState incoming = OverrideState.overrideInputs.get(event);
    if (incoming != null && incoming != currentOverride) {
      if (currentOverride != null) {
        currentOverride.exit();
      }
      currentOverride = incoming;
      currentOverride.enter();
    }

    boolean overrideEnded = false;
    if (currentOverride != null && currentOverride.applyInput(event) == null) {
      currentOverride.exit();
      currentOverride = null;
      overrideEnded = true;
    }

    // The underlying state sees every event, even while an override is active, so that
    // releases (e.g. R2_RELEASED during a reverse) are never lost. While an override is
    // active, setState() defers the new state's enter() until the override ends.
    State nextState = currentState.applyInput(event);
    if (nextState != currentState) {
      setState(nextState);
    } else if (overrideEnded) {
      currentState.enter(); // restore the underlying state's goals
    }
  }

  public Command applyInputCommand(InputEvent event) {
    return Commands.runOnce(() -> applyInput(event));
  }

  public void setState(State state) {
    flywheelSpunUp = false;

    if (currentState != null) {
      currentState.exit();
    }

    currentState = state;

    // An active override owns the mechanisms; the new state's goals are applied when it ends.
    if (currentOverride == null) {
      currentState.enter();
    }
  }

  public Command setStateCommand(State state) {
    return Commands.runOnce(() -> setState(state));
  }

  public boolean shooterReady() {
    ShotParameters params = ShotCalculator.getInstance().calculateParameters();

    if (RobotContainer.getFlywheelSubsystem().atTargetVelocity() && !flywheelSpunUp) {
      flywheelSpunUp = true;
    }

    return flywheelSpunUp
        && RobotContainer.getTurretSubsystem().atTargetAngle()
        && params.isValid();
  }

  public static StateMachine getInstance() {
    if (instance == null) {
      instance = new StateMachine();
    }
    return instance;
  }

  public static State scoreOrPass() {
    Pose2d pose = RobotContainer.getDrivetrain().getPose();
    Optional<Region> region = Region.getRegion(pose);
    if (region.isPresent()) {
      return region.get() == Region.UPPER_NEUTRAL_ZONE || region.get() == Region.LOWER_NEUTRAL_ZONE
          ? new Pass()
          : new Score();
    }
    return new Score();
  }
}
