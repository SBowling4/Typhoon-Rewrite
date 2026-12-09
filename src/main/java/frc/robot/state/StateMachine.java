package frc.robot.state;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.Timer;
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
import org.littletonrobotics.junction.Logger;

public class StateMachine {

  private State currentState;

  private boolean flywheelSpunUp = false;

  private static StateMachine instance;

  private OverrideState currentOverride = null;

  // For logging
  private InputEvent lastEvent = null;
  private double stateEnteredTime = 0.0;

  public void applyInput(InputEvent event) {
    lastEvent = event;
    Logger.recordOutput("StateMachine/Event", event); // logged on the cycle it happens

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
    // releases (e.g. RT_RELEASED during a reverse) are never lost. While an override is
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
    stateEnteredTime = Timer.getTimestamp();

    // An active override owns the mechanisms; the new state's goals are applied when it ends.
    if (currentOverride == null) {
      currentState.enter();
    }
  }

  public Command setStateCommand(State state) {
    return Commands.runOnce(() -> setState(state));
  }

  /** Logs the current state, any active override, and the last input. Call once per loop. */
  public void log() {
    Logger.recordOutput(
        "StateMachine/State",
        currentState == null ? "None" : currentState.getClass().getSimpleName());
    Logger.recordOutput(
        "StateMachine/Override",
        currentOverride == null ? "None" : currentOverride.getClass().getSimpleName());
    Logger.recordOutput("StateMachine/Override Active", currentOverride != null);
    Logger.recordOutput("StateMachine/Time In State", Timer.getTimestamp() - stateEnteredTime);
    Logger.recordOutput("StateMachine/Flywheel Spun Up", flywheelSpunUp);
    Logger.recordOutput(
        "StateMachine/Last Event Name", lastEvent == null ? "None" : lastEvent.name());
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
