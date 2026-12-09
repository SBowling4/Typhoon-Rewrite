package frc.robot.state.override;

import frc.robot.state.InputEvent;
import frc.robot.state.State;

/**
 * Automatic unjam: reverses the indexer after a jam is detected. Both the kicker and the spindexer
 * can report jams, so this counts outstanding unjams and only ends once every subsystem that sent
 * JAM_DETECTED has sent its UNJAM_FINISHED.
 */
public class Unjam extends ReverseIntake {
  private int activeUnjams = 0;

  @Override
  public void enter() {
    activeUnjams = 0;
    super.enter();
  }

  @Override
  public State applyInput(InputEvent event) {
    switch (event) {
      case JAM_DETECTED:
        activeUnjams++;
        return this;
      case UNJAM_FINISHED:
        activeUnjams--;
        return activeUnjams <= 0 ? null : this;
      default:
        return this;
    }
  }
}
