package frc.robot.subsystems.indexer.spindexer;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.Mode;
import frc.robot.state.InputEvent;
import frc.robot.state.StateMachine;
import frc.robot.subsystems.indexer.spindexer.SpindexerConstants.SpindexerGoal;
import org.littletonrobotics.junction.Logger;

public class SpindexerSubsystem extends SubsystemBase {
  private static final double JAM_CURRENT_AMPS = 38.0;

  private final SpindexerIO io;
  private final SpindexerIOInputsAutoLogged inputs = new SpindexerIOInputsAutoLogged();

  private final Alert disconnectedAlert =
      new Alert("Spindexer motor disconnected!", AlertType.kError);

  private SpindexerGoal goal = SpindexerGoal.STOP;

  private static final double JAM_DEBOUNCE_SECONDS = 0.1;
  private static final double UNJAM_SECONDS = 0.15;
  private static final double UNJAM_COOLDOWN_SECONDS = 0.75;

  private final Debouncer jamDebouncer = new Debouncer(JAM_DEBOUNCE_SECONDS, DebounceType.kBoth);
  private boolean unjamming = false;
  private double unjamStartTime = 0;
  private double lastUnjamTime = 0;

  private double startSpinUpTime;

  private boolean wasShooting = false;

  public SpindexerSubsystem(SpindexerIO io) {
    this.io = io;
  }

  public void setGoal(SpindexerGoal goal) {
    this.goal = goal;
  }

  public Command spinCommand(SpindexerGoal goal) {
    return Commands.startEnd(() -> setGoal(goal), () -> stop(), this);
  }

  public boolean isJammed() {
    if (Timer.getFPGATimestamp() - startSpinUpTime < SpindexerConstants.SPINUP_TIME) return false;
    if (goal == SpindexerGoal.STOP || goal == SpindexerGoal.OUT) return false;
    if (!StateMachine.getInstance().shooterReady()) return false;

    return inputs.currentAmps > JAM_CURRENT_AMPS;
  }

  /** Fires JAM_DETECTED / UNJAM_FINISHED into the state machine. Call once per loop. */
  private void updateUnjam() {
    double now = Timer.getFPGATimestamp();

    // Must run every loop so the debouncer's timing stays correct.
    boolean jammed = jamDebouncer.calculate(isJammed());

    if (unjamming) {
      if (now - unjamStartTime > UNJAM_SECONDS) {
        unjamming = false;
        StateMachine.getInstance().applyInput(InputEvent.UNJAM_FINISHED);
      }
    } else if (jammed && now - lastUnjamTime > UNJAM_COOLDOWN_SECONDS) {
      unjamming = true;
      unjamStartTime = now;
      lastUnjamTime = now;
      StateMachine.getInstance().applyInput(InputEvent.JAM_DETECTED);
    }

    Logger.recordOutput("Spindexer/Unjam Active", unjamming);
  }

  public void stop() {
    io.stop();
  }

  public void log() {
    Logger.recordOutput("Spindexer/Goal", goal);
    Logger.recordOutput("Spindexer/Is Jammed", isJammed());
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Spindexer", inputs);
    disconnectedAlert.set(Constants.currentMode == Mode.REAL && !inputs.connected);

    log();
    updateUnjam();

    // Any time we leave SHOOTING (e.g. an unjam reverse), the next shot gets a fresh spin-up
    // grace period so the re-acceleration current isn't mistaken for another jam.
    if (goal != SpindexerGoal.SHOOTING) {
      wasShooting = false;
    }

    switch (goal) {
      case SHOOTING:
        if (StateMachine.getInstance().shooterReady()) {
          if (!wasShooting) {
            startSpinUpTime = Timer.getFPGATimestamp();
            wasShooting = true;
          }
          io.setDutyCycle(goal.getPower());
        } else {
          io.stop();
          wasShooting = false;
        }
        break;

      case STOP:
        io.stop();
        break;
      default:
        io.setDutyCycle(goal.getPower());
        break;
    }
  }
}
