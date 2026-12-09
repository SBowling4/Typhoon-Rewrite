package frc.robot.subsystems.indexer.kicker;

import static edu.wpi.first.units.Units.Amps;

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
import frc.robot.subsystems.indexer.kicker.KickerConstants.KickerGoal;
import org.littletonrobotics.junction.Logger;

public class KickerSubsystem extends SubsystemBase {
  private final KickerIO io;
  private final KickerIOInputsAutoLogged inputs = new KickerIOInputsAutoLogged();

  private final Alert disconnectedAlert = new Alert("Kicker motor disconnected!", AlertType.kError);

  private static final double JAM_DEBOUNCE_SECONDS = 0.1;
  private static final double UNJAM_SECONDS = 0.15;
  private static final double UNJAM_COOLDOWN_SECONDS = 0.75;

  private final Debouncer jamDebouncer = new Debouncer(JAM_DEBOUNCE_SECONDS, DebounceType.kBoth);
  private boolean unjamming = false;
  private double unjamStartTime = 0;
  private double lastUnjamTime = 0;

  private KickerGoal goal = KickerGoal.STOP;

  private double startSpinUpTime = 0;
  private boolean wasShooting = false;

  public KickerSubsystem(KickerIO io) {
    this.io = io;
  }

  public void setGoal(KickerGoal goal) {
    this.goal = goal;
  }

  public Command kickCommand(KickerGoal goal) {
    return Commands.startEnd(() -> setGoal(goal), () -> stop(), this);
  }

  public boolean isJammed() {
    double currentTime = Timer.getFPGATimestamp();

    // Give time to spin up
    if (currentTime - startSpinUpTime < KickerConstants.SPINUP_TIME) return false;

    // Ignore states where we shouldn't be moving forward
    if (goal == KickerGoal.STOP || goal == KickerGoal.OUT) return false;

    // Only care when shooter is ready (same as spindexer)
    if (!StateMachine.getInstance().shooterReady()) return false;

    return inputs.statorCurrentAmps > KickerConstants.JAM_CURRENT.in(Amps);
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

    Logger.recordOutput("Kicker/Unjam Active", unjamming);
  }

  public void stop() {
    io.stop();
  }

  public void log() {
    Logger.recordOutput("Kicker/Goal", goal);
    Logger.recordOutput("Kicker/Is Jammed", isJammed());
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Kicker", inputs);
    disconnectedAlert.set(Constants.currentMode == Mode.REAL && !inputs.connected);

    log();
    updateUnjam();

    // Any time we leave SHOOTING (e.g. an unjam reverse), the next shot gets a fresh spin-up
    // grace period so the re-acceleration current isn't mistaken for another jam.
    if (goal != KickerGoal.SHOOTING) {
      wasShooting = false;
    }

    switch (goal) {
      case SHOOTING:
        if (StateMachine.getInstance().shooterReady()) {
          if (!wasShooting) {
            startSpinUpTime = Timer.getFPGATimestamp();
            wasShooting = true;
          }
          io.setDutyCycle(KickerGoal.IN.getPower());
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
