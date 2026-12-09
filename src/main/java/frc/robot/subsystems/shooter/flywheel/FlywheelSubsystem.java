package frc.robot.subsystems.shooter.flywheel;

import static edu.wpi.first.units.Units.RotationsPerSecond;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.Mode;
import frc.robot.subsystems.shooter.ShotCalculator;
import frc.robot.subsystems.shooter.ShotCalculator.ShotParameters;
import frc.robot.subsystems.shooter.flywheel.FlywheelConstants.FlywheelGoal;
import org.littletonrobotics.junction.Logger;

public class FlywheelSubsystem extends SubsystemBase {
  private static final double IDLE_DUTY_CYCLE = 0.2;

  private final FlywheelIO io;
  private final FlywheelIOInputsAutoLogged inputs = new FlywheelIOInputsAutoLogged();

  private final Alert frontDisconnectedAlert =
      new Alert("Flywheel front motor disconnected!", AlertType.kError);
  private final Alert backDisconnectedAlert =
      new Alert("Flywheel back motor disconnected!", AlertType.kError);

  private AngularVelocity frontTargetVelocity = RotationsPerSecond.of(0);
  private AngularVelocity backTargetVelocity = RotationsPerSecond.of(0);

  private FlywheelGoal goal = FlywheelGoal.IDLE;

  public FlywheelSubsystem(FlywheelIO io) {
    this.io = io;
  }

  public Command dutyCycleCommand(double dutyCycle) {
    return Commands.run(() -> io.setFrontDutyCycle(dutyCycle), this).finallyDo(() -> stop());
  }

  public void idleMotor() {
    io.setFrontDutyCycle(IDLE_DUTY_CYCLE);
  }

  public Command idleMotorCommand() {
    return Commands.startEnd(this::idleMotor, this::stop, this);
  }

  public void setGoal(FlywheelGoal goal) {
    this.goal = goal;
  }

  public void setVelocity(AngularVelocity velocity) {
    frontTargetVelocity = velocity;
    backTargetVelocity = velocity.times(FlywheelConstants.BACKSPIN_RATIO);

    io.setVelocity(
        frontTargetVelocity.in(RotationsPerSecond), backTargetVelocity.in(RotationsPerSecond));
  }

  public Command setVelocityCommand(AngularVelocity velocity) {
    return Commands.runOnce(() -> setVelocity(velocity), this).finallyDo(() -> stop());
  }

  public boolean atTargetVelocity() {
    double target = frontTargetVelocity.in(RotationsPerSecond);
    if (inputs.frontVelocityRotPerSec > target) return true;
    return Math.abs(inputs.frontVelocityRotPerSec - target) < 2;
  }

  public void stop() {
    io.stopFront();
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Flywheel", inputs);

    boolean real = Constants.currentMode == Mode.REAL;
    frontDisconnectedAlert.set(real && !inputs.frontConnected);
    backDisconnectedAlert.set(real && !inputs.backConnected);

    switch (goal) {
      case PASSING:
      case SCORING:
        ShotParameters params = ShotCalculator.getInstance().calculateParameters();

        if (!params.isValid()) {
          idleMotor();
        } else {
          setVelocity(params.flywheelVelocity());
        }
        break;
      case IDLE:
        idleMotor();
        break;
      default:
        break;
    }

    Logger.recordOutput("Flywheel/Goal", goal);
    Logger.recordOutput("Flywheel/Front/Target", frontTargetVelocity);
    Logger.recordOutput("Flywheel/Back/Target", backTargetVelocity);
    Logger.recordOutput("Flywheel/At Target Velocity", atTargetVelocity());
  }
}
