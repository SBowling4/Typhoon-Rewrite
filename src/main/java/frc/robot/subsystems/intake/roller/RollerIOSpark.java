package frc.robot.subsystems.intake.roller;

import static frc.robot.util.SparkUtil.ifOk;
import static frc.robot.util.SparkUtil.sparkStickyFault;
import static frc.robot.util.SparkUtil.tryUntilOk;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.filter.Debouncer;
import java.util.function.DoubleSupplier;

/** Roller IO for a SparkMax running onboard velocity control. */
public class RollerIOSpark implements RollerIO {
  private final SparkMax motor;
  private final RelativeEncoder encoder;
  private final SparkClosedLoopController controller;

  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  public RollerIOSpark() {
    motor = new SparkMax(RollerConstants.ROLLER_MOTOR_ID, MotorType.kBrushless);

    SparkMaxConfig config = new SparkMaxConfig();
    config.idleMode(IdleMode.kCoast);
    config.smartCurrentLimit(40);
    config.inverted(false);
    config
        .closedLoop
        .p(RollerConstants.kP)
        .feedForward
        .kV(RollerConstants.kV)
        .kS(RollerConstants.kS);

    tryUntilOk(
        motor,
        5,
        () ->
            motor.configure(
                config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));

    encoder = motor.getEncoder();
    controller = motor.getClosedLoopController();
  }

  @Override
  public void updateInputs(RollerIOInputs inputs) {
    sparkStickyFault = false;
    ifOk(motor, encoder::getVelocity, (value) -> inputs.velocityRPM = value);
    ifOk(
        motor,
        new DoubleSupplier[] {motor::getAppliedOutput, motor::getBusVoltage},
        (values) -> {
          inputs.appliedVolts = values[0] * values[1];
          inputs.busVoltage = values[1];
        });
    ifOk(motor, motor::getOutputCurrent, (value) -> inputs.currentAmps = value);
    ifOk(motor, motor::getMotorTemperature, (value) -> inputs.tempCelsius = value);
    inputs.connected = connectedDebounce.calculate(!sparkStickyFault);
  }

  @Override
  public void setVelocity(double velocityRPM) {
    controller.setSetpoint(velocityRPM, ControlType.kVelocity);
  }

  @Override
  public void stop() {
    motor.stopMotor();
  }
}
