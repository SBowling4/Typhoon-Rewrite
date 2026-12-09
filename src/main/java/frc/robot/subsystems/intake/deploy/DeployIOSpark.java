package frc.robot.subsystems.intake.deploy;

import static frc.robot.util.SparkUtil.ifOk;
import static frc.robot.util.SparkUtil.sparkStickyFault;
import static frc.robot.util.SparkUtil.tryUntilOk;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.DutyCycleEncoder;
import java.util.function.DoubleSupplier;

/** Deploy IO for two SparkMaxes (right follows left, inverted) and a DutyCycleEncoder. */
public class DeployIOSpark implements DeployIO {
  private final SparkMax leaderMotor; // left
  private final SparkMax followerMotor; // right
  private final DutyCycleEncoder encoder;

  private final Debouncer leaderConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);
  private final Debouncer followerConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  public DeployIOSpark() {
    leaderMotor = new SparkMax(DeployConstants.LEFT_DELPOY_MOTOR_ID, MotorType.kBrushless);
    followerMotor = new SparkMax(DeployConstants.RIGHT_DEPLOY_MOTOR_ID, MotorType.kBrushless);

    encoder = new DutyCycleEncoder(DeployConstants.LEFT_ENCODER_ID);

    SparkMaxConfig followerConfig = new SparkMaxConfig();
    followerConfig.follow(DeployConstants.LEFT_DELPOY_MOTOR_ID, true);
    followerConfig.idleMode(IdleMode.kCoast);
    followerConfig.smartCurrentLimit(40);
    tryUntilOk(
        followerMotor,
        5,
        () ->
            followerMotor.configure(
                followerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));

    SparkMaxConfig leaderConfig = new SparkMaxConfig();
    leaderConfig.idleMode(IdleMode.kCoast);
    leaderConfig.smartCurrentLimit(40);
    leaderConfig.inverted(true);
    tryUntilOk(
        leaderMotor,
        5,
        () ->
            leaderMotor.configure(
                leaderConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
  }

  @Override
  public void updateInputs(DeployIOInputs inputs) {
    sparkStickyFault = false;
    ifOk(
        leaderMotor,
        new DoubleSupplier[] {leaderMotor::getAppliedOutput, leaderMotor::getBusVoltage},
        (values) -> inputs.appliedVolts = values[0] * values[1]);
    ifOk(leaderMotor, leaderMotor::getOutputCurrent, (value) -> inputs.currentAmps = value);
    ifOk(leaderMotor, leaderMotor::getMotorTemperature, (value) -> inputs.tempCelsius = value);
    inputs.leaderConnected = leaderConnectedDebounce.calculate(!sparkStickyFault);

    sparkStickyFault = false;
    ifOk(
        followerMotor,
        followerMotor::getOutputCurrent,
        (value) -> inputs.followerCurrentAmps = value);
    ifOk(
        followerMotor,
        followerMotor::getMotorTemperature,
        (value) -> inputs.followerTempCelsius = value);
    inputs.followerConnected = followerConnectedDebounce.calculate(!sparkStickyFault);

    inputs.encoderConnected = encoder.isConnected();
    inputs.encoderRawRot = encoder.get();
  }

  @Override
  public void setVoltage(double volts) {
    leaderMotor.setVoltage(volts);
  }

  @Override
  public void stop() {
    leaderMotor.stopMotor();
    followerMotor.stopMotor();
  }
}
