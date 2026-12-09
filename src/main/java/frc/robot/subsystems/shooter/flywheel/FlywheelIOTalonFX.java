package frc.robot.subsystems.shooter.flywheel;

import static frc.robot.util.PhoenixUtil.tryUntilOk;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;

/** Flywheel IO for the two Kraken/Falcon motors on TalonFX controllers. */
public class FlywheelIOTalonFX implements FlywheelIO {
  private final TalonFX frontMotor; // right motor
  private final TalonFX backMotor; // left motor

  private final VelocityVoltage frontVelocityRequest = new VelocityVoltage(0);
  private final VelocityVoltage backVelocityRequest = new VelocityVoltage(0);
  private final DutyCycleOut frontDutyCycleRequest = new DutyCycleOut(0);

  private final StatusSignal<AngularVelocity> frontVelocity;
  private final StatusSignal<Voltage> frontAppliedVolts;
  private final StatusSignal<Current> frontStatorCurrent;
  private final StatusSignal<Current> frontSupplyCurrent;
  private final StatusSignal<Temperature> frontTemp;

  private final StatusSignal<AngularVelocity> backVelocity;
  private final StatusSignal<Voltage> backAppliedVolts;
  private final StatusSignal<Current> backStatorCurrent;
  private final StatusSignal<Current> backSupplyCurrent;
  private final StatusSignal<Temperature> backTemp;

  private final Debouncer frontConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);
  private final Debouncer backConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  public FlywheelIOTalonFX() {
    frontMotor = new TalonFX(FlywheelConstants.RIGHT_FLYWHEEL_ID);
    backMotor = new TalonFX(FlywheelConstants.LEFT_FLYWHEEL_ID);

    TalonFXConfiguration frontConfig = new TalonFXConfiguration();
    frontConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    frontConfig.CurrentLimits.StatorCurrentLimit = 120;
    frontConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    frontConfig.CurrentLimits.SupplyCurrentLimit = 40;
    frontConfig.MotorOutput.PeakForwardDutyCycle = 1;
    frontConfig.MotorOutput.PeakReverseDutyCycle = 0;
    frontConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    frontConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    frontConfig.Slot0.kP = FlywheelConstants.frontkP;
    frontConfig.Slot0.kI = FlywheelConstants.frontkI;
    frontConfig.Slot0.kD = FlywheelConstants.frontkD;
    frontConfig.Slot0.kS = FlywheelConstants.frontkS;
    frontConfig.Slot0.kV = FlywheelConstants.frontkV;
    tryUntilOk(5, () -> frontMotor.getConfigurator().apply(frontConfig, 0.25));

    // Same as the front config except for the gains
    TalonFXConfiguration backConfig = new TalonFXConfiguration();
    backConfig.CurrentLimits = frontConfig.CurrentLimits;
    backConfig.MotorOutput = frontConfig.MotorOutput;
    backConfig.Slot0.kP = FlywheelConstants.backkP;
    backConfig.Slot0.kI = FlywheelConstants.backkI;
    backConfig.Slot0.kD = FlywheelConstants.backkD;
    backConfig.Slot0.kS = FlywheelConstants.backkS;
    backConfig.Slot0.kV = FlywheelConstants.backkV;
    tryUntilOk(5, () -> backMotor.getConfigurator().apply(backConfig, 0.25));

    frontVelocity = frontMotor.getVelocity();
    frontAppliedVolts = frontMotor.getMotorVoltage();
    frontStatorCurrent = frontMotor.getStatorCurrent();
    frontSupplyCurrent = frontMotor.getSupplyCurrent();
    frontTemp = frontMotor.getDeviceTemp();

    backVelocity = backMotor.getVelocity();
    backAppliedVolts = backMotor.getMotorVoltage();
    backStatorCurrent = backMotor.getStatorCurrent();
    backSupplyCurrent = backMotor.getSupplyCurrent();
    backTemp = backMotor.getDeviceTemp();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0,
        frontVelocity,
        frontAppliedVolts,
        frontStatorCurrent,
        frontSupplyCurrent,
        frontTemp,
        backVelocity,
        backAppliedVolts,
        backStatorCurrent,
        backSupplyCurrent,
        backTemp);
    ParentDevice.optimizeBusUtilizationForAll(frontMotor, backMotor);
  }

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    var frontStatus =
        BaseStatusSignal.refreshAll(
            frontVelocity, frontAppliedVolts, frontStatorCurrent, frontSupplyCurrent, frontTemp);
    var backStatus =
        BaseStatusSignal.refreshAll(
            backVelocity, backAppliedVolts, backStatorCurrent, backSupplyCurrent, backTemp);

    inputs.frontConnected = frontConnectedDebounce.calculate(frontStatus.isOK());
    inputs.frontVelocityRotPerSec = frontVelocity.getValueAsDouble();
    inputs.frontAppliedVolts = frontAppliedVolts.getValueAsDouble();
    inputs.frontStatorCurrentAmps = frontStatorCurrent.getValueAsDouble();
    inputs.frontSupplyCurrentAmps = frontSupplyCurrent.getValueAsDouble();
    inputs.frontTempCelsius = frontTemp.getValueAsDouble();

    inputs.backConnected = backConnectedDebounce.calculate(backStatus.isOK());
    inputs.backVelocityRotPerSec = backVelocity.getValueAsDouble();
    inputs.backAppliedVolts = backAppliedVolts.getValueAsDouble();
    inputs.backStatorCurrentAmps = backStatorCurrent.getValueAsDouble();
    inputs.backSupplyCurrentAmps = backSupplyCurrent.getValueAsDouble();
    inputs.backTempCelsius = backTemp.getValueAsDouble();
  }

  @Override
  public void setVelocity(double frontRotPerSec, double backRotPerSec) {
    frontMotor.setControl(frontVelocityRequest.withVelocity(frontRotPerSec));
    backMotor.setControl(backVelocityRequest.withVelocity(backRotPerSec));
  }

  @Override
  public void setFrontDutyCycle(double dutyCycle) {
    frontMotor.setControl(frontDutyCycleRequest.withOutput(dutyCycle));
  }

  @Override
  public void stopFront() {
    frontMotor.stopMotor();
  }
}
