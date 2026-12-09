// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import frc.robot.Constants.Mode;
import frc.robot.auto.AutoSelector;
import frc.robot.state.InputEvent;
import frc.robot.state.StateMachine;
import frc.robot.subsystems.drive.CommandSwerveDrivetrain;
import frc.robot.subsystems.drive.TunerConstants;
import frc.robot.subsystems.indexer.kicker.KickerIO;
import frc.robot.subsystems.indexer.kicker.KickerIOTalonFX;
import frc.robot.subsystems.indexer.kicker.KickerSubsystem;
import frc.robot.subsystems.indexer.spindexer.SpindexerIO;
import frc.robot.subsystems.indexer.spindexer.SpindexerIOSpark;
import frc.robot.subsystems.indexer.spindexer.SpindexerSubsystem;
import frc.robot.subsystems.intake.deploy.DeployIO;
import frc.robot.subsystems.intake.deploy.DeployIOSpark;
import frc.robot.subsystems.intake.deploy.DeploySubsystem;
import frc.robot.subsystems.intake.roller.RollerIO;
import frc.robot.subsystems.intake.roller.RollerIOSpark;
import frc.robot.subsystems.intake.roller.RollerSubsystem;
import frc.robot.subsystems.shooter.flywheel.FlywheelIO;
import frc.robot.subsystems.shooter.flywheel.FlywheelIOTalonFX;
import frc.robot.subsystems.shooter.flywheel.FlywheelSubsystem;
import frc.robot.subsystems.shooter.hood.HoodIO;
import frc.robot.subsystems.shooter.hood.HoodIOTalonFX;
import frc.robot.subsystems.shooter.hood.HoodSubsystem;
import frc.robot.subsystems.shooter.turret.TurretIO;
import frc.robot.subsystems.shooter.turret.TurretIOTalonFX;
import frc.robot.subsystems.shooter.turret.TurretSubsystem;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOLimelight;

@SuppressWarnings("unused")
public class RobotContainer {
  private double MaxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond) * .5;

  private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond);

  /* Setting up bindings for necessary control of the swerve drive platform */
  private final SwerveRequest.FieldCentric drive =
      new SwerveRequest.FieldCentric()
          .withDeadband(MaxSpeed * 0.1)
          .withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
          .withDriveRequestType(
              DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
  private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
  private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();

  // private static final CommandXboxController driverXbox =
  //     new CommandXboxController(0); // controllers
  // private final CommandXboxController operatorXbox = new CommandXboxController(1);

  private final CommandPS5Controller driverController = new CommandPS5Controller(0);
  private final CommandPS5Controller operatorController = new CommandPS5Controller(1);

  // Real hardware IO only runs on the robot. In sim and replay every subsystem gets an empty IO
  // (no hardware), and in replay its inputs are filled in from the log file instead.
  private static final boolean REAL = Constants.currentMode == Mode.REAL;

  // subsystems :)
  private static final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

  // Vision objects
  private static final Vision leftVision =
      new Vision(
          VisionConstants.LEFT_LIMELIGHT_NAME,
          REAL ? new VisionIOLimelight(VisionConstants.LEFT_LIMELIGHT_NAME) : new VisionIO() {});
  private static final Vision rightVision =
      new Vision(
          VisionConstants.RIGHT_LIMELIGHT_NAME,
          REAL ? new VisionIOLimelight(VisionConstants.RIGHT_LIMELIGHT_NAME) : new VisionIO() {});

  // Shooter Subsystems
  private static final TurretSubsystem turretSubsystem =
      new TurretSubsystem(REAL ? new TurretIOTalonFX() : new TurretIO() {});
  private static final FlywheelSubsystem flywheelSubsystem =
      new FlywheelSubsystem(REAL ? new FlywheelIOTalonFX() : new FlywheelIO() {});
  private static final HoodSubsystem hoodSubsystem =
      new HoodSubsystem(REAL ? new HoodIOTalonFX() : new HoodIO() {});

  // Intake Subystems
  private static final DeploySubsystem deploySubsystem =
      new DeploySubsystem(REAL ? new DeployIOSpark() : new DeployIO() {});
  private static final RollerSubsystem rollerSubsystem =
      new RollerSubsystem(REAL ? new RollerIOSpark() : new RollerIO() {});

  // Indexer Subsystems
  private static final SpindexerSubsystem spindexerSubsystem =
      new SpindexerSubsystem(REAL ? new SpindexerIOSpark() : new SpindexerIO() {});
  private static final KickerSubsystem kickerSubsystem =
      new KickerSubsystem(REAL ? new KickerIOTalonFX() : new KickerIO() {});

  private final AutoSelector autoSelector = new AutoSelector();

  public RobotContainer() {
    configureBindings();
  }

  private void configureBindings() {
    drivetrain.setDefaultCommand(
        drivetrain.applyRequest(
            () -> {
              return drive
                  .withVelocityX(-driverController.getLeftY() * MaxSpeed * 0.5)
                  .withVelocityY(-driverController.getLeftX() * MaxSpeed * 0.5)
                  .withRotationalRate(-driverController.getRightX() * MaxAngularRate * 0.5);
            }));

    driverController
        .L2()
        .whileTrue(
            drivetrain.applyRequest(
                () ->
                    drive
                        .withVelocityX(-driverController.getLeftY() * MaxSpeed)
                        .withVelocityY(-driverController.getLeftX() * MaxSpeed)
                        .withRotationalRate(-driverController.getRightX() * MaxAngularRate)));

    driverController
        .R2()
        .onTrue(StateMachine.getInstance().applyInputCommand(InputEvent.R2_PRESSED));
    driverController
        .R2()
        .onFalse(StateMachine.getInstance().applyInputCommand(InputEvent.R2_RELEASED));

    driverController
        .L1()
        .onTrue(StateMachine.getInstance().applyInputCommand(InputEvent.L1_PRESSED));

    driverController
        .cross()
        .onTrue(StateMachine.getInstance().applyInputCommand(InputEvent.CROSS_PRESSED));
    driverController
        .cross()
        .onFalse(StateMachine.getInstance().applyInputCommand(InputEvent.CROSS_RELEASED));

    driverController.povDown().onTrue(hoodSubsystem.zero());

    driverController.options().onTrue(drivetrain.runOnce(() -> drivetrain.seedFieldCentric()));
  }

  public Command getAutonomousCommand() {
    if (autoSelector.getSelectedAuto() != null) {
      return autoSelector.getSelectedAuto();
    }

    return Commands.none();
  }

  public AutoSelector getAutoSelector() {
    return autoSelector;
  }

  public static CommandSwerveDrivetrain getDrivetrain() {
    return drivetrain;
  }

  public static Vision getLeftVision() {
    return leftVision;
  }

  public static Vision getRightVision() {
    return rightVision;
  }

  public static TurretSubsystem getTurretSubsystem() {
    return turretSubsystem;
  }

  public static FlywheelSubsystem getFlywheelSubsystem() {
    return flywheelSubsystem;
  }

  public static HoodSubsystem getHoodSubsystem() {
    return hoodSubsystem;
  }

  public static DeploySubsystem getDeploySubsystem() {
    return deploySubsystem;
  }

  public static RollerSubsystem getRollerSubsystem() {
    return rollerSubsystem;
  }

  public static SpindexerSubsystem getSpindexerSubsystem() {
    return spindexerSubsystem;
  }

  public static KickerSubsystem getKickerSubsystem() {
    return kickerSubsystem;
  }
}
