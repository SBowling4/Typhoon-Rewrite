package frc.robot.util;

import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.event.EventLoop;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/**
 * An Xbox controller that fixes the button and axis layout in simulation on macOS.
 *
 * <p>The sim GUI on macOS doesn't recognize the Xbox Wireless Controller (over Bluetooth) as a
 * gamepad, so it reports the controller's raw layout instead of WPILib's Xbox layout. This class
 * remaps the controls that differ. On the real robot (and anywhere else) it behaves exactly like
 * {@link CommandXboxController}.
 *
 * <p>Raw macOS layout (measured in the sim GUI): left bumper = button 7, right bumper = button 8,
 * start = button 12, right stick X/Y = axes 2/3, right trigger = axis 4, left trigger = axis 5.
 * Triggers rest at -1 and read 1 when fully pressed. A and the left stick match WPILib's layout. B,
 * X, Y, back and the stick buttons were not measured and are not remapped.
 */
public class MappedXboxController extends CommandXboxController {
  /** Set to false if the sim GUI shows a "Map gamepad" checkbox and it is ticked. */
  private static final boolean ENABLE_MAC_SIM_REMAP = true;

  private static final int RAW_LEFT_BUMPER = 7;
  private static final int RAW_RIGHT_BUMPER = 8;
  private static final int RAW_START = 12;
  private static final int RAW_RIGHT_X = 2;
  private static final int RAW_RIGHT_Y = 3;
  private static final int RAW_RIGHT_TRIGGER = 4;
  private static final int RAW_LEFT_TRIGGER = 5;

  private final boolean remap;

  public MappedXboxController(int port) {
    super(port);
    remap =
        ENABLE_MAC_SIM_REMAP
            && RobotBase.isSimulation()
            && System.getProperty("os.name", "").toLowerCase().contains("mac");
  }

  /** Whether the macOS sim remap is active. */
  public boolean isRemapped() {
    return remap;
  }

  private EventLoop defaultLoop() {
    return CommandScheduler.getInstance().getDefaultButtonLoop();
  }

  /** Converts a raw trigger reading (-1 released to 1 pressed) to WPILib's 0 to 1 range. */
  private static double rawTriggerToStandard(double raw) {
    return (raw + 1.0) / 2.0;
  }

  @Override
  public Trigger leftBumper() {
    return leftBumper(defaultLoop());
  }

  @Override
  public Trigger leftBumper(EventLoop loop) {
    return remap ? button(RAW_LEFT_BUMPER, loop) : super.leftBumper(loop);
  }

  @Override
  public Trigger rightBumper() {
    return rightBumper(defaultLoop());
  }

  @Override
  public Trigger rightBumper(EventLoop loop) {
    return remap ? button(RAW_RIGHT_BUMPER, loop) : super.rightBumper(loop);
  }

  @Override
  public Trigger start() {
    return start(defaultLoop());
  }

  @Override
  public Trigger start(EventLoop loop) {
    return remap ? button(RAW_START, loop) : super.start(loop);
  }

  @Override
  public Trigger leftTrigger() {
    return leftTrigger(0.5);
  }

  @Override
  public Trigger leftTrigger(double threshold) {
    return leftTrigger(threshold, defaultLoop());
  }

  @Override
  public Trigger leftTrigger(double threshold, EventLoop loop) {
    return remap
        ? new Trigger(loop, () -> getLeftTriggerAxis() > threshold)
        : super.leftTrigger(threshold, loop);
  }

  @Override
  public Trigger rightTrigger() {
    return rightTrigger(0.5);
  }

  @Override
  public Trigger rightTrigger(double threshold) {
    return rightTrigger(threshold, defaultLoop());
  }

  @Override
  public Trigger rightTrigger(double threshold, EventLoop loop) {
    return remap
        ? new Trigger(loop, () -> getRightTriggerAxis() > threshold)
        : super.rightTrigger(threshold, loop);
  }

  @Override
  public double getRightX() {
    return remap ? getRawAxis(RAW_RIGHT_X) : super.getRightX();
  }

  @Override
  public double getRightY() {
    return remap ? getRawAxis(RAW_RIGHT_Y) : super.getRightY();
  }

  @Override
  public double getLeftTriggerAxis() {
    return remap ? rawTriggerToStandard(getRawAxis(RAW_LEFT_TRIGGER)) : super.getLeftTriggerAxis();
  }

  @Override
  public double getRightTriggerAxis() {
    return remap
        ? rawTriggerToStandard(getRawAxis(RAW_RIGHT_TRIGGER))
        : super.getRightTriggerAxis();
  }
}
