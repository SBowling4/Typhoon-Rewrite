package frc.robot.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotContainer;
import frc.robot.subsystems.drive.CommandSwerveDrivetrain;
import org.littletonrobotics.junction.Logger;

/** Subsystem for handling vision processing for one camera. */
public class Vision extends SubsystemBase {
  private final VisionIO io;
  private final VisionIOInputsAutoLogged inputs = new VisionIOInputsAutoLogged();

  private final CommandSwerveDrivetrain drivetrain;

  private final String logPrefix;

  private final AprilTagFieldLayout layout;

  /**
   * Constructor for the vision subsystem.
   *
   * @param name The name of the camera (used for log keys), e.g. "limelight-left".
   * @param io The camera IO.
   */
  public Vision(String name, VisionIO io) {
    this.io = io;
    this.drivetrain = RobotContainer.getDrivetrain();
    this.logPrefix = "Vision/" + name;
    this.layout = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);
  }

  /* Checks if the camera has a valid target. */
  public boolean targetValid() {
    return inputs.targetValid;
  }

  /**
   * Gets the IDs of all AprilTags currently detected by the camera.
   *
   * @return An int array of detected AprilTag IDs, empty if none detected.
   */
  public int[] getTargetIDs() {
    return inputs.tagIds;
  }

  public Pose3d[] getTargetPoses() {
    int[] ids = getTargetIDs();

    Pose3d[] poses = new Pose3d[ids.length];
    for (int i = 0; i < ids.length; i++) {
      poses[i] = layout.getTagPose(ids[i]).orElse(new Pose3d());
    }

    return poses;
  }

  /**
   * Checks if a specific AprilTag ID is currently detected.
   *
   * @param id The AprilTag ID to check for.
   * @return True if the tag is detected, false otherwise.
   */
  public boolean isTagDetected(int id) {
    for (int detectedId : getTargetIDs()) {
      if (detectedId == id) return true;
    }
    return false;
  }

  @Override
  public void periodic() {
    // Update bot orientation for MT2 pose estimation + LL imu fusing
    io.setRobotOrientation(
        drivetrain.getState().Pose.getRotation().getDegrees(),
        drivetrain.getState().Speeds.omegaRadiansPerSecond,
        drivetrain.getPigeon2().getPitch().getValueAsDouble(),
        drivetrain.getPigeon2().getRoll().getValueAsDouble());

    io.updateInputs(inputs);
    Logger.processInputs(logPrefix, inputs);

    boolean accepted = targetValid() && inputs.hasPoseEstimate;

    // if (inputs.poseTagCount == 1) { ... reject ambiguous single-tag estimates ... }

    if (accepted) {
      drivetrain.addVisionMeasurement(inputs.poseEstimate, inputs.poseTimestampSeconds);
    }

    log(accepted);
  }

  private void log(boolean accepted) {
    Logger.recordOutput(logPrefix + "/Target Valid", targetValid());
    Logger.recordOutput(logPrefix + "/Targets", getTargetPoses());
    Logger.recordOutput(logPrefix + "/Accepted", accepted);
    Logger.recordOutput(
        logPrefix + "/BotPose",
        targetValid() && inputs.hasPoseEstimate ? inputs.poseEstimate : new Pose2d());
  }
}
