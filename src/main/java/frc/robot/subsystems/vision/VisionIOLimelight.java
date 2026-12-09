package frc.robot.subsystems.vision;

import frc.robot.util.LimelightHelpers;
import frc.robot.util.LimelightHelpers.PoseEstimate;
import frc.robot.util.LimelightHelpers.RawFiducial;

/** Vision IO for a Limelight, using MegaTag2 pose estimates. */
public class VisionIOLimelight implements VisionIO {
  private final String limelightName;

  /**
   * @param name The name of the Limelight camera to use (e.g., "limelight-left").
   */
  public VisionIOLimelight(String name) {
    this.limelightName = name;

    LimelightHelpers.setPipelineIndex(limelightName, 0);
    LimelightHelpers.SetIMUAssistAlpha(limelightName, .01);
    LimelightHelpers.SetIMUMode(limelightName, 1);
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    inputs.targetValid = LimelightHelpers.getTV(limelightName);

    RawFiducial[] fiducials = LimelightHelpers.getRawFiducials(limelightName);
    int[] ids = new int[fiducials.length];
    for (int i = 0; i < fiducials.length; i++) {
      ids[i] = fiducials[i].id;
    }
    inputs.tagIds = ids;

    PoseEstimate estimate = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(limelightName);
    inputs.hasPoseEstimate = estimate != null;
    if (estimate != null) {
      inputs.poseEstimate = estimate.pose;
      inputs.poseTimestampSeconds = estimate.timestampSeconds;
      inputs.poseTagCount = estimate.tagCount;
    }
  }

  @Override
  public void setRobotOrientation(
      double yawDegrees, double yawRate, double pitchDegrees, double rollDegrees) {
    LimelightHelpers.SetRobotOrientation(
        limelightName, yawDegrees, yawRate, pitchDegrees, 0, rollDegrees, 0);
  }
}
