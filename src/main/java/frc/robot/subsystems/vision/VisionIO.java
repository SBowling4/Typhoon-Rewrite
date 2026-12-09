package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose2d;
import org.littletonrobotics.junction.AutoLog;

/** Hardware interface for one vision camera. */
public interface VisionIO {
  @AutoLog
  class VisionIOInputs {
    /** Whether the camera currently sees any target. */
    public boolean targetValid = false;

    /** IDs of all AprilTags the camera currently sees. */
    public int[] tagIds = new int[] {};

    /** Whether a MegaTag2 robot pose estimate was available this cycle. */
    public boolean hasPoseEstimate = false;

    /** MegaTag2 robot pose estimate, in WPILib blue-origin field coordinates. */
    public Pose2d poseEstimate = Pose2d.kZero;

    /** FPGA timestamp the pose estimate was captured at, in seconds. */
    public double poseTimestampSeconds = 0.0;

    /** Number of tags used in the pose estimate. */
    public int poseTagCount = 0;
  }

  /** Reads the latest camera results into {@code inputs}. */
  default void updateInputs(VisionIOInputs inputs) {}

  /** Sends the robot's orientation to the camera for MegaTag2 and IMU fusion. */
  default void setRobotOrientation(
      double yawDegrees, double yawRate, double pitchDegrees, double rollDegrees) {}
}
