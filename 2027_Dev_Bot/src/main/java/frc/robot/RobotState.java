package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

@SuppressWarnings("unused")
public class RobotState {
  private String gameSpecificMessage = null;

  public record AprilTagObservation(String cameraName, int tagId, Pose2d robotPoseFromCamera) {}
  ;

  private final List<AprilTagObservation> aprilTagObservations = new ArrayList<>();

  private Pose2d fieldToRobot = Pose2d.kZero;
  private double lastTimestamp = Double.MIN_NORMAL;

  private ChassisSpeeds measuredFieldRelativeSpeeds = new ChassisSpeeds();

  public RobotState() {}

  public void addPoseObservation(
      double timestamp,
      Pose2d robotPose,
      ChassisSpeeds robotRelativeChassisVelocities,
      ChassisSpeeds fieldRelativeChassisVelocities,
      double yaw,
      double yawRate,
      double yawAccel) {
    updateRobotPoseIfNewer(timestamp, robotPose);
    this.measuredFieldRelativeSpeeds = fieldRelativeChassisVelocities;
  }

  public void addOdometryMeasurement(double timestamp, Pose2d pose) {
    updateRobotPoseIfNewer(timestamp, pose);
  }

  public Pose2d getFieldToRobotPose() {
    return fieldToRobot;
  }

  public ChassisSpeeds getMeasuredFieldRelativeSpeeds() {
    return measuredFieldRelativeSpeeds;
  }

  public void setGameSpecificMessage(String message) {
    this.gameSpecificMessage = message;
  }

  public Optional<String> getGameSpecificMessage() {
    return Optional.ofNullable(gameSpecificMessage);
  }

  public void addVisionObservation(AprilTagObservation... observations) {
    aprilTagObservations.clear();
    aprilTagObservations.addAll(List.of(observations));
  }

  public List<AprilTagObservation> getVisionObservations() {
    return aprilTagObservations;
  }

  private void updateRobotPoseIfNewer(double timestamp, Pose2d robotPose) {
    if (timestamp > lastTimestamp) {
      fieldToRobot = robotPose;
      lastTimestamp = timestamp;
    }
  }
}
