package frc.robot.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import java.util.LinkedList;
import java.util.Optional;
import java.util.function.Supplier;

import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonTrackedTarget;

import frc.robot.Constants.VisionConstants;

public class LocalizationCamera {
  public record CameraReading(String cameraName, EstimatedRobotPose robotPose,
      Matrix<N3, N1> stdDevs, double timestampSeconds, int numTargets) {}

  private static final AprilTagFieldLayout field = AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
  private final PhotonCamera camera;
  private final PhotonPoseEstimator estimator;
  private final Supplier<Rotation2d> heading;
  private final LinkedList<CameraReading> history = new LinkedList<>();
  private final Field2d estimatedField = new Field2d();
  private final String log;
  private final StructPublisher<Pose2d> pose2dPublisher;
  private final StructPublisher<Pose3d> pose3dPublisher;
  private double lastTimestamp = Double.NEGATIVE_INFINITY;

  public LocalizationCamera(String name, Transform3d robotToCamera, Supplier<Rotation2d> heading) {
    camera = new PhotonCamera(name);
    estimator = new PhotonPoseEstimator(field, robotToCamera);
    this.heading = heading;
    log = "vision/" + name;
    var nt = NetworkTableInstance.getDefault();
    pose2dPublisher = nt.getStructTopic("SmartDashboard/" + log + "/estimatedRobotPose2d", Pose2d.struct).publish();
    pose3dPublisher = nt.getStructTopic("SmartDashboard/" + log + "/estimatedRobotPose3d", Pose3d.struct).publish();
    SmartDashboard.putData(log + "/estimatedPoseField", estimatedField);
  }

  public String getCameraName() {
    return camera.getName();
  }

  public LinkedList<CameraReading> getLastCameraReadings() {
    return new LinkedList<>(history);
  }

  public Optional<CameraReading> updateCameraReading(LocalVisionFilterPipeline filters) {
    SmartDashboard.putBoolean(log + "/isConnected", camera.isConnected());
    var reading = latestReading().filter(candidate -> filters.runAll(candidate, this));
    SmartDashboard.putBoolean(log + "/hasReading", reading.isPresent());
    reading.ifPresent(value -> {
      history.addLast(value);
      if (history.size() > VisionConstants.NUM_LAST_EST_POSES) {
        history.removeFirst();
      }
      Pose3d pose = value.robotPose().estimatedPose;
      estimatedField.setRobotPose(pose.toPose2d());
      pose2dPublisher.set(pose.toPose2d());
      pose3dPublisher.set(pose);
      SmartDashboard.putNumber(log + "/numTargetsSeen", value.numTargets());
      SmartDashboard.putNumberArray(log + "/standardDeviations", value.stdDevs().getData());
      SmartDashboard.putNumber(log + "/timestampSeconds", value.timestampSeconds());
    });
    return reading;
  }

  private Optional<CameraReading> latestReading() {
    var results = camera.getAllUnreadResults();
    if (results.isEmpty()) {
      return Optional.empty();
    }
    var result = results.get(results.size() - 1);
    double timestamp = result.getTimestampSeconds();
    if (!Double.isFinite(timestamp) || timestamp <= lastTimestamp || !result.hasTargets()) {
      return Optional.empty();
    }
    lastTimestamp = timestamp;
    var estimate = estimator.estimateCoprocMultiTagPose(result)
        .or(() -> estimator.estimateLowestAmbiguityPose(result));
    if (result.getTargets().size() == 1
        && result.getBestTarget().getPoseAmbiguity() > VisionConstants.MAX_POSE_AMBIGUITY) {
      estimate = estimate.flatMap(pose -> resolveHighAmbiguityPose(result.getBestTarget(), pose));
    }
    if (estimate.isEmpty()) {
      return Optional.empty();
    }

    var pose = estimate.get();
    double distance = 0;
    int count = 0;
    for (var target : pose.targetsUsed) {
      var tag = field.getTagPose(target.getFiducialId());
      if (tag.isPresent()) {
        distance += tag.get().toPose2d().getTranslation()
            .getDistance(pose.estimatedPose.toPose2d().getTranslation());
        count++;
      }
    }
    if (count == 0 || (count == 1 && distance > VisionConstants.VISION_DISTANCE_DISCARD)) {
      return Optional.empty();
    }
    distance /= count;
    var base = count > 1 ? VisionConstants.kMultiTagStdDevs : VisionConstants.kSingleTagStdDevs;
    var stdDevs = base.times(1 + distance * distance / VisionConstants.STD_DEV_SCALER);
    return Optional.of(new CameraReading(getCameraName(), pose, stdDevs, timestamp, count));
  }

  // Compare both single-tag solutions against the drivetrain's field-relative heading.
  private Optional<EstimatedRobotPose> resolveHighAmbiguityPose(
      PhotonTrackedTarget target, EstimatedRobotPose estimate) {
    var tag = field.getTagPose(target.getFiducialId());
    if (tag.isEmpty()) {
      return Optional.empty();
    }
    var cameraToRobot = estimator.getRobotToCameraTransform().inverse();
    var best = tag.get().transformBy(target.getBestCameraToTarget().inverse()).transformBy(cameraToRobot);
    var alternate = tag.get().transformBy(target.getAlternateCameraToTarget().inverse()).transformBy(cameraToRobot);
    Rotation2d reference = heading.get();
    double bestError = Math.abs(best.toPose2d().getRotation().minus(reference).getRadians());
    double alternateError = Math.abs(alternate.toPose2d().getRotation().minus(reference).getRadians());
    return Optional.of(new EstimatedRobotPose(alternateError < bestError ? alternate : best,
        estimate.timestampSeconds, estimate.targetsUsed, estimate.strategy));
  }
}
