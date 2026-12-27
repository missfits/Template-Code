package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import frc.robot.Constants.VisionConstants;
import frc.robot.subsystems.vision.LocalizationCamera.CameraReading;
import frc.robot.subsystems.vision.filtering.GlobalCrossCameraConsensusFilter;

class VisionFilterTest {
  private CameraReading reading(String name, double x) {
    var pose = new EstimatedRobotPose(new Pose3d(x, 0, 0, new Rotation3d()),
        1.0, List.of(), PoseStrategy.LOWEST_AMBIGUITY);
    return new CameraReading(name, pose, VisionConstants.kSingleTagStdDevs, 1.0, 1);
  }

  @Test
  void acceptsSingleCameraAndNearbyPair() {
    var filter = new GlobalCrossCameraConsensusFilter();
    var first = reading("left", 1);
    var pair = List.of(first, reading("right", 1.1));
    assertEquals(List.of(first), filter.validReadings(List.of(first)));
    assertEquals(pair, filter.validReadings(pair));
  }

  @Test
  void rejectsDisagreeingPair() {
    var filter = new GlobalCrossCameraConsensusFilter();
    assertTrue(filter.validReadings(List.of(reading("left", 1), reading("right", 3))).isEmpty());
  }

  @Test
  void rejectsExcessiveHeightAndTiltInEitherDirection() {
    assertTrue(VisionUtils.poseIsSane(new Pose3d()));
    for (double sign : new double[] {-1, 1}) {
      assertFalse(VisionUtils.poseIsSane(new Pose3d(0, 0, sign, new Rotation3d())));
      assertFalse(VisionUtils.poseIsSane(new Pose3d(0, 0, 0, new Rotation3d(sign, 0, 0))));
      assertFalse(VisionUtils.poseIsSane(new Pose3d(0, 0, 0, new Rotation3d(0, sign, 0))));
    }
  }
}
