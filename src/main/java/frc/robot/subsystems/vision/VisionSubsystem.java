// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.vision;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.VisionConstants;
import frc.robot.subsystems.drivetrain.CommandSwerveDrivetrain;
import frc.robot.subsystems.vision.LocalizationCamera.CameraReading;
import frc.robot.subsystems.vision.filtering.GlobalCrossCameraConsensusFilter;
import frc.robot.subsystems.vision.filtering.LocalCameraPoseConsistencyFilter;
import frc.robot.subsystems.vision.filtering.LocalDistanceToFusedPoseFilter;
import frc.robot.subsystems.vision.filtering.LocalPoseZRollPitchFilter;

public class VisionSubsystem extends SubsystemBase {
  private final List<LocalizationCamera> cameras = new ArrayList<>();
  private final LocalVisionFilterPipeline local = new LocalVisionFilterPipeline();
  private final GlobalVisionFilterPipeline global = new GlobalVisionFilterPipeline();
  private List<CameraReading> validReadings = List.of();

  public VisionSubsystem(CommandSwerveDrivetrain drivetrain) {
    local.addFilter("poseZRollPitch", new LocalPoseZRollPitchFilter());
    local.addFilter("poseConsistency", new LocalCameraPoseConsistencyFilter());
    local.addFilter("distanceToFusedPose", new LocalDistanceToFusedPoseFilter(drivetrain));
    global.addFilter("crossCameraConsensus", new GlobalCrossCameraConsensusFilter());

    addCamera(VisionConstants.CAMERA1_NAME, VisionConstants.ROBOT_TO_CAM1_3D, drivetrain);
    addCamera(VisionConstants.CAMERA2_NAME, VisionConstants.ROBOT_TO_CAM2_3D, drivetrain);
  }

  private void addCamera(String name, Transform3d transform, CommandSwerveDrivetrain drivetrain) {
    if (name != null && !name.isBlank() && transform != null) {
      cameras.add(new LocalizationCamera(name, transform, () -> drivetrain.getState().Pose.getRotation()));
    }
  }

  public List<CameraReading> getValidCameraReadings() {
    return validReadings;
  }

  @Override
  public void periodic() {
    local.updateSmartDashboardToggles();
    global.updateSmartDashboardToggles();
    List<CameraReading> fresh = new ArrayList<>();
    for (var camera : cameras) {
      camera.updateCameraReading(local).ifPresent(fresh::add);
    }
    validReadings = global.runAll(fresh).stream()
        .sorted(Comparator.comparingDouble(CameraReading::timestampSeconds))
        .toList();
  }
}
