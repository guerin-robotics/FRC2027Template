// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.vision.io;

import frc.lib.util.FieldConstants;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;
import java.util.function.Supplier;
import org.wpilib.drivers.vision.limelight.Limelight;
import org.wpilib.drivers.vision.limelight.LimelightResults;
import org.wpilib.drivers.vision.limelight.PoseEstimateConfig;
import org.wpilib.drivers.vision.limelight.PoseEstimateType;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

/**
 * IO implementation for the Systemcore's built-in vision, which runs Limelight's AprilTag pipeline
 * on USB cameras plugged into the Systemcore. It also works with a Limelight camera.
 *
 * <p>Use {@link Limelight#SYSTEMCORE_USB0} to {@link Limelight#SYSTEMCORE_USB3} as the name.
 */
public class VisionIOLimelight implements VisionIO {
  /** Frames that hold no usable pose. Quality filtering belongs to {@code Vision}. */
  private static final int UNUSABLE =
      PoseEstimateConfig.REJECT_DECODE_ERROR
          | PoseEstimateConfig.REJECT_NONFINITE
          | PoseEstimateConfig.REJECT_NO_TIMESTAMP
          | PoseEstimateConfig.REJECT_MISSING_POSE
          | PoseEstimateConfig.REJECT_BAD_METADATA
          | PoseEstimateConfig.REJECT_NO_FIELDED_TAGS;

  private final Limelight camera;
  private final Supplier<Rotation2d> rotationSupplier;

  /**
   * Creates a new VisionIOLimelight.
   *
   * @param name The Systemcore USB port name, or the configured name of a Limelight.
   * @param robotToCamera The 3D position of the camera relative to the robot. An all-zero transform
   *     leaves the position set in the camera's web page in use.
   * @param rotationSupplier The estimated robot heading in Center/Red, used for MegaTag 2.
   */
  public VisionIOLimelight(
      String name, Transform3d robotToCamera, Supplier<Rotation2d> rotationSupplier) {
    camera =
        new Limelight(
            name, new Pose3d(robotToCamera.getTranslation(), robotToCamera.getRotation()));
    this.rotationSupplier = rotationSupplier;
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    // MegaTag 2 takes the heading in the same blue-origin frame that its poses come back in.
    camera.setRobotOrientation(rotationSupplier.get().plus(Rotation2d.PI).getDegrees());

    Set<Integer> tagIds = new TreeSet<>();
    List<PoseObservation> poseObservations = new ArrayList<>();
    for (var results : camera.readResultsQueue()) {
      inputs.latestTargetObservation =
          results.valid
              ? new TargetObservation(
                  Rotation2d.fromDegrees(results.txDegrees),
                  Rotation2d.fromDegrees(results.tyDegrees))
              : new TargetObservation(Rotation2d.ZERO, Rotation2d.ZERO);
      inputs.latencySeconds =
          (results.captureLatencyMillis + results.targetingLatencyMillis) / 1000.0;
      inputs.hasCalibration = results.intrinsics.customCalibration;

      for (var fiducial : results.fiducialTargets) {
        if (fiducial.fielded) {
          tagIds.add(fiducial.fiducialId);
        }
      }
      addObservation(
          poseObservations, results, PoseEstimateType.MT1_WPIBLUE, PoseObservationType.MEGATAG_1);
      addObservation(
          poseObservations, results, PoseEstimateType.MT2_WPIBLUE, PoseObservationType.MEGATAG_2);
    }
    inputs.connected = camera.isConnected();
    // Frames queue in arrival order. The pose estimator drops newer corrections when it is given an
    // older one, so hand them over in capture order.
    poseObservations.sort(Comparator.comparingDouble(PoseObservation::timestamp));
    inputs.poseObservations = poseObservations.toArray(new PoseObservation[0]);
    inputs.tagIds = tagIds.stream().mapToInt(Integer::intValue).toArray();
  }

  private void addObservation(
      List<PoseObservation> observations,
      LimelightResults results,
      PoseEstimateType estimateType,
      PoseObservationType observationType) {
    var estimate = camera.getPoseEstimate(estimateType, results);
    if (estimate.fieldedTagCount == 0 || (estimate.rejectionFlags & UNUSABLE) != 0) {
      return;
    }
    // MegaTag 2 takes its heading from the robot, so it has no ambiguity. Neither does a multi-tag
    // MegaTag 1 solve.
    double ambiguity =
        observationType == PoseObservationType.MEGATAG_1 && estimate.fieldedTagCount == 1
            ? estimate.getFieldedFiducials()[0].ambiguity
            : 0.0;
    observations.add(
        new PoseObservation(
            estimate.timestampSeconds,
            toCenterRed(results.getRobotPose(estimateType)),
            ambiguity,
            estimate.fieldedTagCount,
            estimate.avgTagDistanceMeters,
            observationType));
  }

  // Limelight's 2027 beta keeps its 2026 frames. Even its "centered" pose is rotated 180 degrees
  // from Center/Red, so start from the blue-origin pose, whose definition is not in doubt.
  // TODO(2027 field): Limelight plans to move to a new centered frame. Recheck on every WPILib
  // update.
  private static Pose3d toCenterRed(Pose3d blueOrigin) {
    return new Pose3d(
        FieldConstants.halfLength - blueOrigin.getX(),
        FieldConstants.halfWidth - blueOrigin.getY(),
        blueOrigin.getZ(),
        blueOrigin.getRotation().rotateBy(new Rotation3d(0.0, 0.0, Math.PI)));
  }
}
