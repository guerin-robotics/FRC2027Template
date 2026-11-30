package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.util.FieldConstants;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.estimation.TargetModel;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionTargetSim;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.util.MathUtil;

class PhotonVisionFieldFrameTest {
  @Test
  void simulatedSingleAndMultiTagSolvesBothReturnCenterRed() {
    assertTrue(HAL.initialize());
    var layout = VisionConstants.aprilTagLayout;
    var robotPose = new Pose3d(-6.5, -0.1, 0.0, new Rotation3d(0.0, 0.0, Math.PI - 0.08));
    var robotToCamera = new Transform3d(0.1, 0.05, 0.6, Rotation3d.ZERO);
    var cameraPose = robotPose.plus(robotToCamera);
    // Rebuilt welded red-wall tags, viewed together from inside the field.
    var targets =
        List.of(15, 16).stream()
            .map(
                id ->
                    new VisionTargetSim(
                        layout.getTagPose(id).orElseThrow(), TargetModel.kAprilTag36h11, id))
            .toList();
    try (var camera = new PhotonCamera("field-frame-test");
        var sim =
            new PhotonCameraSim(
                camera, SimCameraProperties.PERFECT_90DEG(), FieldConstants.loadNativeField())) {
      sim.enableRawStream(false);
      sim.enableProcessedStream(false);
      var single = sim.process(0.0, cameraPose, targets.subList(0, 1));
      var multi = sim.process(0.0, cameraPose, targets);
      assertEquals(1, single.getTargets().size());
      assertEquals(2, multi.getTargets().size());
      var estimator = new PhotonPoseEstimator(layout, robotToCamera);
      assertPoseNear(
          robotPose, estimator.estimateLowestAmbiguityPose(single).orElseThrow().estimatedPose);
      assertPoseNear(
          robotPose, estimator.estimateCoprocMultiTagPose(multi).orElseThrow().estimatedPose);
    }
  }

  private static void assertPoseNear(Pose3d expected, Pose3d actual) {
    assertEquals(0.0, expected.getTranslation().getDistance(actual.getTranslation()), 0.02);
    double angle = actual.getRotation().relativeTo(expected.getRotation()).getAngle();
    assertEquals(0.0, MathUtil.angleModulus(angle), 0.02);
  }
}
