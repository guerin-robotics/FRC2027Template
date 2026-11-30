package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import bline.field.FlippingUtil;
import bline.path.Path;
import frc.lib.util.FieldConstants;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

class AutoPreviewTest {
  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
  }

  @Test
  void drawsDestinationWhenPathStartsFromLivePose() {
    var destination = new Translation2d(3.0, 2.0);
    var preview =
        new AutoPreview(name -> new Path(new Path.Waypoint(destination, 0.0, Rotation2d.ZERO)));

    preview.update(List.of("test"), false, false, Pose2d.ZERO);

    assertEquals(
        List.of(new Pose2d(destination, Rotation2d.ZERO)),
        preview.getField().getObject("path").getPoses());
  }

  @Test
  void drawsFlippedAndMirroredPathAndLiveMarkersInBlueWallCoordinates() {
    var preview =
        new AutoPreview(
            name ->
                new Path(
                    new Path.Waypoint(new Translation2d(1.5, 2.0), 0.0, Rotation2d.ZERO),
                    new Path.TranslationTarget(new Translation2d(3.0, 2.5))));
    var robotPose = new Pose2d(-2.0, 1.0, Rotation2d.fromDegrees(30.0));
    var expectedRobot =
        new Pose2d(
            FieldConstants.halfLength + 2.0,
            FieldConstants.halfWidth - 1.0,
            Rotation2d.fromDegrees(-150.0));
    preview.update(List.of("test"), true, true, robotPose);
    var field = preview.getField();
    var first = new Pose2d(FlippingUtil.fieldSizeX - 1.5, 2.0, Rotation2d.ZERO);
    var last = new Pose2d(FlippingUtil.fieldSizeX - 3.0, 2.5, Rotation2d.ZERO);
    assertEquals(List.of(first, last), field.getObject("path").getPoses());
    assertEquals(expectedRobot, field.getRobotPose());

    preview.showRobot(Pose2d.ZERO);
    assertEquals(
        new Pose2d(FieldConstants.halfLength, FieldConstants.halfWidth, Rotation2d.PI),
        field.getRobotPose());
    preview.showActivePath(
        new Translation2d[] {
          new Translation2d(
              FieldConstants.halfLength - first.getX(), FieldConstants.halfWidth - 2.0),
          new Translation2d(FieldConstants.halfLength - last.getX(), FieldConstants.halfWidth - 2.5)
        });
    assertEquals(List.of(first, last), field.getObject("activePath").getPoses());
    preview.showClosestPoint(robotPose);
    assertEquals(expectedRobot, field.getObject("closestPoint").getPose());
  }
}
