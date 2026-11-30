package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.assertEquals;

import frc.lib.util.FieldConstants;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

class BLineFieldFrameTest {
  @Test
  void convertsBlueOriginPoseToCenterRedAndBack() {
    var blinePose = new Pose2d(1.5, 2.0, Rotation2d.fromDegrees(60.0));
    var centered = BLineAutos.convertFieldFrame(blinePose);
    assertEquals(
        new Pose2d(
            FieldConstants.halfLength - 1.5,
            FieldConstants.halfWidth - 2.0,
            Rotation2d.fromDegrees(-120.0)),
        centered);
    assertEquals(blinePose, BLineAutos.convertFieldFrame(centered));
  }
}
