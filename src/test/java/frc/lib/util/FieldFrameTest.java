package frc.lib.util;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.Constants;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.simulation.DriverStationSim;

class FieldFrameTest {
  @Test
  void knownTagPoseIsRelativeToTheCenteredRedOrigin() {
    var nativeField = FieldConstants.loadNativeField();
    Pose3d original = nativeField.getTagPose(1).orElseThrow();
    Pose3d centered = FieldConstants.aprilTagLayout.getTagPose(1).orElseThrow();

    assertEquals(nativeField.getFieldLength() / 2.0 - original.getX(), centered.getX(), 1e-9);
    assertEquals(nativeField.getFieldWidth() / 2.0 - original.getY(), centered.getY(), 1e-9);
    assertEquals(original.getZ(), centered.getZ(), 1e-9);
    assertEquals(
        0.0,
        centered
            .toPose2d()
            .getRotation()
            .minus(original.toPose2d().getRotation())
            .minus(Rotation2d.PI)
            .getRadians(),
        1e-9);
  }

  @Test
  void flipsForBlueAroundTheOriginAndLeavesRedUnflipped() {
    assertTrue(HAL.initialize());
    var originalStation = DriverStationSim.getAllianceStationId();
    boolean originalDisableHAL = Constants.disableHAL;
    var pose = new Pose2d(2.5, -1.0, Rotation2d.fromDegrees(30.0));
    var pose3d = new Pose3d(2.5, -1.0, 0.5, new Rotation3d(0.0, 0.0, Math.PI / 6.0));
    try {
      Constants.disableHAL = false;
      setAlliance(AllianceStationID.RED_1);
      assertFalse(AllianceFlipUtil.shouldFlip());
      assertTrue(AllianceFlipUtil.isRedAlliance());
      assertEquals(pose, AllianceFlipUtil.apply(pose));
      assertEquals(pose3d, AllianceFlipUtil.apply(pose3d));

      setAlliance(AllianceStationID.BLUE_1);
      assertTrue(AllianceFlipUtil.shouldFlip());
      assertFalse(AllianceFlipUtil.isRedAlliance());
      var expected = new Pose2d(-2.5, 1.0, Rotation2d.fromDegrees(-150.0));
      assertEquals(expected, AllianceFlipUtil.apply(pose));
      var flipped3d = AllianceFlipUtil.apply(pose3d);
      assertEquals(expected, flipped3d.toPose2d());
      assertEquals(pose3d.getZ(), flipped3d.getZ(), 1e-9);

      setAlliance(AllianceStationID.UNKNOWN);
      assertFalse(AllianceFlipUtil.shouldFlip());
      assertFalse(AllianceFlipUtil.isRedAlliance());
    } finally {
      Constants.disableHAL = originalDisableHAL;
      setAlliance(originalStation);
    }
  }

  private static void setAlliance(AllianceStationID station) {
    DriverStationSim.setAllianceStationId(station);
    DriverStationSim.notifyNewData();
    AllianceFlipUtil.refresh();
  }
}
