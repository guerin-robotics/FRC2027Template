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
    // Absolute Center/Red pose of tag 1 on the 2026 Rebuilt welded field.
    Pose3d tag = FieldConstants.aprilTagLayout.getTagPose(1).orElseThrow();
    assertEquals(-3.6075, tag.getX(), 1e-4);
    assertEquals(-3.3903, tag.getY(), 1e-4);
    assertEquals(0.889, tag.getZ(), 1e-4);
    assertEquals(0.0, tag.toPose2d().getRotation().getRadians(), 1e-9);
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
