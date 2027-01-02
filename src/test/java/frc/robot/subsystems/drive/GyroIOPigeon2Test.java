package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;

import com.ctre.phoenix6.configs.MountPoseConfigs;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.Pigeon3Configuration;
import org.junit.jupiter.api.Test;

class GyroIOPigeon2Test {
  @Test
  void keepsTheMountCalibrationFromEitherConfig() {
    var mount =
        new MountPoseConfigs()
            .withMountPoseYaw(1.0)
            .withMountPosePitch(-2.0)
            .withMountPoseRoll(3.0);

    var fromPigeon3 =
        GyroIOPigeon2.toPigeon2(new Pigeon3Configuration().withMountPose(mount)).MountPose;
    assertEquals(1.0, fromPigeon3.MountPoseYaw);
    assertEquals(-2.0, fromPigeon3.MountPosePitch);
    assertEquals(3.0, fromPigeon3.MountPoseRoll);

    var pigeon2 = new Pigeon2Configuration().withMountPose(mount);
    assertSame(pigeon2, GyroIOPigeon2.toPigeon2(pigeon2));
    assertEquals(0.0, GyroIOPigeon2.toPigeon2(null).MountPose.MountPoseYaw);
  }
}
