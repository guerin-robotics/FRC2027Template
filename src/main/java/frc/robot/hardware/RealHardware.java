package frc.robot.hardware;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.vision.VisionConstants.Camera;
import frc.robot.subsystems.vision.io.VisionIO;
import frc.robot.subsystems.vision.io.VisionIOPhotonVision;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose2d;

/** The robot's real devices. Every IO constructed here talks to hardware. */
public final class RealHardware implements RobotHardware {

  @Override
  public GyroIO gyro() {
    return new GyroIOPigeon2();
  }

  @Override
  public ModuleIO module(
      SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
          constants) {
    return new ModuleIOTalonFX(constants);
  }

  @Override
  public VisionIO camera(Camera camera, Supplier<Pose2d> robotPose) {
    return new VisionIOPhotonVision(camera.name(), camera.robotToCamera());
  }
}
