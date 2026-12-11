package frc.robot.hardware;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.vision.VisionConstants.Camera;
import frc.robot.subsystems.vision.io.VisionIO;
import frc.robot.subsystems.vision.io.VisionIOPhotonVisionSim;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose2d;

/** Physics simulation. Used for {@code simulateJava} and by tests that build the robot. */
public final class SimHardware implements RobotHardware {

  /** No simulated gyro: {@code Drive} falls back to integrating module kinematics. */
  @Override
  public GyroIO gyro() {
    return new GyroIO() {};
  }

  @Override
  public ModuleIO module(
      SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
          constants) {
    return new ModuleIOSim(constants);
  }

  @Override
  public VisionIO camera(Camera camera, Supplier<Pose2d> robotPose) {
    return new VisionIOPhotonVisionSim(camera.name(), camera.robotToCamera(), robotPose);
  }
}
