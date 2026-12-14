package frc.robot.hardware;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.vision.VisionConstants.Camera;
import frc.robot.subsystems.vision.io.VisionIO;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose2d;

/**
 * Log replay. Every IO is a no-op, so the only inputs a subsystem sees are the ones AdvantageKit
 * reads back from the log. Each device still needs its own IO instance, one per camera and per
 * module, so every logged input has somewhere to be replayed into.
 */
public final class ReplayHardware implements RobotHardware {

  @Override
  public GyroIO gyro() {
    return new GyroIO() {};
  }

  @Override
  public ModuleIO module(
      SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
          constants) {
    return new ModuleIO() {};
  }

  @Override
  public VisionIO camera(Camera camera, Supplier<Pose2d> robotPose) {
    return new VisionIO() {};
  }
}
