package frc.robot.hardware;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import frc.robot.Constants.Mode;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.vision.VisionConstants.Camera;
import frc.robot.subsystems.vision.io.VisionIO;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose2d;

/**
 * Which IO implementation each device gets, chosen once per {@link Mode}. This is the robot's
 * "profile": {@code RobotContainer} asks it for every IO and never switches on the mode itself.
 *
 * <ul>
 *   <li>{@link RealHardware} constructs the Phoenix and PhotonVision devices.
 *   <li>{@link SimHardware} constructs the physics-sim IOs.
 *   <li>{@link ReplayHardware} returns IOs that do nothing, so AdvantageKit can replay the logged
 *       inputs into them.
 * </ul>
 *
 * <p><b>No default methods, on purpose.</b> Adding a device means adding one method here, and the
 * compiler then refuses to build until all three profiles implement it. A default would let a
 * forgotten real implementation silently do nothing on the robot.
 */
public interface RobotHardware {

  GyroIO gyro();

  /** The IO for one swerve module, from its {@code TunerConstants} entry. */
  ModuleIO module(
      SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
          constants);

  /**
   * The IO for one camera.
   *
   * @param robotPose where the simulated camera sees from; only {@link SimHardware} reads it
   */
  VisionIO camera(Camera camera, Supplier<Pose2d> robotPose);

  /**
   * The profile for {@code mode}. Exhaustive: a new {@link Mode} does not compile until handled.
   */
  static RobotHardware forMode(Mode mode) {
    return switch (mode) {
      case REAL -> new RealHardware();
      case SIM -> new SimHardware();
      case REPLAY -> new ReplayHardware();
    };
  }
}
