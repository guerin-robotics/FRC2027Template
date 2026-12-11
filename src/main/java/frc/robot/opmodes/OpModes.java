package frc.robot.opmodes;

import frc.robot.RobotContainer;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.wpilib.hardware.hal.RobotMode;

/**
 * Registers every OpMode the robot offers. Called once from the {@code Robot} constructor.
 *
 * <p>2027 selects the robot program on the Driver Station, not on a dashboard chooser:
 *
 * <ul>
 *   <li><b>Teleoperated "Drive"</b>: the only teleop OpMode, {@link TeleopOpMode}. Bindings are
 *       global (made in {@code RobotContainer}) and the work every enable needs runs in {@code
 *       Robot.disabledExit()}, so it is empty until there is teleop-only game logic to put in it.
 *   <li><b>Autonomous</b>: one OpMode per BLine routine <i>per side</i>, {@code "<routine> (Left)"}
 *       and {@code "<routine> (Right)"}. Paths are authored blue-left; the Right OpMode mirrors
 *       them. This replaces the old "Auto Choices" and "Auto Side" dashboard choosers. The
 *       selection is logged by AdvantageKit's OpMode support, so it replays.
 *   <li><b>Utility</b>: characterization and SysId routines. Nothing here is reachable from
 *       Teleoperated or Autonomous, which is what the old held-button test-mode gate protected.
 * </ul>
 */
public final class OpModes {

  private OpModes() {}

  /**
   * @param robot the robot the OpModes are added to
   * @param container the routines to register
   * @param outcomes where each auto reports its duration and outcome
   */
  public static void register(
      LoggedOpModeRobot robot, RobotContainer container, AutoOutcomeLogger outcomes) {
    robot.addOpMode(RobotMode.TELEOPERATED, "Drive", TeleopOpMode::new);

    container
        .autoRoutines()
        .forEach(
            (name, routine) -> {
              robot.addOpMode(
                  RobotMode.AUTONOMOUS,
                  name + " (Left)",
                  "Auto",
                  () -> new AutoOpMode(container, outcomes, name, routine, false));
              robot.addOpMode(
                  RobotMode.AUTONOMOUS,
                  name + " (Right)",
                  "Auto",
                  () -> new AutoOpMode(container, outcomes, name, routine, true));
            });

    container
        .utilityRoutines()
        .forEach(
            (name, routine) ->
                robot.addOpMode(
                    RobotMode.UTILITY,
                    name,
                    "Characterization",
                    () -> new CommandOpMode(name, routine)));
  }
}
