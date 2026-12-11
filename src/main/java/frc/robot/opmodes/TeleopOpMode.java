package frc.robot.opmodes;

import org.wpilib.opmode.OpMode;

/**
 * The only teleop OpMode. It is empty on purpose, and it is where teleop-only behavior goes.
 *
 * <p>Two things are deliberately <b>not</b> here:
 *
 * <ul>
 *   <li><b>Driving and button bindings.</b> The default drive command and every {@code Triggers}
 *       binding are made globally in {@code RobotContainer}, so they work in any enabled mode.
 *   <li><b>The work every enable needs</b> (drive brake mode, hoot logging). {@code
 *       Robot.disabledExit()} does it before any OpMode's {@code start()}, so no OpMode can forget
 *       it.
 * </ul>
 *
 * <p>What does belong here, once the 2027 game exists. The 2026 robot did all of these when teleop
 * started:
 *
 * <ul>
 *   <li>{@link #start()}: start game timing (2026's hub-shift timer), schedule a mechanism's
 *       teleop-start command (2026 deployed the intake), and switch the dashboard to its teleop
 *       tab.
 *   <li>{@link #periodic()}: publish driver-facing dashboard values such as shift time left and
 *       ready-to-score indicators. Anything a log needs goes through {@code Logger.recordOutput},
 *       not only the dashboard.
 * </ul>
 *
 * <p>Commands scheduled here follow the normal rules in {@code .claude/rules/03-commands.md}:
 * factories from an {@code XxxCommands} class, setpoints from {@code Constants.Setpoints}.
 */
public class TeleopOpMode implements OpMode {}
