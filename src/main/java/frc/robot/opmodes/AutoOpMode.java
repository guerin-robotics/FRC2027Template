package frc.robot.opmodes;

import frc.robot.RobotContainer;
import java.util.List;
import java.util.function.Supplier;
import org.wpilib.command3.Command;

/**
 * An Autonomous OpMode: one BLine routine on one side. Latches the Left/Right side, draws the auto
 * preview while selected, and reports the auto's duration and outcome to {@link AutoOutcomeLogger}.
 */
public class AutoOpMode extends CommandOpMode {
  private final RobotContainer container;
  private final AutoOutcomeLogger outcomes;
  private final Supplier<Command> routine;
  private final boolean mirror;

  public AutoOpMode(
      RobotContainer container,
      AutoOutcomeLogger outcomes,
      String name,
      Supplier<Command> routine,
      boolean mirror) {
    super(name, routine);
    this.container = container;
    this.outcomes = outcomes;
    this.routine = routine;
    this.mirror = mirror;
  }

  /** While this OpMode is selected and the robot is disabled: draw the auto as it will run. */
  @Override
  public void disabledPeriodic() {
    container.updateAutoPreview(container.pathsOf(routine), mirror);
  }

  @Override
  public void start() {
    // Latch the side before the routine is built; the builder reads it at each path's start.
    container.latchMirror(mirror);
    outcomes.begin(name + (mirror ? " (Right)" : " (Left)"));
    super.start();
  }

  @Override
  protected void beforeSchedule(Command command) {
    outcomes.watch(command);
  }

  @Override
  public void periodic() {
    container.showAutoRobot();
  }

  @Override
  protected void onScheduleRejected() {
    outcomes.rejected();
  }

  @Override
  public void end() {
    outcomes.opModeEnded();
    super.end();
  }

  @Override
  public void close() {
    // Also called when the selection changes before this auto has been enabled.
    container.updateAutoPreview(List.of(), false);
  }
}
