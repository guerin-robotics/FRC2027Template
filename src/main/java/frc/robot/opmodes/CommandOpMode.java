package frc.robot.opmodes;

import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.OpMode;

/**
 * An OpMode that runs one command from enable to disable. The command is built when the OpMode is
 * enabled, so only the selected routine loads, and is canceled when the OpMode ends.
 *
 * <p>The work every enable needs (brake mode, hoot logging) is not done here: {@code
 * Robot.disabledExit()} does it before any OpMode starts.
 *
 * <p>Used directly for Utility routines; {@link AutoOpMode} extends it for BLine autos.
 */
public class CommandOpMode implements OpMode {
  protected final String name;
  private final Supplier<Command> routine;
  protected Command running;

  public CommandOpMode(String name, Supplier<Command> routine) {
    this.name = name;
    this.routine = routine;
  }

  @Override
  public void start() {
    running = routine.get();
    beforeSchedule(running);
    if (Scheduler.getDefault().schedule(running)
        instanceof Scheduler.ScheduleResult.Failure failure) {
      Logger.recordOutput("OpMode/ScheduleFailure", name + ": " + failure);
      onScheduleRejected();
    }
  }

  /** Called with the built command, just before it is scheduled. */
  protected void beforeSchedule(Command command) {}

  protected void onScheduleRejected() {}

  @Override
  public void end() {
    if (running != null) {
      Scheduler.getDefault().cancel(running);
    }
  }
}
