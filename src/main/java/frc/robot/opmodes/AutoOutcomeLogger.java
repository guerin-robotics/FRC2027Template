package frc.robot.opmodes;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.SchedulerEvent;
import org.wpilib.system.Timer;

/**
 * Logs how long each auto ran and how it ended: {@code Auto/DurationSeconds}, {@code Auto/Outcome},
 * {@code Auto/Overran} and {@code Auto/Name}.
 *
 * <p>This matters: the 2026 routines overran the auto period and the last path was truncated in
 * every match; nobody measured it until the season was over.
 *
 * <p>{@code Robot} creates one and registers {@link #onSchedulerEvent} as a scheduler listener for
 * the life of the program. The V3 {@code Scheduler} can add listeners but not remove them, so the
 * listener is permanent and each {@link AutoOpMode} tells it when an auto begins and which command
 * to watch.
 */
public final class AutoOutcomeLogger {
  private final Timer timer = new Timer();
  private Command tracked;
  private String name;
  private boolean logged = true;

  /**
   * Starts the clock for the auto called {@code name}. Call before its routine is built: loading
   * paths spends auto time too.
   */
  public void begin(String name) {
    this.name = name;
    this.tracked = null;
    this.logged = false;
    timer.restart();
  }

  /** The command whose end is the auto's outcome. Call before scheduling it. */
  public void watch(Command command) {
    this.tracked = command;
  }

  /** The scheduler refused the auto. */
  public void rejected() {
    log("Rejected", false);
  }

  /** Scheduler listener: logs the tracked command's completion, failure or interruption. */
  public void onSchedulerEvent(SchedulerEvent event) {
    if (logged || tracked == null) {
      return;
    }
    switch (event) {
      case SchedulerEvent.Completed e when e.command() == tracked -> log("Completed", false);
      case SchedulerEvent.CompletedWithError e when e.command() == tracked -> log("Failed", false);
      case SchedulerEvent.Interrupted e when e.command() == tracked -> log("Interrupted", false);
      case SchedulerEvent.Canceled e when e.command() == tracked -> log("Canceled", false);
      default -> {}
    }
  }

  /**
   * The OpMode ended. If the auto had not finished by now it ran out of time. Call before the
   * OpMode cancels the command, so the cancel is not logged as the outcome.
   */
  public void opModeEnded() {
    if (!logged) {
      // WPILib does not provide an end reason. Report that the OpMode ended with work pending.
      log("OpModeEndedWhileRunning", true);
    }
    tracked = null;
  }

  private void log(String outcome, boolean overran) {
    logged = true;
    double seconds = timer.get();
    Logger.recordOutput("Auto/DurationSeconds", seconds);
    Logger.recordOutput("Auto/Overran", overran);
    Logger.recordOutput("Auto/Outcome", outcome);
    Logger.recordOutput("Auto/Name", name);
    System.out.println("Auto " + outcome + " after " + String.format("%.2f", seconds) + " s");
  }
}
