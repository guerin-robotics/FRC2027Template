package frc.lib.util;

import java.util.LinkedHashMap;
import java.util.Map;
import org.wpilib.tunable.TunableBase;
import org.wpilib.tunable.Tunables;

/** Publishes tuning inputs once AdvantageKit has installed its replay-aware backend. */
public final class LoggedTunables {
  private static final Map<TunableBase, String> pending = new LinkedHashMap<>();
  private static boolean ready;

  private LoggedTunables() {}

  static synchronized <T extends TunableBase> T publish(String path, T tunable) {
    if (ready) {
      Tunables.publish(path, tunable);
    } else {
      // A wrapper may be initialized in a static field before the robot exists.
      pending.put(tunable, path);
    }
    return tunable;
  }

  public static synchronized void publishPending() {
    ready = true;
    pending.forEach((tunable, path) -> Tunables.publish(path, tunable));
    pending.clear();
  }
}
