package frc.lib.util;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.TestLogging;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;

class LoggedTunablesTest {
  private static final LoggedTunableNumber NUMBER = new LoggedTunableNumber("PortTest/Number", 3);
  private static final LoggedTunableBoolean FLAG = new LoggedTunableBoolean("PortTest/Flag", false);

  @Test
  void acceptsDashboardEditsOnlyInEnabledUtility() {
    assertTrue(HAL.initialize());
    TestLogging.start();
    LoggedTunables.publishPending();
    var duplicate = new LoggedTunableNumber("PortTest/Number", 7);
    var nt = NetworkTableInstance.getDefault();
    RobotState.observeUserProgramStarting();
    try (var number = nt.getDoubleTopic("/Tunables/Tuning/PortTest/Number").publish();
        var flag = nt.getBooleanTopic("/Tunables/Tuning/PortTest/Flag").publish()) {
      number.set(11);
      flag.set(true);
      setMode(RobotMode.UTILITY, true);
      Logger.AdvancedHooks.invokePeriodicBeforeUser();
      assertTrue(RobotState.isUtilityEnabled());
      assertEquals(11, NUMBER.get());
      assertEquals(11, duplicate.get());
      assertTrue(FLAG.get());

      setMode(RobotMode.UTILITY, false);
      assertEquals(3, NUMBER.get());
      assertEquals(7, duplicate.get());
      assertFalse(FLAG.get());

      setMode(RobotMode.TELEOPERATED, true);
      assertEquals(3, NUMBER.get());
      assertFalse(FLAG.get());
    } finally {
      setMode(RobotMode.UNKNOWN, false);
      RobotState.clearUserProgramStarted();
    }
  }

  private static void setMode(RobotMode mode, boolean enabled) {
    DriverStationSim.setOpMode(mode == RobotMode.UNKNOWN ? 0 : OpModeOption.makeId(mode, 42));
    DriverStationSim.setDsAttached(mode != RobotMode.UNKNOWN);
    DriverStationSim.setRobotMode(mode);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
  }
}
