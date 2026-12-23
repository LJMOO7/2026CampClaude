package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.IterativeRobotBase;
import edu.wpi.first.wpilibj.Watchdog;
import org.junit.jupiter.api.Test;

class LoopWarningTest {
  /** The timer is private in WPILib, so this fails if an update renames it. */
  @Test
  void theLoopWarningCanBeChanged() throws Exception {
    HAL.initialize(500, 0);
    try (var robot = new IterativeRobotBase(0.02) {
      @Override
      public void startCompetition() {}

      @Override
      public void endCompetition() {}
    }) {
      var field = IterativeRobotBase.class.getDeclaredField("m_watchdog");
      field.setAccessible(true);
      var watchdog = (Watchdog) field.get(robot);
      assertEquals(0.02, watchdog.getTimeout(), 1e-9);
      Robot.setLoopWarning(robot, Robot.LOOP_WARNING_SECONDS);
      assertEquals(0.04, watchdog.getTimeout(), 1e-9);
    }
  }
}
