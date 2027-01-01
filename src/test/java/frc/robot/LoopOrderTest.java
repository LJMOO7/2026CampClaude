package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import frc.robot.util.LoopTiming;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * Every part of the robot loop runs once per loop and in this order, in every mode. Each part reports to
 * LoopTiming when it is done, the subsystems at the end of their periodic(), so this listens there.
 */
class LoopOrderTest {
  private static final List<String> LOOP = List.of("Driver Station", "Swerve", "Trapdoor", "LEDs", "QuestNav",
      "Buttons", "Field pather", "Buttons", "Driver status", "Commands", "Alerts", "Dashboard");

  @Test
  void everythingRunsOncePerLoopInOrder() throws Exception {
    RobotHarness.start();
    var seen = listen();
    for (var mode : RobotHarness.Mode.values()) {
      RobotHarness.mode(mode);
      for (int loop = 0; loop < 5; loop++) {
        seen.clear();
        RobotHarness.step(1);
        assertEquals(LOOP, seen, mode + " loop " + loop);
      }
    }
  }

  /** The names of the parts as they report. LoopTiming looks each one up once. */
  private static List<String> listen() throws ReflectiveOperationException {
    var seen = new ArrayList<String>();
    var robot = LoopTiming.class.getDeclaredField("robot");
    var parts = LoopTiming.class.getDeclaredField("parts");
    robot.setAccessible(true);
    parts.setAccessible(true);
    var recording = new LinkedHashMap<Object, Object>((java.util.Map<?, ?>) parts.get(robot.get(null))) {
      @Override
      public Object get(Object name) {
        seen.add((String) name);
        return super.get(name);
      }
    };
    parts.set(robot.get(null), recording);
    return seen;
  }
}
