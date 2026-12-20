package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.pathing.AutoStart;
import java.util.List;
import org.junit.jupiter.api.Test;

/** The robot remembers the last auto pick, so a sim that starts enabled still runs it. */
class AutoChoiceMemoryTest {
  @Test
  void rememberedAutoIsUsedOnlyWhenItStillExists() {
    List<String> names = List.of("A", "B");
    assertEquals("B", AutoStart.rememberedAuto("B", names, "None", "A"));
    assertEquals("None", AutoStart.rememberedAuto("None", names, "None", "A"));
    assertEquals("A", AutoStart.rememberedAuto("Deleted Auto", names, "None", "A"));
    assertEquals("A", AutoStart.rememberedAuto(null, names, "None", "A"));
  }

  @Test
  void aRestartStartsWithTheLastPickBeforeTheDashboardSendsAnything() throws Exception {
    assertTrue(HAL.initialize(500, 0));
    SmartDashboard.putString("Auto/Last Selected", "Start Line y5.90"); // as loaded from networktables.json
    var container = new RobotContainer();
    var selected = RobotContainer.class.getDeclaredMethod("selectedAuto");
    selected.setAccessible(true);
    var nt = NetworkTableInstance.getDefault();
    assertEquals("Start Line y5.90", nt.getEntry("/SmartDashboard/Auto Chooser/default").getString(""));
    assertEquals("Start Line y5.90", selected.invoke(container), "nothing sent by the dashboard yet");

    // A new pick is remembered for the next restart.
    nt.getEntry("/SmartDashboard/Auto Chooser/selected").setString("Start Line y2.20");
    SmartDashboard.updateValues();
    assertEquals("Start Line y2.20", selected.invoke(container));
    assertEquals("Start Line y2.20", SmartDashboard.getString("Auto/Last Selected", ""));
  }
}
