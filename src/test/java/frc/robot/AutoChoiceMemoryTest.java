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
    SmartDashboard.putString("Auto/Last Selected", "High Trench Double Swipe"); // as loaded from networktables.json
    var container = new RobotContainer();
    var nt = NetworkTableInstance.getDefault();
    assertEquals("High Trench Double Swipe", nt.getEntry("/SmartDashboard/Auto Chooser/default").getString(""));
    assertEquals("High Trench Double Swipe", container.coordinator.autos.selectedAuto(), "nothing sent by the dashboard yet");

    // A new pick is remembered for the next restart.
    nt.getEntry("/SmartDashboard/Auto Chooser/selected").setString("Low Trench Double Swipe");
    SmartDashboard.updateValues();
    assertEquals("Low Trench Double Swipe", container.coordinator.autos.selectedAuto());
    assertEquals("Low Trench Double Swipe", SmartDashboard.getString("Auto/Last Selected", ""));

    // A dashboard can still ask for an auto that has since been deleted. That must not crash the
    // robot program: nothing runs, and the last real pick stays remembered.
    nt.getEntry("/SmartDashboard/Auto Chooser/selected").setString("Deleted Auto");
    SmartDashboard.updateValues();
    assertEquals("None", container.coordinator.autos.selectedAuto());
    assertEquals("Low Trench Double Swipe", SmartDashboard.getString("Auto/Last Selected", ""));
  }
}
