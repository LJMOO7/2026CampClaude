package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import java.util.TreeMap;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class DashboardButtonTest {
  private static final NetworkTable TABLE = NetworkTableInstance.getDefault().getTable("SmartDashboard");
  private boolean running;
  private int starts;
  private int stops;

  private DashboardButton button(boolean worksWhileDisabled) {
    return new DashboardButton("Tune", worksWhileDisabled, () -> running, () -> {
      running = true;
      starts++;
    }, () -> {
      running = false;
      stops++;
    });
  }

  private static void enable(boolean on) {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(on);
    DriverStationSim.notifyNewData();
    DriverStation.refreshData();
  }

  /** Every topic under a key, with its type and value. */
  private static TreeMap<String, String> published(String key) {
    var table = TABLE.getSubTable(key);
    var out = new TreeMap<String, String>();
    for (String topic : table.getKeys()) {
      out.put(topic, table.getTopic(topic).getTypeString() + " " + table.getValue(topic).getValue());
    }
    return out;
  }

  @BeforeEach
  void setUp() {
    assertTrue(HAL.initialize(500, 0));
    enable(true);
  }

  @Test
  void looksLikeACommandButtonToTheDashboard() {
    for (boolean disabled : new boolean[] {true, false}) {
      Command command = new Command() {
        @Override
        public boolean runsWhenDisabled() {
          return disabled;
        }
      };
      command.setName("Tune");
      SmartDashboard.putData("Real" + disabled, command);
      SmartDashboard.putData("Ours" + disabled, button(disabled));
      SmartDashboard.updateValues();
      var real = published("Real" + disabled);
      assertEquals("boolean false", real.get("running"), real.toString());
      assertEquals(real, published("Ours" + disabled));
    }
  }

  @Test
  void aPressStartsItAndAnotherStopsIt() {
    SmartDashboard.putData("Press", button(false));
    SmartDashboard.updateValues();
    var entry = TABLE.getSubTable("Press").getEntry("running");
    entry.setBoolean(true);
    SmartDashboard.updateValues();
    assertEquals(1, starts);
    assertTrue(entry.getBoolean(false));
    entry.setBoolean(false);
    SmartDashboard.updateValues();
    assertEquals(1, stops);

    entry.setBoolean(true);
    SmartDashboard.updateValues();
    running = false; // it finished by itself
    SmartDashboard.updateValues();
    assertEquals(false, entry.getBoolean(true), "the button pops back out");
    assertEquals(1, stops);
  }

  @Test
  void aPressWhileDisabledOnlyCountsIfAllowed() {
    enable(false);
    button(false).press(true);
    assertEquals(0, starts);
    button(true).press(true);
    assertEquals(1, starts);
  }
}
