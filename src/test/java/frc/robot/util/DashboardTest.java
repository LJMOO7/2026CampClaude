package frc.robot.util;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import org.junit.jupiter.api.Test;

class DashboardTest {
  @Test
  void sendsChangesAndSkipsRepeats() {
    assertTrue(HAL.initialize(500, 0));
    Dashboard.putNumber("T/N", 1);
    Dashboard.putBoolean("T/B", false);
    Dashboard.putString("T/S", "a");
    assertEquals(1, SmartDashboard.getNumber("T/N", 0));
    assertFalse(SmartDashboard.getBoolean("T/B", true));
    assertEquals("a", SmartDashboard.getString("T/S", ""));

    SmartDashboard.putNumber("T/N", 99); // shows whether the repeat below is sent
    Dashboard.putNumber("T/N", 1);
    assertEquals(99, SmartDashboard.getNumber("T/N", 0));

    Dashboard.putNumber("T/N", 2);
    Dashboard.putBoolean("T/B", true);
    Dashboard.putString("T/S", "b");
    assertEquals(2, SmartDashboard.getNumber("T/N", 0));
    assertTrue(SmartDashboard.getBoolean("T/B", false));
    assertEquals("b", SmartDashboard.getString("T/S", ""));
    Dashboard.putNumber("T/N", Double.NaN);
    assertTrue(Double.isNaN(SmartDashboard.getNumber("T/N", 0)));
  }
}
