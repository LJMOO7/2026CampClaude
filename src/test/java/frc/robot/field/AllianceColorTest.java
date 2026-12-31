package frc.robot.field;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import org.junit.jupiter.api.Test;

class AllianceColorTest {
  private static void check(AllianceStationID station, boolean red) {
    DriverStationSim.setAllianceStationId(station);
    DriverStationSim.notifyNewData();
    DriverStation.refreshData();
    assertEquals(red, AllianceColor.isRed(), station.toString());
  }

  @Test
  void onlyARedStationIsRedAndUnknownCountsAsBlue() {
    assertTrue(HAL.initialize(500, 0));
    check(AllianceStationID.Unknown, false);
    check(AllianceStationID.Red2, true);
    check(AllianceStationID.Blue3, false);
    check(AllianceStationID.Red1, true);
    check(AllianceStationID.Unknown, false);
  }
}
