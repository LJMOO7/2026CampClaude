package frc.robot.subsystems.trapdoor;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import frc.robot.Constants;
import org.junit.jupiter.api.Test;

class TrapDoorMotionTest {
  private static class FollowingMotor implements TrapDoorIO {
    double position;

    public void updateInputs(TrapDoorIOInputs inputs) { inputs.position = position; }
    public void setPosition(double position) { this.position = position; }
  }

  @Test
  void actualMotorReferencesRespectLimitsThroughOpeningReversalAndClosing() {
    assertTrue(HAL.initialize(500, 0));
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    DriverStation.refreshData();
    FollowingMotor motor = new FollowingMotor();
    OpenTrapDoor door = new OpenTrapDoor(motor);
    double previousPosition = 0;
    double previousVelocity = 0;
    door.reachSetpoint(Constants.TrapDoor.kOpenPosition);
    for (int tick = 0; tick < 180; tick++) {
      if (tick == 4 || tick == 120) door.reachSetpoint(Constants.TrapDoor.kClosedPosition);
      if (tick == 45) door.reachSetpoint(Constants.TrapDoor.kOpenPosition);
      door.periodic();
      double velocity = (motor.position - previousPosition) / 0.02;
      assertTrue(Math.abs(velocity) <= Constants.TrapDoor.kArmMaxSpeed + 1e-9);
      assertTrue(Math.abs(velocity - previousVelocity) / 0.02
          <= Constants.TrapDoor.kArmMaxAcceleration + 1e-8,
          "motor reference acceleration at tick " + tick);
      if (tick == 119) assertEquals(Constants.TrapDoor.kOpenPosition, motor.position, 1e-9);
      previousVelocity = velocity;
      previousPosition = motor.position;
    }
    assertEquals(Constants.TrapDoor.kClosedPosition, motor.position, 1e-9);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    DriverStation.refreshData();
    edu.wpi.first.wpilibj2.command.CommandScheduler.getInstance().unregisterSubsystem(door);
  }
}
