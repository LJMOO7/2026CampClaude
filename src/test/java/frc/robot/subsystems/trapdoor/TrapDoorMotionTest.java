package frc.robot.subsystems.trapdoor;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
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

  @Test
  void aStillDoorIsSentAReminderInsteadOfTheSameTargetEveryLoop() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    int[] sends = {0};
    double[] measured = {0};
    OpenTrapDoor door = new OpenTrapDoor(new TrapDoorIO() {
      public void updateInputs(TrapDoorIOInputs inputs) { inputs.position = measured[0]; }
      public void setPosition(double position) { sends[0]++; }
    });
    try {
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      DriverStation.refreshData();
      for (int i = 0; i < 50; i++) { // 1 s
        SimHooks.stepTiming(0.02);
        door.periodic();
      }
      assertTrue(sends[0] >= 8 && sends[0] <= 13, "about 10 a second, was " + sends[0]);
      int before = sends[0];
      for (int i = 0; i < 4; i++) { // moved by hand while disabled: the target follows at once
        measured[0] -= 0.01;
        door.periodic();
      }
      assertEquals(before + 4, sends[0]);
    } finally {
      SimHooks.resumeTiming();
      edu.wpi.first.wpilibj2.command.CommandScheduler.getInstance().unregisterSubsystem(door);
    }
  }
}
