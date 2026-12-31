package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import com.sun.management.ThreadMXBean;
import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import java.lang.management.ManagementFactory;
import java.util.Arrays;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfEnvironmentVariable;

/**
 * Times the whole robot's scheduler loop in the simulator, and the memory each loop leaves to clean up. The
 * simulated drivetrain is part of it, so only differences between two versions of the code mean anything.
 *
 * <p>Run with {@code BENCHMARK=1 ./gradlew test --tests '*RobotLoopBenchmark'}; skipped otherwise.
 */
@EnabledIfEnvironmentVariable(named = "BENCHMARK", matches = "1")
class RobotLoopBenchmark {
  private static final int LOOPS = 1500;
  private static final int WARM_UP = 1500;
  private final ThreadMXBean threads = (ThreadMXBean) ManagementFactory.getThreadMXBean();

  private double[] run(int loops, long[] allocated) {
    long thread = Thread.currentThread().getId();
    double[] us = new double[loops];
    for (int i = 0; i < loops; i++) {
      SimHooks.stepTiming(0.02);
      DriverStationSim.notifyNewData();
      DriverStation.refreshData();
      long bytes = threads.getThreadAllocatedBytes(thread);
      long start = System.nanoTime();
      CommandScheduler.getInstance().run();
      us[i] = (System.nanoTime() - start) / 1e3;
      allocated[0] += threads.getThreadAllocatedBytes(thread) - bytes;
    }
    return us;
  }

  private void report(String name) {
    run(WARM_UP, new long[1]);
    for (int pass = 0; pass < 3; pass++) {
      long[] allocated = new long[1];
      double[] us = run(LOOPS, allocated);
      Arrays.sort(us);
      System.out.printf("BENCH loop %s: median %.0f us, mean %.0f, p95 %.0f; %.1f kB allocated a loop%n",
          name, us[LOOPS / 2], Arrays.stream(us).average().orElse(0), us[(int) (LOOPS * 0.95)],
          allocated[0] / 1e3 / LOOPS);
    }
  }

  @Test
  void loops() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    SimHooks.restartTiming();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    var robot = new RobotContainer();
    var pad = new XboxControllerSim(0);
    report("disabled");
    DriverStationSim.setEnabled(true);
    robot.drivebase().resetOdometry(new Pose2d(8, 4, Rotation2d.kZero));
    report("teleop, sticks centred");
    pad.setRightX(0.4); // turning on the spot, so it can go on for as long as it likes
    report("teleop, turning");
    pad.setRightX(0);
  }
}
