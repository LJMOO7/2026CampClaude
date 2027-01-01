package frc.robot;

import com.sun.management.ThreadMXBean;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import java.lang.management.ManagementFactory;
import java.util.Arrays;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfEnvironmentVariable;

/**
 * Times the whole robot's loop in the simulator, and the memory each loop leaves to clean up. The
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
      long bytes = threads.getThreadAllocatedBytes(thread);
      RobotHarness.step(1);
      us[i] = RobotHarness.lastLoopNanos / 1e3;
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
    RobotHarness.start();
    report("disabled");
    RobotHarness.mode(RobotHarness.Mode.TELEOP);
    RobotHarness.drive().resetOdometry(new Pose2d(8, 4, Rotation2d.kZero));
    report("teleop, sticks centred");
    RobotHarness.driver.setRightX(0.4); // turning on the spot, so it can go on for as long as it likes
    report("teleop, turning");
    RobotHarness.driver.setRightX(0);
  }
}
