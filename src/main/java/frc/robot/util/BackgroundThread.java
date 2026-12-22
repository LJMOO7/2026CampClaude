package frc.robot.util;

import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Threads;

/**
 * Makes threads for slow work such as planning a route. On the roboRIO a thread starts with the
 * priority of the one that made it, and the robot loop runs ahead of everything else (see
 * Robot.raiseLoopPriority), so a thread it makes has to step back down or it would hold up the CAN bus
 * and the dashboard. Java's own Thread.setPriority does nothing there.
 */
public final class BackgroundThread {
  private BackgroundThread() {}

  public static Thread create(Runnable work, String name) {
    var thread = new Thread(() -> {
      if (RobotBase.isReal()) {
        Threads.setCurrentThreadPriority(false, 0);
      }
      work.run();
    }, name);
    thread.setDaemon(true);
    return thread;
  }
}
