package frc.robot.util;

import java.lang.management.GarbageCollectorMXBean;
import java.lang.management.ManagementFactory;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.function.LongSupplier;
import org.littletonrobotics.junction.Logger;

/**
 * Shows which part of the robot loop takes the time. Each {@link #mark} gives the time since the one
 * before it to a named part. Once a second it publishes every part's average and longest time under
 * LoopTiming, and for loops over 20 ms it keeps, on the dashboard:
 *
 * <ul>
 * <li>Loop/Last Overrun: the time of every part in the latest one.
 * <li>Loop/Overrun Causes: how many overruns each part was the biggest piece of. "Memory cleanup" means
 * the loop would have been on time without Java's pause.
 * </ul>
 *
 * AdvantageKit's own logging runs outside this; see LoggedRobot/LogPeriodicMS. Robot loop thread only.
 */
public final class LoopTiming {
  private static final LoopTiming robot = new LoopTiming(System::nanoTime, LoopTiming::cleanupMillis);
  private static final long OVERRUN_NS = 20_000_000;
  private static final long PUBLISH_NS = 1_000_000_000;
  static final String CLEANUP = "Memory cleanup";

  private static final class Part {
    final String averageKey;
    final String longestKey;
    long loopNs;
    long totalNs;
    long longestNs;

    Part(String name) {
      averageKey = "LoopTiming/" + name + "/AverageMs";
      longestKey = "LoopTiming/" + name + "/LongestMs";
    }
  }

  private final LongSupplier nanos;
  private final LongSupplier cleanupMillis;
  private final Map<String, Part> parts = new LinkedHashMap<>();
  private final Map<String, Integer> causes = new LinkedHashMap<>();
  private boolean running;
  private long startNs;
  private long lastNs;
  private long cleanupAtStart;
  private long publishedNs;
  private int loops;
  private String lastOverrun = "";

  LoopTiming(LongSupplier nanos, LongSupplier cleanupMillis) {
    this.nanos = nanos;
    this.cleanupMillis = cleanupMillis;
  }

  /** The robot loop is starting. */
  public static void start() {
    robot.startLoop();
  }

  /** Gives the time since the last mark to {@code part}. Does nothing outside the robot loop. */
  public static void mark(String part) {
    robot.markPart(part);
  }

  /** The robot loop is done; what is left goes to {@code part}. */
  public static void end(String part) {
    robot.endLoop(part);
  }

  void startLoop() {
    cleanupAtStart = cleanupMillis.getAsLong();
    startNs = lastNs = nanos.getAsLong();
    running = true;
  }

  void markPart(String name) {
    if (!running) return;
    long now = nanos.getAsLong();
    Part part = parts.get(name);
    if (part == null) {
      part = new Part(name);
      parts.put(name, part);
    }
    part.loopNs += now - lastNs;
    lastNs = now;
  }

  void endLoop(String name) {
    if (!running) return;
    markPart(name);
    running = false;
    long elapsed = lastNs - startNs;
    if (elapsed >= OVERRUN_NS) recordOverrun(elapsed);
    loops++;
    for (Part part : parts.values()) {
      part.totalNs += part.loopNs;
      part.longestNs = Math.max(part.longestNs, part.loopNs);
      part.loopNs = 0;
    }
    if (lastNs - publishedNs >= PUBLISH_NS) publish();
  }

  private void recordOverrun(long elapsed) {
    long cleanupMs = cleanupMillis.getAsLong() - cleanupAtStart;
    var text = new StringBuilder(String.format("%.1f ms:", elapsed / 1e6));
    String cause = "";
    long biggest = -1;
    for (var entry : parts.entrySet()) {
      long ns = entry.getValue().loopNs;
      text.append(String.format(" %s %.1f,", entry.getKey(), ns / 1e6));
      if (ns > biggest) {
        biggest = ns;
        cause = entry.getKey();
      }
    }
    text.append(" (").append(CLEANUP).append(' ').append(cleanupMs).append(" of it)");
    if (cleanupMs > 0 && elapsed - cleanupMs * 1_000_000 < OVERRUN_NS) cause = CLEANUP;
    causes.merge(cause, 1, Integer::sum);
    lastOverrun = text.toString();
  }

  private void publish() {
    publishedNs = lastNs;
    for (Part part : parts.values()) {
      Logger.recordOutput(part.averageKey, part.totalNs / 1e6 / loops);
      Logger.recordOutput(part.longestKey, part.longestNs / 1e6);
      part.totalNs = 0;
      part.longestNs = 0;
    }
    loops = 0;
    Dashboard.putString("Loop/Last Overrun", lastOverrun);
    Dashboard.putString("Loop/Overrun Causes", causes());
  }

  /** Such as "Swerve 12, Memory cleanup 5", most first. */
  String causes() {
    var text = new StringBuilder();
    causes.entrySet().stream().sorted(Map.Entry.<String, Integer>comparingByValue().reversed())
        .forEach(e -> text.append(text.isEmpty() ? "" : ", ").append(e.getKey()).append(' ').append(e.getValue()));
    return text.toString();
  }

  String lastOverrun() {
    return lastOverrun;
  }

  private static List<GarbageCollectorMXBean> collectors;

  private static long cleanupMillis() {
    if (collectors == null) collectors = ManagementFactory.getGarbageCollectorMXBeans();
    long total = 0;
    for (int i = 0; i < collectors.size(); i++) total += collectors.get(i).getCollectionTime();
    return total;
  }
}
