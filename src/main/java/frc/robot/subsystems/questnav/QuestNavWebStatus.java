package frc.robot.subsystems.questnav;

import edu.wpi.first.math.geometry.Translation2d;
import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.charset.StandardCharsets;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Tells whether the headset is seeing an AprilTag right now. The headset's NetworkTables data
 * doesn't say, but its web page log (GET /api/logs) gets a "usable tag(s) detected" line for
 * every frame that has a tag in it. Polled on a background thread, never from the robot loop.
 */
public class QuestNavWebStatus {
  /** Where the tag puts the headset when there is no tag: NaN, so it is never close to anything. */
  static final Translation2d NO_POSITION = new Translation2d(Double.NaN, Double.NaN);

  /**
   * Newest tag-detection log time (headset clock, ms; 0 = none), and its estimate: the distance to
   * the tag (m) and where on the field the tag puts the headset.
   */
  public record Reading(long newestTagMillis, double distanceMeters, Translation2d position) {}

  // A line this much older than the headset's own clock (ms) was already there before we looked. The
  // clock comes from the page's Date header, which is in whole seconds.
  private static final long OLD_LINE_MILLIS = 2000;
  // The headset logs up to 5 tags (2 lines each) at a time, about every 0.35 s.
  private static final int LINES = 12;

  private static final Pattern DETECTED = Pattern.compile("(\\d+) usable tag");
  private static final Pattern DISTANCE = Pattern.compile("dist=([0-9.]+)m");
  private static final Pattern POSITION = Pattern.compile("Pos\\((-?[0-9.]+), (-?[0-9.]+),");
  // One log entry: {"Message":"...","StackTrace":"...","Type":"...","Timestamp":123}. Plain regex
  // (not a JSON library or java.net.http) keeps this light enough for the roboRIO's small memory.
  private static final Pattern ENTRY = Pattern.compile(
      "\"Message\":\"((?:[^\"\\\\]|\\\\.)*)\",\"StackTrace\":\"(?:[^\"\\\\]|\\\\.)*\",\"Type\":\"[^\"]*\",\"Timestamp\":(\\d+)");
  private static final int MAX_BYTES = 64 * 1024;

  private final String url;
  private final double staleSeconds;
  private volatile boolean seeing = false;
  private volatile boolean polled = false;
  private volatile double distanceMeters = 0;
  private volatile Translation2d position = NO_POSITION;
  private volatile int readings = 0;
  private long lastSeenMillis = 0;
  private long lastChangeNanos = 0;

  public QuestNavWebStatus(String webUrl, double staleSeconds) {
    this.url = webUrl + "/api/logs?count=" + LINES;
    this.staleSeconds = staleSeconds;
  }

  /** Starts polling every {@code periodMillis}. Errors (headset off, no network) just mean "not seeing". */
  public void start(long periodMillis) {
    Thread thread = new Thread(() -> {
      while (true) {
        try {
          fetch();
        } catch (Exception e) {
          update(null, System.nanoTime());
        }
        try {
          Thread.sleep(periodMillis);
        } catch (InterruptedException e) {
          return;
        }
      }
    }, "QuestNavWebStatus");
    thread.setDaemon(true);
    thread.start();
  }

  private void fetch() throws Exception {
    HttpURLConnection connection = (HttpURLConnection) new URL(url).openConnection();
    connection.setConnectTimeout(700);
    connection.setReadTimeout(900);
    try (InputStream in = connection.getInputStream()) {
      ByteArrayOutputStream out = new ByteArrayOutputStream();
      byte[] buffer = new byte[4096];
      int n;
      while ((n = in.read(buffer)) > 0 && out.size() < MAX_BYTES) {
        out.write(buffer, 0, n);
      }
      // Left open: asking again on the same connection is much less work.
      update(parse(out.toString(StandardCharsets.UTF_8)), System.nanoTime(), connection.getDate());
    }
  }

  public void update(Reading reading, long nowNanos) {
    update(reading, nowNanos, 0);
  }

  /**
   * Seeing a tag = the newest detection in the log changed in the last staleSeconds.
   *
   * @param reading null if the headset didn't answer: what was read before still stands
   * @param headsetMillis the headset's clock, 0 if unknown
   */
  synchronized void update(Reading reading, long nowNanos, long headsetMillis) {
    if (reading != null && reading.newestTagMillis() > 0 && reading.newestTagMillis() != lastSeenMillis) {
      lastSeenMillis = reading.newestTagMillis();
      if (headsetMillis == 0 || headsetMillis - lastSeenMillis < OLD_LINE_MILLIS) {
        lastChangeNanos = nowNanos;
        distanceMeters = reading.distanceMeters();
        position = reading.position();
        readings++; // after the position, so whoever sees the new count also gets the new position
      }
    }
    seeing = lastChangeNanos != 0 && (nowNanos - lastChangeNanos) / 1e9 <= staleSeconds;
    if (!seeing) {
      distanceMeters = 0;
    }
    polled = true;
  }

  /** True once the log has been read, or found unreachable, at least once. */
  public boolean hasPolled() {
    return polled;
  }

  public boolean seeingTag() {
    return seeing;
  }

  /** Distance (m) to the tag from the newest pose estimate, 0 when no tag is seen. */
  public double tagDistanceMeters() {
    return distanceMeters;
  }

  /** How many times a tag has been read. Goes up with each new one. */
  int tagReadings() {
    return readings;
  }

  /** Where the newest tag reading put the headset on the field, NO_POSITION before the first. */
  Translation2d tagPosition() {
    return position;
  }

  public static Reading parseForTest(String body) {
    return parse(body);
  }

  static Reading parse(String body) {
    long newest = 0;
    double distance = 0;
    Translation2d position = NO_POSITION;
    Matcher entries = ENTRY.matcher(body);
    while (entries.find()) {
      String message = entries.group(1);
      long time = Long.parseLong(entries.group(2));
      Matcher m = DETECTED.matcher(message);
      if (m.find() && Integer.parseInt(m.group(1)) > 0 && time >= newest) {
        newest = time;
      }
      Matcher d = DISTANCE.matcher(message);
      if (d.find() && time >= newest - 50) {
        distance = Double.parseDouble(d.group(1));
        Matcher p = POSITION.matcher(message);
        position = p.find()
            ? new Translation2d(Double.parseDouble(p.group(1)), Double.parseDouble(p.group(2))) : NO_POSITION;
      }
    }
    return new Reading(newest, distance, position);
  }
}
