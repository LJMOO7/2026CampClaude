package frc.robot.subsystems.questnav;

/**
 * Corrects the headset's idea of the robot's clock. The headset measures the robot's clock once, when
 * it connects, so if that one message is slow, every time it sends or checks is off (by seconds on a
 * busy network) until it connects again. A frame can't arrive before it was sent, so the frame that
 * got here fastest shows how far off the headset is.
 */
final class QuestClock {
  private static final double WINDOW_SECONDS = 1; // looks back one to two of these
  private static final double NEW_CONNECTION_SECONDS = 0.2; // the app's clock jitters by up to 0.1 s
  private static final double SETTLE_SECONDS = 0.2;
  private static final double GONE_SECONDS = 0.5; // no frames for this long: settle again

  private double connection = 0; // send time minus the headset app's own clock
  private double firstArrival = Double.NaN;
  private double lastArrival = Double.NEGATIVE_INFINITY;
  private double windowStart = 0;
  private double fastest = Double.POSITIVE_INFINITY;
  private double fastestBefore = Double.POSITIVE_INFINITY;

  /**
   * @param arrival when the robot got the frame (robot clock, seconds)
   * @param sent when the headset says it sent it (what it thinks the robot clock is)
   * @param app the headset app's own clock: it doesn't jump when the headset connects again
   */
  void frame(double arrival, double sent, double app) {
    boolean wasGone = arrival - lastArrival > GONE_SECONDS;
    if (wasGone) {
      firstArrival = arrival;
    }
    lastArrival = arrival;
    if (wasGone || Math.abs(sent - app - connection) > NEW_CONNECTION_SECONDS) {
      windowStart = arrival;
      fastest = fastestBefore = Double.POSITIVE_INFINITY;
    } else if (arrival - windowStart > WINDOW_SECONDS) {
      fastestBefore = fastest;
      fastest = Double.POSITIVE_INFINITY;
      windowStart = arrival;
    }
    connection = sent - app;
    fastest = Math.min(fastest, arrival - sent);
  }

  /** Seconds to add to the headset's times to get the robot's. */
  double correction() {
    double least = Math.min(fastest, fastestBefore);
    return Double.isFinite(least) ? least : 0;
  }

  /** Enough frames have arrived to trust {@link #correction}. */
  boolean settled(double now) {
    return now - firstArrival >= SETTLE_SECONDS;
  }
}
