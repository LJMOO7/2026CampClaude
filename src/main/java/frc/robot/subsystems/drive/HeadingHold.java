package frc.robot.subsystems.drive;

import edu.wpi.first.math.MathUtil;

/**
 * Keeps the robot pointing the way it was while the driver translates without turning.
 *
 * <p>The heading it holds against is measured by two sensors at once: the Pigeon and the
 * QuestNav headset. Each loop, how far each one turned is blended (the Pigeon weighted
 * {@link #PIGEON_WEIGHT}, so it is trusted more) and added to a running heading. Only
 * changes are used, so it doesn't matter that the two don't agree on absolute heading
 * (mount yaw, a field reset, or a tag snap). A change one sensor reports that the other
 * doesn't back up (a tag snap, or a reset of either) is thrown out for that loop.
 */
public class HeadingHold {
  /** Share of each turn taken from the Pigeon; the headset gets the rest. */
  public static final double PIGEON_WEIGHT = 0.8;
  /** A turn bigger than this in one loop (rad) is a reset or a snap, not driving. */
  static final double MAX_STEP = Math.toRadians(20);
  /** If the headset's turn differs from the Pigeon's by more than this in one loop (rad), skip the headset. */
  static final double QUEST_DISAGREE_STEP = Math.toRadians(5);
  /** No update for this long (s): start over. */
  static final double MAX_GAP_SECONDS = 0.2;
  /** After the driver stops turning, wait this long (s) and be turning slower than SETTLE_RATE before holding. */
  static final double SETTLE_SECONDS = 0.3;
  static final double SETTLE_RATE = Math.toRadians(10);
  static final double DEADBAND = Math.toRadians(0.5);
  static final double KP = 4.0;
  static final double KD = 0.1;
  static final double MAX_TURN = 1.5; // rad/s

  private double fused = 0;
  private double lastPigeon = Double.NaN;
  private double lastQuest = Double.NaN;
  private double lastTime = Double.NaN;
  private double releasedAt = Double.NEGATIVE_INFINITY;
  private double target = Double.NaN;

  /**
   * Call every loop with both sensors' headings (radians, counterclockwise). {@code quest} is NaN
   * when the headset isn't tracking.
   */
  public void track(double pigeon, double quest, double now) {
    boolean gap = Double.isNaN(lastTime) || now - lastTime > MAX_GAP_SECONDS;
    double dP = gap || Double.isNaN(lastPigeon) ? 0 : MathUtil.angleModulus(pigeon - lastPigeon);
    double dQ = gap || Double.isNaN(lastQuest) || Double.isNaN(quest) ? Double.NaN
        : MathUtil.angleModulus(quest - lastQuest);
    if (gap) {
      target = Double.NaN;
      releasedAt = now;
    }
    if (Math.abs(dP) > MAX_STEP) {
      dP = 0; // the Pigeon was reset
      dQ = Double.NaN;
    }
    if (!Double.isNaN(dQ) && Math.abs(dQ - dP) > QUEST_DISAGREE_STEP) {
      dQ = Double.NaN; // the headset snapped to a tag (or lost track)
    }
    fused += Double.isNaN(dQ) ? dP : PIGEON_WEIGHT * dP + (1 - PIGEON_WEIGHT) * dQ;
    lastPigeon = pigeon;
    lastQuest = quest;
    lastTime = now;
  }

  /** The driver is turning, or something else is steering: forget the held heading. */
  public void release(double now) {
    target = Double.NaN;
    releasedAt = now;
  }

  /**
   * Turn rate (rad/s, counterclockwise) to add to the driver's commands this loop; 0 when not holding.
   *
   * @param translating the driver is driving the robot across the floor
   * @param turnRate the gyro's turn rate (rad/s), for damping
   */
  public double hold(boolean translating, double turnRate, double now) {
    if (Double.isNaN(target)) {
      if (now - releasedAt >= SETTLE_SECONDS && Math.abs(turnRate) < SETTLE_RATE) {
        target = fused;
      }
      return 0;
    }
    if (!translating) {
      target = fused; // standing still: nothing to correct, remember the heading it stopped at
      return 0;
    }
    double error = MathUtil.angleModulus(target - fused);
    if (Math.abs(error) < DEADBAND) {
      return 0;
    }
    error -= Math.copySign(DEADBAND, error);
    return MathUtil.clamp(KP * error - KD * turnRate, -MAX_TURN, MAX_TURN);
  }

  /** Heading change since this started (rad), blending both sensors. For the dashboard and tests. */
  public double getFused() {
    return fused;
  }

  public double getTarget() {
    return target;
  }
}
