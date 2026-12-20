package frc.robot.subsystems.drive;

/**
 * Finds turn gains (KP, KD) by trying them, for the dashboard's Tune buttons. Each trial is
 * one turn with the gains from kp() and kd(); report() takes how it went.
 *
 * <p>Tunes the way you would by hand, starting gentle (KP = START_KP, KD = 0):
 *
 * <ol>
 *   <li>Raise KP: while turns are too slow and don't swing past, raise KP.
 *   <li>Add KD: once a turn swings past, raise KD at that KP until it no longer does.
 *   <li>Back to raising KP (KD keeps its ratio to KP), and repeat while turns get faster
 *       (stops after RAISE_PATIENCE good trials in a row that aren't faster).
 *   <li>Trim KD: at the best gains, try less KD, and again while that keeps getting faster.
 * </ol>
 *
 * A trial is good if it settled on the target and swung past it by no more than
 * maxSwingPastDegrees; better if its score (settle time plus SWING_PENALTY per degree it
 * swung past, so a clean landing wins a near tie) beats the best so far. Done after that,
 * or after MAX_TRIALS. Without a single good trial, found() is false.
 */
public final class GainSearch {
  public static final double START_KP = 1.0;
  static final double KP_STEP = 1.5;
  static final double KD_STEP = 1.6;
  static final double FIRST_KD_RATIO = 0.05; // first KD tried, as a fraction of KP
  static final double MAX_KD_RATIO = 0.5; // more damping than this won't help
  static final double TRIM_KD = 0.7;
  // A trial must be this much faster than the best so far to count as better.
  static final double MIN_IMPROVEMENT = 0.97;
  static final int MAX_TRIALS = 20;
  static final double SWING_PENALTY = 0.05; // seconds of score per degree swung past
  // Keep raising KP through this many good trials in a row that aren't faster (timing
  // varies a little from turn to turn), then stop raising.
  static final int RAISE_PATIENCE = 2;

  public enum Phase { RAISE_KP, ADD_KD, TRIM_KD, DONE }

  private final double maxKp, maxKd, maxSwingPastDegrees;
  private Phase phase = Phase.RAISE_KP;
  private double kp = START_KP, kd = 0;
  private double bestKp = Double.NaN, bestKd = Double.NaN, bestSeconds = Double.POSITIVE_INFINITY;
  private double bestScore = Double.POSITIVE_INFINITY, lastScore = Double.POSITIVE_INFINITY;
  private int trials = 0, notFaster = 0;
  private boolean lastGood, lastBetter, lastSwung;

  public GainSearch(double maxKp, double maxKd, double maxSwingPastDegrees) {
    this.maxKp = maxKp;
    this.maxKd = maxKd;
    this.maxSwingPastDegrees = maxSwingPastDegrees;
  }

  public double kp() { return kp; }
  public double kd() { return kd; }
  public Phase phase() { return phase; }
  public boolean done() { return phase == Phase.DONE; }
  public boolean found() { return !Double.isNaN(bestKp); }
  public double bestKp() { return bestKp; }
  public double bestKd() { return bestKd; }
  public double bestSeconds() { return bestSeconds; }
  public int trials() { return trials; }
  boolean lastGood() { return lastGood; }
  public boolean lastBetter() { return lastBetter; }
  public boolean lastSwung() { return lastSwung; }

  /**
   * Result of a trial with kp() and kd().
   *
   * @param settled whether it settled on the target before the trial timed out
   * @param seconds time from the start of the turn until it settled
   * @param swingPastDegrees how far it went past the target
   * @param oscillated whether it went back and forth across the target several times
   */
  public void report(boolean settled, double seconds, double swingPastDegrees, boolean oscillated) {
    trials++;
    lastSwung = oscillated || swingPastDegrees > maxSwingPastDegrees;
    lastGood = settled && !lastSwung;
    double score = seconds + SWING_PENALTY * Math.max(0, swingPastDegrees);
    lastBetter = lastGood && score < bestScore * MIN_IMPROVEMENT;
    // Better than the trial before it: still improving, even if an earlier trial got lucky.
    boolean improving = lastGood && score < lastScore * MIN_IMPROVEMENT;
    lastScore = lastGood ? score : Double.POSITIVE_INFINITY;
    if (lastBetter) {
      notFaster = 0;
      bestKp = kp;
      bestKd = kd;
      bestSeconds = seconds;
      bestScore = score;
    }
    switch (phase) {
      case RAISE_KP:
        if (lastSwung) {
          addKd(); // stay at this KP and damp it
        } else if (lastBetter || improving || !settled || ++notFaster < RAISE_PATIENCE) {
          raiseKp(); // faster, still too slow to settle, or worth one more try
        } else {
          trimKd(); // good but no faster: KP is as high as it's worth
        }
        break;
      case ADD_KD:
        if (lastSwung) {
          addKd();
        } else if (lastGood) {
          raiseKp(); // damped: see if more KP is faster now
        } else {
          trimKd(); // so much damping it's too slow: stop here
        }
        break;
      case TRIM_KD:
        if (lastBetter) {
          trimKd(); // less damping was faster: try less again
        } else {
          phase = Phase.DONE;
        }
        break;
      default:
        phase = Phase.DONE;
        break;
    }
    if (trials >= MAX_TRIALS) {
      phase = Phase.DONE;
    }
    if (phase == Phase.DONE && found()) {
      kp = bestKp;
      kd = bestKd;
    }
  }

  private void raiseKp() {
    double ratio = kp > 0 ? kd / kp : 0;
    double next = kp * KP_STEP;
    if (next > maxKp || next * ratio > maxKd) {
      trimKd();
      return;
    }
    if (phase != Phase.RAISE_KP) {
      // Back from adding KD: KP and KD are a new pair, so the good trials in a row that
      // weren't faster (RAISE_PATIENCE) start counting again.
      notFaster = 0;
    }
    phase = Phase.RAISE_KP;
    kp = next;
    kd = next * ratio;
  }

  private void addKd() {
    double next = kd > 0 ? kd * KD_STEP : kp * FIRST_KD_RATIO;
    if (next > maxKd || next > kp * MAX_KD_RATIO) {
      trimKd(); // damping can't fix this KP: settle for the best so far
      return;
    }
    phase = Phase.ADD_KD;
    kd = next;
  }

  private void trimKd() {
    if (!found() || bestKd <= 0) {
      phase = Phase.DONE;
      return;
    }
    phase = Phase.TRIM_KD;
    kp = bestKp;
    kd = bestKd * TRIM_KD;
  }
}
