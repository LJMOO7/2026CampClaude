package frc.robot.subsystems.questnav;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.Constants;

/**
 * Decides what to do with each headset reading, so the headset works as odometry that is not at
 * the mercy of its own AprilTag fixes.
 *
 * <ul>
 *   <li>The headset is started from the robot's pose at every manual reset (the Pigeon's), and
 *       from then on its own tracking is used as odometry.
 *   <li>While the camera really sees an AprilTag the headset is trusted fully, over the Pigeon:
 *       if its pose is well away from the robot's (or it just snapped there) the robot and the
 *       headset both reset to it, otherwise its readings go in with tight trust. It does not
 *       matter whether the headset reports its alignment (some versions don't).
 *   <li>If the headset snaps to a tag's pose when the camera does NOT see a tag (it went back to
 *       the last tag it saw) the reading is dropped and the headset is put back where the robot is.
 *   <li>The headset's heading is compared with the robot's (the Pigeon's). A headset that
 *       disagrees is ignored, and put back where the robot is if it keeps disagreeing.
 * </ul>
 */
final class QuestPoseGate {
  enum Kind {
    /** Drop this reading. */
    SKIP,
    /** Send this reading to the pose estimate as odometry. */
    FUSE,
    /** Send this reading to the pose estimate, trusted fully: the camera sees a tag. */
    FUSE_TAG,
    /** The headset snapped to a tag the camera really sees: reset the robot and headset to this reading. */
    TAG_RESET,
    /** Drop this reading and tell the headset where the robot is. */
    REANCHOR
  }

  record Decision(Kind kind, boolean disagrees) {}

  private boolean tagAccepted = false;
  private Pose2d previous = null;
  private int previousAlignment = QuestNavSubsystem.ALIGNMENT_UNKNOWN;
  private double disagreeSince = Double.NaN;

  /** A manual reset (the Pigeon was reset): Tag Locked clears until the next real tag. */
  void manualReset() {
    tagAccepted = false;
    anchored();
  }

  /** The headset was just told where the robot is: its next reading is not compared with old ones. */
  void anchored() {
    previous = null;
    previousAlignment = QuestNavSubsystem.ALIGNMENT_UNKNOWN;
    disagreeSince = Double.NaN;
  }

  /** True once a real tag has reset the robot since the last manual reset. */
  boolean tagAccepted() {
    return tagAccepted;
  }

  /**
   * @param robotPose the robot's pose according to this headset reading
   * @param alignment the alignment state the headset reports (ALIGNMENT_UNKNOWN if it doesn't)
   * @param seeingTag the headset's camera really sees an AprilTag right now
   * @param drivePose the robot's own pose estimate (its heading is the Pigeon's)
   * @param now FPGA seconds
   */
  Decision decide(Pose2d robotPose, int alignment, boolean seeingTag, Pose2d drivePose, double now) {
    boolean jumped = previous != null
        && previous.getTranslation().getDistance(robotPose.getTranslation()) > Constants.QuestNav.FRAME_JUMP_METERS;
    boolean newlyAligned = alignment == QuestNavSubsystem.ALIGNMENT_TAG_ALIGNED
        && previousAlignment != QuestNavSubsystem.ALIGNMENT_TAG_ALIGNED
        && previousAlignment != QuestNavSubsystem.ALIGNMENT_UNKNOWN;
    previousAlignment = alignment;
    if (jumped || newlyAligned) {
      if (seeingTag) {
        tagAccepted = true;
        previous = robotPose;
        disagreeSince = Double.NaN;
        return new Decision(Kind.TAG_RESET, false);
      }
      return new Decision(Kind.REANCHOR, false);
    }
    previous = robotPose;
    if (seeingTag) {
      // Tags hold the headset to the field: believe it over the Pigeon, heading included.
      disagreeSince = Double.NaN;
      boolean far = robotPose.getTranslation().getDistance(drivePose.getTranslation())
          > Constants.QuestNav.TAG_SNAP_METERS
          || Math.abs(MathUtil.angleModulus(robotPose.getRotation().minus(drivePose.getRotation()).getRadians()))
              > Math.toRadians(Constants.QuestNav.TAG_SNAP_DEGREES);
      if (far) {
        tagAccepted = true;
        return new Decision(Kind.TAG_RESET, false);
      }
      return new Decision(Kind.FUSE_TAG, false);
    }

    double headingError = Math.abs(MathUtil.angleModulus(
        robotPose.getRotation().minus(drivePose.getRotation()).getRadians()));
    if (headingError <= Math.toRadians(Constants.QuestNav.HEADING_DISAGREE_DEGREES)) {
      disagreeSince = Double.NaN;
      return new Decision(Kind.FUSE, false);
    }
    if (Double.isNaN(disagreeSince)) {
      disagreeSince = now;
    }
    double disagreeFor = now - disagreeSince;
    if (disagreeFor >= Constants.QuestNav.DISAGREE_REANCHOR_SECONDS) {
      return new Decision(Kind.REANCHOR, true);
    }
    // Brief disagreements (a fast turn while the reading is a few ms old) are not flagged.
    return new Decision(Kind.SKIP, disagreeFor >= Constants.QuestNav.DISAGREE_SECONDS);
  }
}
