package frc.robot.subsystems.questnav;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.Constants;
import frc.robot.subsystems.vision.VisionInnovation;

/**
 * Decides what to do with each headset reading. Trusted most to least: the headset's AprilTag
 * readings, the Pigeon (with the wheels), the headset's own tracking.
 *
 * <ul>
 *   <li>While the headset's position comes from an AprilTag it is trusted over the Pigeon: if its pose
 *       is well away from the robot's (or it just snapped to the tag) the robot resets to it,
 *       otherwise its readings go in with tight trust.
 *   <li>Without a tag its readings go in with low trust, so the wheels and Pigeon set the pose and
 *       the headset only pulls it slowly. If its heading stays well apart from the Pigeon's, the wheels decide which one is wrong: a wrong Pigeon means the robot takes
 *       the headset's pose, a wrong headset is put back where the robot is.
 *   <li>If the Pigeon isn't responding the headset stands in for it.
 *   <li>If the headset jumps, a tag reading has to confirm it shortly after. Otherwise it is put back
 *       where the robot is.
 *   <li>The headset is started from the robot's pose at every manual reset (the Pigeon's).
 * </ul>
 */
final class QuestPoseGate {
  enum Kind {
    /** Not from a tag, and the headset agrees with the Pigeon: send this reading with low trust. */
    FUSE_LOW,
    /** Drop this reading: the headset jumped or disagrees with the Pigeon, and it isn't clear yet which is right. */
    SKIP,
    /** The Pigeon isn't responding: send this reading to the pose estimate, heading included. */
    FUSE_NO_PIGEON,
    /** The Pigeon is really wrong: reset the robot to this reading. */
    PIGEON_RESET,
    /** Send this reading to the pose estimate, trusted fully: it comes from a tag. */
    FUSE_TAG,
    /** The headset is on a tag and the robot is well away from it: reset the robot to this reading. */
    TAG_RESET,
    /** Drop this reading and tell the headset where the robot is. */
    REANCHOR
  }

  record Decision(Kind kind, boolean disagrees) {}

  private boolean tagAccepted = false;
  private Pose2d previous = null;
  private int previousAlignment = QuestNavSubsystem.ALIGNMENT_UNKNOWN;
  private double jumpedSince = Double.NaN;
  private double disagreeSince = Double.NaN;
  private double pigeonWrongSince = Double.NaN;
  // How far each heading was from the wheels' when the two last agreed (radians), NaN if they haven't.
  private double headsetFromWheels = Double.NaN;
  private double pigeonFromWheels = Double.NaN;

  /** A manual reset (the Pigeon was reset): Tag Locked clears until the next real tag. */
  void manualReset() {
    tagAccepted = false;
    anchored();
  }

  /** The headset was just told where the robot is: its next reading is not compared with old ones. */
  void anchored() {
    previous = null;
    previousAlignment = QuestNavSubsystem.ALIGNMENT_UNKNOWN;
    jumpedSince = Double.NaN;
    headsetFromWheels = Double.NaN;
    pigeonFromWheels = Double.NaN;
    agrees();
  }

  private void agrees() {
    disagreeSince = Double.NaN;
    pigeonWrongSince = Double.NaN;
  }

  /** True once a real tag has reset the robot since the last manual reset. */
  boolean tagAccepted() {
    return tagAccepted;
  }

  /**
   * @param robotPose the robot's pose according to this headset reading
   * @param alignment the alignment state the headset reports (ALIGNMENT_UNKNOWN if it doesn't)
   * @param fromTag the headset's position comes from an AprilTag it sees right now
   * @param drivePose the robot's own pose estimate (its heading is the Pigeon's)
   * @param wheelHeading how far the wheels say the robot has turned (radians, from any start), NaN if unknown
   * @param pigeonWorking the Pigeon is responding
   * @param now FPGA seconds
   */
  Decision decide(Pose2d robotPose, int alignment, boolean fromTag, Pose2d drivePose, double wheelHeading,
      boolean pigeonWorking, double now) {
    boolean jumped = previous != null
        && previous.getTranslation().getDistance(robotPose.getTranslation()) > Constants.QuestNav.FRAME_JUMP_METERS;
    boolean newlyAligned = alignment == QuestNavSubsystem.ALIGNMENT_TAG_ALIGNED
        && previousAlignment != QuestNavSubsystem.ALIGNMENT_TAG_ALIGNED
        && previousAlignment != QuestNavSubsystem.ALIGNMENT_UNKNOWN;
    previousAlignment = alignment;
    previous = robotPose;
    if ((jumped || newlyAligned) && Double.isNaN(jumpedSince)) {
      jumpedSince = now;
    }
    if (!Double.isNaN(jumpedSince)) {
      if (fromTag) {
        jumpedSince = Double.NaN;
        tagAccepted = true;
        agrees();
        return new Decision(Kind.TAG_RESET, false);
      }
      // Tag readings arrive late, so give one time to confirm it. Repeated until anchored().
      return new Decision(now - jumpedSince < Constants.QuestNav.TAG_READING_SECONDS ? Kind.SKIP : Kind.REANCHOR, false);
    }
    if (!pigeonWorking) {
      agrees();
      return new Decision(Kind.FUSE_NO_PIGEON, false);
    }
    double headset = robotPose.getRotation().getRadians();
    double pigeon = drivePose.getRotation().getRadians();
    double apart = Math.abs(MathUtil.angleModulus(headset - pigeon));
    if (apart <= Math.toRadians(Constants.QuestNav.AGREE_DEGREES)) {
      headsetFromWheels = headset - wheelHeading;
      pigeonFromWheels = pigeon - wheelHeading;
    }
    if (fromTag) {
      // Tags hold the headset to the field: believe it over the Pigeon, heading included.
      agrees();
      double xyStdDev = Constants.QuestNav.STD_DEV_XY_TAG;
      boolean far = VisionInnovation.score(drivePose, robotPose, xyStdDev, xyStdDev,
          Constants.QuestNav.TAG_HEADING_CHECK_STD_DEV) > VisionInnovation.LIMIT_3D;
      if (far) {
        tagAccepted = true;
        return new Decision(Kind.TAG_RESET, false);
      }
      return new Decision(Kind.FUSE_TAG, false);
    }

    if (apart <= Math.toRadians(Constants.QuestNav.DISAGREE_DEGREES)) {
      agrees();
      return new Decision(Kind.FUSE_LOW, false);
    }
    if (Double.isNaN(disagreeSince)) {
      disagreeSince = now;
    }
    // Which one turned differently from the wheels since they last agreed? If it isn't clear (the
    // comparisons with NaN are false too) the Pigeon is believed.
    double headsetOff = Math.abs(MathUtil.angleModulus(headset - wheelHeading - headsetFromWheels));
    double pigeonOff = Math.abs(MathUtil.angleModulus(pigeon - wheelHeading - pigeonFromWheels));
    if (!(headsetOff < pigeonOff / 2)) {
      pigeonWrongSince = Double.NaN;
    } else if (Double.isNaN(pigeonWrongSince)) {
      pigeonWrongSince = now;
    }
    if (now - pigeonWrongSince >= Constants.QuestNav.PIGEON_WRONG_SECONDS) {
      agrees();
      return new Decision(Kind.PIGEON_RESET, false);
    }
    double disagreeFor = now - disagreeSince;
    if (disagreeFor >= Constants.QuestNav.DISAGREE_REANCHOR_SECONDS && Double.isNaN(pigeonWrongSince)) {
      return new Decision(Kind.REANCHOR, true);
    }
    // Brief disagreements (a fast turn while the reading is a few ms old) are not flagged.
    return new Decision(Kind.SKIP, disagreeFor >= Constants.QuestNav.DISAGREE_SECONDS);
  }
}
