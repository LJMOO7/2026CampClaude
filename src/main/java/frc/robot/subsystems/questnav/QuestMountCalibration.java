package frc.robot.subsystems.questnav;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation3d;
import java.util.List;

/**
 * Works out where the headset sits on the robot (the X and Y of Constants.QuestNav.ROBOT_TO_QUEST)
 * from a spin in place.
 *
 * <p>The robot turns about its center, so a headset that is off center goes around a circle. Each
 * headset reading is {@code q = center + R(headsetHeading) * mount}, where {@code mount} is the
 * headset's position relative to the robot's center in the robot's frame (X forward, Y left) and
 * {@code center} is the fixed point the robot spun about. That is linear in {@code center} and
 * {@code mount}, so a least-squares fit finds both. The headset's own field frame doesn't matter
 * (only its own headings are used), but the headset is assumed to face straight forward on the
 * robot (mount yaw 0); a crooked headset shifts the answer by about its offset times the angle.
 */
public final class QuestMountCalibration {
  private QuestMountCalibration() {}

  /**
   * The fit: {@code xMeters} and {@code yMeters} are the headset's position relative to the robot's
   * center (the ROBOT_TO_QUEST X and Y); {@code rmsMeters} is how far the readings sit from the
   * fitted circle (a good spin is a few mm); {@code maxGapDegrees} is the biggest stretch of
   * headings with no readings.
   */
  public record Result(double xMeters, double yMeters, double rmsMeters, double maxGapDegrees, int samples) {}

  /**
   * Fits the mount offset to headset poses (position and heading, in the headset's own frame)
   * taken during a spin. Returns null with fewer than {@code MIN_SAMPLES} readings.
   */
  public static Result fit(List<Pose2d> poses) {
    int n = poses.size();
    if (n < MIN_SAMPLES) {
      return null;
    }
    double meanX = 0, meanY = 0, meanCos = 0, meanSin = 0;
    for (Pose2d p : poses) {
      meanX += p.getX();
      meanY += p.getY();
      meanCos += p.getRotation().getCos();
      meanSin += p.getRotation().getSin();
    }
    meanX /= n;
    meanY /= n;
    meanCos /= n;
    meanSin /= n;

    // With the center removed, each reading is (R(heading) - meanR) * mount. That matrix is a
    // rotation times a scale, so its normal equations reduce to a single division.
    double numX = 0, numY = 0, den = 0;
    for (Pose2d p : poses) {
      double a = p.getRotation().getCos() - meanCos;
      double b = p.getRotation().getSin() - meanSin;
      double dx = p.getX() - meanX;
      double dy = p.getY() - meanY;
      numX += a * dx + b * dy;
      numY += -b * dx + a * dy;
      den += a * a + b * b;
    }
    if (den < 1e-9) {
      return null; // never turned
    }
    double mountX = numX / den;
    double mountY = numY / den;

    double sumSq = 0;
    for (Pose2d p : poses) {
      double a = p.getRotation().getCos() - meanCos;
      double b = p.getRotation().getSin() - meanSin;
      double rx = (p.getX() - meanX) - (a * mountX - b * mountY);
      double ry = (p.getY() - meanY) - (b * mountX + a * mountY);
      sumSq += rx * rx + ry * ry;
    }
    return new Result(mountX, mountY, Math.sqrt(sumSq / n), maxGapDegrees(poses), n);
  }

  static final int MIN_SAMPLES = 20;

  /** How far the headset is tilted on the robot: roll about X and pitch about Y, in radians. */
  public record Tilt(double rollRadians, double pitchRadians) {}

  /**
   * The mount's tilt from the headset's orientations during a spin. The headset knows which way
   * is down, so its roll and pitch (yaw-first Euler angles, which don't change as it turns) are
   * how it is tilted on the robot, which sits flat on the floor.
   */
  public static Tilt meanTilt(List<Rotation3d> rotations) {
    double roll = 0, pitch = 0;
    for (Rotation3d r : rotations) {
      roll += r.getX();
      pitch += r.getY();
    }
    return new Tilt(roll / rotations.size(), pitch / rotations.size());
  }

  /** The biggest gap (degrees) between neighboring headings around the full circle. */
  static double maxGapDegrees(List<Pose2d> poses) {
    double[] angles = poses.stream()
        .mapToDouble(p -> Math.toDegrees(p.getRotation().getRadians()) + 360.0)
        .map(d -> d % 360.0)
        .sorted()
        .toArray();
    double gap = 360.0 - angles[angles.length - 1] + angles[0]; // wraps around
    for (int i = 1; i < angles.length; i++) {
      gap = Math.max(gap, angles[i] - angles[i - 1]);
    }
    return gap;
  }
}
