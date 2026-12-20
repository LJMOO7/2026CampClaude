package frc.robot.subsystems.vision;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;

/** Innovation test for the drive pose estimator's diagonal noise model. */
public final class VisionInnovation {
  public static final double LIMIT_1D = 6.63; // 99% chi-square, one measured axis
  public static final double LIMIT_3D = 11.34; // 99% chi-square, x, y and heading

  // WPILib does not expose the pose covariance. Use its default odometry noise
  // as the prior uncertainty: 0.1 m in x and y, and 0.1 rad in heading.
  private static final double PRIOR_VARIANCE = 0.1 * 0.1;

  private VisionInnovation() {}

  public static double score(Pose2d predicted, Pose2d measured,
      double xStdDev, double yStdDev, double headingStdDev) {
    return component(measured.getX() - predicted.getX(), xStdDev)
        + component(measured.getY() - predicted.getY(), yStdDev)
        + headingScore(predicted, measured, headingStdDev);
  }

  public static double headingScore(Pose2d predicted, Pose2d measured, double stdDev) {
    return component(MathUtil.angleModulus(
        measured.getRotation().getRadians() - predicted.getRotation().getRadians()), stdDev);
  }

  private static double component(double residual, double stdDev) {
    double variance = PRIOR_VARIANCE + stdDev * stdDev;
    if (!Double.isFinite(residual) || !Double.isFinite(variance) || stdDev < 0) {
      return Double.POSITIVE_INFINITY;
    }
    return residual * residual / variance;
  }
}
