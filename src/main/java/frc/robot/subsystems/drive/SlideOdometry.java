package frc.robot.subsystems.drive;

import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.wpilibj.DriverStation;
import swervelib.SwerveDrive;

/**
 * The pose estimator, corrected for the wheels sliding sideways. It needs no headset.
 *
 * <p>A wheel only measures how far it rolled. When the wheels turn to a new direction faster than
 * the robot can follow (a quick reversal or turn), the robot keeps sliding the old way for a moment
 * and plain odometry misses that. All four wheels slide together, so they don't disagree with each
 * other either. Here each wheel's sideways motion fades only as fast as the tires' grip allows
 * ({@link #GRIP}) instead of vanishing at once. Along the wheel the encoder is believed, so running
 * into something stops the pose too.
 *
 * <p>It also takes each wheel's direction from the middle of the update instead of its end. While
 * the robot drives and turns the wheels keep turning too, so the end is always a little too far.
 */
final class SlideOdometry extends SwerveDrivePoseEstimator {
  /**
   * The fastest the tires can stop a slide (m/s per second): the 1.19 g in physicalproperties.json.
   * In simulated hard driving this cut the drift from 9.4 to 5.1 cm per second. 10 to 16 all helped,
   * but 6 made it worse, so if in doubt use a higher number (a smaller correction).
   */
  static final double GRIP = 12;
  /** Updates further apart than this (seconds) say nothing about sliding. */
  private static final double MAX_GAP_SECONDS = 0.1;

  private final Translation2d[] wheels;
  // What the estimator is given: the measured positions with the slides added.
  private final SwerveModulePosition[] corrected;
  private SwerveModulePosition[] last;
  private Rotation2d lastGyro = Rotation2d.kZero;
  private double lastTime = Double.NaN;
  private Translation2d velocity = Translation2d.kZero; // in the gyro's frame, m/s
  private volatile boolean enabled = true;
  private volatile double slideSpeed = 0;

  SlideOdometry(SwerveDriveKinematics kinematics, Translation2d[] wheels, Rotation2d gyro,
      SwerveModulePosition[] positions, Pose2d pose) {
    super(kinematics, gyro, positions, pose);
    this.wheels = wheels;
    corrected = new SwerveModulePosition[wheels.length];
    restart(positions);
  }

  static Translation2d[] wheelLocations(SwerveDrive drive) {
    var locations = new Translation2d[drive.getModules().length];
    for (var module : drive.getModules()) {
      locations[module.moduleNumber] = module.getConfiguration().moduleLocation;
    }
    return locations;
  }

  /** Puts one of these inside YAGSL, which has no setting for its estimator. Null if that fails. */
  static SlideOdometry install(SwerveDrive drive) {
    try {
      var field = SwerveDrive.class.getDeclaredField("swerveDrivePoseEstimator");
      field.setAccessible(true);
      var estimator = new SlideOdometry(drive.kinematics, wheelLocations(drive), drive.getYaw(),
          drive.getModulePositions(), drive.getPose());
      field.set(drive, estimator);
      return estimator;
    } catch (ReflectiveOperationException | RuntimeException e) {
      DriverStation.reportWarning("Couldn't add the slide correction, using plain odometry: " + e, false);
      return null;
    }
  }

  void setEnabled(boolean enabled) {
    this.enabled = enabled;
  }

  /** How fast the robot is sliding sideways across its wheels (m/s), 0 when they grip. */
  double getSlideSpeed() {
    return slideSpeed;
  }

  private void restart(SwerveModulePosition[] positions) {
    last = new SwerveModulePosition[positions.length];
    for (int i = 0; i < positions.length; i++) {
      last[i] = positions[i].copy();
      corrected[i] = positions[i].copy();
    }
    lastTime = Double.NaN; // the next update only starts it again
    velocity = Translation2d.kZero;
    slideSpeed = 0;
  }

  @Override
  public void resetPosition(Rotation2d gyro, SwerveModulePosition[] positions, Pose2d pose) {
    super.resetPosition(gyro, positions, pose);
    restart(positions);
  }

  @Override
  public Pose2d updateWithTime(double now, Rotation2d gyro, SwerveModulePosition[] positions) {
    addSlides(now, gyro, positions);
    return super.updateWithTime(now, gyro, corrected);
  }

  private void addSlides(double now, Rotation2d gyro, SwerveModulePosition[] positions) {
    double seconds = now - lastTime;
    boolean usable = seconds > 0.001 && seconds <= MAX_GAP_SECONDS; // false the first time (NaN)
    double turned = gyro.minus(lastGyro).getRadians();
    var middle = lastGyro.plus(Rotation2d.fromRadians(turned / 2));
    double turnRate = usable ? turned / seconds : 0;
    var moving = velocity.rotateBy(middle.unaryMinus()); // robot frame
    double x = 0, y = 0, slideX = 0, slideY = 0;
    for (int i = 0; i < positions.length; i++) {
      double rolled = positions[i].distanceMeters - last[i].distanceMeters;
      var angle = usable && enabled ? last[i].angle.interpolate(positions[i].angle, 0.5) : positions[i].angle;
      double cos = angle.getCos(), sin = angle.getSin();
      double side = 0; // m/s across the wheel, to its left
      if (usable && enabled) {
        // How the floor was passing under this wheel, across the way it points now.
        double wheelX = moving.getX() - turnRate * wheels[i].getY();
        double wheelY = moving.getY() + turnRate * wheels[i].getX();
        double across = -wheelX * sin + wheelY * cos;
        side = Math.copySign(Math.max(0, Math.abs(across) - GRIP * seconds), across);
        if (!Double.isFinite(side)) side = 0;
      }
      if (side == 0) {
        corrected[i] = new SwerveModulePosition(corrected[i].distanceMeters + rolled, angle);
      } else {
        corrected[i] = new SwerveModulePosition(corrected[i].distanceMeters + Math.hypot(rolled, side * seconds),
            new Rotation2d(rolled * cos - side * seconds * sin, rolled * sin + side * seconds * cos));
      }
      if (usable) {
        x += (rolled / seconds * cos - side * sin + turnRate * wheels[i].getY()) / positions.length;
        y += (rolled / seconds * sin + side * cos - turnRate * wheels[i].getX()) / positions.length;
      }
      slideX -= side * sin / positions.length;
      slideY += side * cos / positions.length;
      last[i] = positions[i].copy();
    }
    var next = new Translation2d(x, y).rotateBy(middle);
    velocity = Double.isFinite(next.getX()) && Double.isFinite(next.getY()) ? next : Translation2d.kZero;
    slideSpeed = Math.hypot(slideX, slideY);
    lastGyro = gyro;
    lastTime = now;
  }
}
