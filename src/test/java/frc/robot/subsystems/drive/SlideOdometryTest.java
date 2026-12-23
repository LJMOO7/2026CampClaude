package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.wpilibj.Filesystem;
import java.io.File;
import org.junit.jupiter.api.Test;

class SlideOdometryTest {
  private static final Translation2d[] WHEELS = {new Translation2d(0.26, 0.26), new Translation2d(0.26, -0.26),
      new Translation2d(-0.26, 0.26), new Translation2d(-0.26, -0.26)};
  private static final double REAL_GRIP = 10; // not the number the code assumes
  private static final double STEER_RATE = Math.toRadians(800); // how fast the wheels can turn, rad/s

  /** A robot whose tires slide, and plain and corrected odometry that see only its encoders and gyro. */
  private static final class Robot {
    final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(WHEELS);
    final SwerveModulePosition[] encoders = new SwerveModulePosition[4];
    final SwerveDrivePoseEstimator plain;
    final SlideOdometry corrected;
    double pointing = 0, x = 0, y = 0, heading = 0, vx = 0, vy = 0, time = 0;

    Robot() {
      java.util.Arrays.setAll(encoders, i -> new SwerveModulePosition());
      plain = new SwerveDrivePoseEstimator(kinematics, Rotation2d.kZero, encoders, Pose2d.kZero);
      corrected = new SlideOdometry(kinematics, WHEELS, Rotation2d.kZero, encoders, Pose2d.kZero);
    }

    /** Points every wheel for this field-relative direction and turn rate and drives at {@code speed}. */
    void drive(double direction, double speed, double turnRate, double seconds) {
      double dt = 0.001;
      for (int step = 1; step <= Math.round(seconds / dt); step++) {
        double left = MathUtil.angleModulus(direction - pointing);
        pointing += Math.copySign(Math.min(Math.abs(left), STEER_RATE * dt), left);
        double c = Math.cos(pointing), s = Math.sin(pointing);
        double along = vx * c + vy * s, across = -vx * s + vy * c;
        along += Math.copySign(Math.min(Math.abs(speed - along), REAL_GRIP * dt), speed - along);
        across = Math.copySign(Math.max(0, Math.abs(across) - REAL_GRIP * dt), across);
        vx = along * c - across * s;
        vy = along * s + across * c;
        x += vx * dt;
        y += vy * dt;
        heading += turnRate * dt;
        for (int i = 0; i < 4; i++) {
          // The wheel points along the commanded motion of its corner and rolls as fast as that passes under it.
          var turning = new Translation2d(-turnRate * WHEELS[i].getY(), turnRate * WHEELS[i].getX());
          var wanted = new Translation2d(speed * c, speed * s).rotateBy(Rotation2d.fromRadians(-heading)).plus(turning);
          var actual = new Translation2d(vx, vy).rotateBy(Rotation2d.fromRadians(-heading)).plus(turning);
          var angle = wanted.getNorm() < 1e-6 ? encoders[i].angle : wanted.getAngle();
          double rolled = actual.getX() * angle.getCos() + actual.getY() * angle.getSin();
          encoders[i] = new SwerveModulePosition(encoders[i].distanceMeters + rolled * dt, angle);
        }
        time += dt;
        if (step % 20 == 0) update();
      }
    }

    void update() {
      plain.updateWithTime(time, Rotation2d.fromRadians(heading), encoders);
      corrected.updateWithTime(time, Rotation2d.fromRadians(heading), encoders);
    }

    double error(SwerveDrivePoseEstimator estimator) {
      return estimator.getEstimatedPosition().getTranslation().getDistance(new Translation2d(x, y));
    }
  }

  @Test
  void aQuickChangeOfDirectionIsCorrected() {
    var robot = new Robot();
    robot.drive(0, 3.4, 0, 1);
    robot.drive(Math.toRadians(80), 3.4, 0, 0.1);
    assertTrue(robot.corrected.getSlideSpeed() > 1, "sliding");
    robot.drive(Math.toRadians(80), 3.4, 0, 1);
    assertEquals(0, robot.corrected.getSlideSpeed(), 1e-9, "gripping again");
    assertTrue(robot.error(robot.plain) > 0.2, "plain is off by " + robot.error(robot.plain));
    assertTrue(robot.error(robot.corrected) < 0.5 * robot.error(robot.plain),
        "corrected " + robot.error(robot.corrected) + ", plain " + robot.error(robot.plain));
  }

  @Test
  void aQuickChangeOfDirectionWhileSpinningIsCorrected() {
    var robot = new Robot();
    robot.drive(0, 3, 4, 1);
    robot.drive(Math.toRadians(-100), 3, -4, 1);
    robot.drive(Math.toRadians(20), 3, 4, 1);
    assertTrue(robot.error(robot.corrected) < 0.5 * robot.error(robot.plain),
        "corrected " + robot.error(robot.corrected) + ", plain " + robot.error(robot.plain));
  }

  @Test
  void drivingACurveWhileTurningIsTracked() {
    var robot = new Robot();
    for (int i = 0; i < 40; i++) robot.drive(Math.toRadians(3 * i), 3, 3, 0.1); // a curve, while turning
    assertTrue(robot.error(robot.corrected) < 0.05, "after 12 m: " + robot.error(robot.corrected));
    assertTrue(robot.error(robot.corrected) < robot.error(robot.plain) / 4, "plain " + robot.error(robot.plain));
  }

  @Test
  void drivingIntoAWallStopsThePose() {
    var robot = new Robot();
    robot.drive(0.3, 3.4, 0, 1);
    var before = robot.corrected.getEstimatedPosition();
    for (int i = 0; i < 25; i++) { // the wheels stop dead, still pointing the same way
      robot.time += 0.02;
      robot.update();
    }
    assertEquals(0, robot.corrected.getEstimatedPosition().getTranslation().getDistance(before.getTranslation()), 1e-6);
  }

  @Test
  void turnedOffItIsPlainOdometry() {
    var robot = new Robot();
    robot.corrected.setEnabled(false);
    robot.drive(0, 3.4, 2, 1);
    robot.drive(2, 3.4, -4, 1);
    assertEquals(0, robot.plain.getEstimatedPosition().getTranslation()
        .getDistance(robot.corrected.getEstimatedPosition().getTranslation()), 1e-6);
  }

  @Test
  void aResetWhileMovingStartsCleanly() {
    var robot = new Robot();
    robot.drive(0, 3.4, 0, 1);
    var there = new Pose2d(5, 5, Rotation2d.kZero);
    robot.corrected.resetPosition(Rotation2d.fromRadians(robot.heading), robot.encoders, there);
    assertEquals(there, robot.corrected.getEstimatedPosition());
    robot.drive(0, 3.4, 0, 0.5);
    assertEquals(5 + 1.7, robot.corrected.getEstimatedPosition().getX(), 0.01);
    robot.time += 3; // a long gap between updates
    robot.drive(1.5, 3.4, 0, 0.02);
    assertTrue(Double.isFinite(robot.corrected.getEstimatedPosition().getX()));
  }

  @Test
  void theDrivetrainUsesIt() {
    assertTrue(HAL.initialize(500, 0));
    var drive = new SwerveSubsystem(new File(Filesystem.getDeployDirectory(), "swerve/neo"));
    assertInstanceOf(SlideOdometry.class, drive.getSwerveDrive().swerveDrivePoseEstimator);
    var there = new Pose2d(4, 3, Rotation2d.fromDegrees(30));
    drive.resetOdometry(there);
    assertEquals(0, drive.getPose().getTranslation().getDistance(there.getTranslation()), 1e-6);
    assertEquals(30, drive.getPose().getRotation().getDegrees(), 1e-6);
  }
}
