package frc.robot.pather;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.subsystems.drive.DriveAction;
import frc.robot.subsystems.drive.FinalApproach;
import frc.robot.subsystems.drive.SwerveSubsystem;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** How well the robot lands on a picked point or an auto path's start, in the full robot simulation. */
class FinalApproachTest {
  /** Only the end of a trip: settles at the goal until it is cancelled. */
  private record Approach(Pose2d goal) implements DriveAction {
    @Override public String name() { return "Approach"; }
    @Override public void start() { drive.control().beginSettling(); }
    @Override public void update() { drive.control().settle(goal); }
    @Override public boolean done() { return false; }
    @Override public void end(boolean interrupted) { drive.control().endSettling(); }
  }

  private static SwerveSubsystem drive;

  @BeforeAll
  static void setup() throws Exception {
    DriverPatherTest.setup();
    drive = DriverPatherTest.robotDrive();
  }

  @BeforeEach
  void reset() {
    new DriverPatherTest().reset();
  }

  @AfterEach
  void easyRollingWheels() {
    drive.setSimFriction(0);
    drive.simRampSeconds = 0;
  }

  @Test
  void driverTripsLandWithinTwoCentimetresWithoutRunningPast() {
    double[][] trips = {{14, 4, 180, 8, 4}, {8, 4, 180, 8, 6.5}, {12, 2, 90, 9.5, 3}, {16.05, 7.6, 180, 10, 7},
        {8, 4, 37, 9, 4}, {8, 4, 37, 8.4, 4.2}, {2, 2, 0, 14, 6}, {8, 1, 0, 8, 7}, {12.12, 2.05, 90, 12.11, 0.63},
        {6.5, 6, 45, 2, 4}, {8, 4, 120, 6.4, 4.03}, {3, 1, 0, 0.6, 0.6}, {7, 2, 200, 13.5, 2.2}, {9, 7, 300, 7, 2}};
    var problems = new StringBuilder();
    double allSeconds = 0;
    for (double[] trip : trips) {
      reset();
      DriverPatherTest.place(trip[0], trip[1], trip[2]);
      var goal = new Translation2d(trip[3], trip[4]);
      DriverPatherTest.request(trip[3], trip[4]);
      DriverPatherTest.hold(true);
      double closest = 9, past = 0, seconds = 0;
      for (int i = 0; i < 900 && (i < 5 || DriverPatherTest.active()); i++) {
        DriverPatherTest.step(1);
        seconds += 0.02;
        double off = drive.getPose().getTranslation().getDistance(goal);
        closest = Math.min(closest, off);
        if (closest < 0.02) past = Math.max(past, off);
      }
      DriverPatherTest.step(30);
      double off = drive.getPose().getTranslation().getDistance(goal);
      allSeconds += seconds;
      String result = String.format("%s %s in %.2f s, %.3f m past, ended %.3f m off",
          java.util.Arrays.toString(trip), DriverPatherTest.status(), seconds, past, off);
      System.out.println("FINAL APPROACH " + result);
      if (!DriverPatherTest.status().equals("Arrived") || past > 0.04 || off > 0.02) problems.append(result).append('\n');
    }
    System.out.printf("FINAL APPROACH all trips %.2f s%n", allSeconds);
    assertEquals("", problems.toString());
  }

  /** Real wheels lose some of what they're asked for to friction, and the motors take time to respond. */
  @Test
  void anAutoStartIsReachedAndSquareDespiteFrictionAndMotorLag() {
    var goal = new Pose2d(8, 4, Rotation2d.kZero);
    double[][] starts = {{0.4, 0, 0}, {-0.3, 0.3, 15}, {0.05, 0, -15}, {0, 0.1, 6}, {0.5, -0.2, 40}};
    var problems = new StringBuilder();
    for (double friction : new double[] {0, 0.1, 0.2, 0.3}) {
      for (double[] start : starts) {
        reset();
        drive.setSimFriction(0);
        DriverPatherTest.place(goal.getX() + start[0], goal.getY() + start[1], start[2]);
        drive.simRampSeconds = 0.25;
        drive.setSimFriction(friction);
        var approach = new Approach(goal);
        assertTrue(drive.control().requestTrip(approach));
        double there = -1, past = 0, wobble = 0;
        for (int i = 0; i < 150; i++) {
          DriverPatherTest.step(1);
          boolean on = FinalApproach.onTarget(drive.getPose(), goal, drive.getFieldVelocity());
          if (!on) there = -1;
          else if (there < 0) there = i * 0.02;
          if (i > 100) wobble = Math.max(wobble, Math.abs(drive.getFieldVelocity().omegaRadiansPerSecond));
          var error = drive.getPose().getTranslation().minus(goal.getTranslation());
          double length = Math.hypot(start[0], start[1]);
          past = Math.max(past, -(error.getX() * start[0] + error.getY() * start[1]) / length);
        }
        drive.control().cancel(approach);
        var end = drive.getPose();
        String result = String.format("friction %.1f V, from %s: there in %.2f s, %.3f m past, ended %.3f m and %.2f deg off, still turning %.2f rad/s",
            friction, java.util.Arrays.toString(start), there, past,
            end.getTranslation().getDistance(goal.getTranslation()), end.getRotation().getDegrees(), wobble);
        System.out.println("FINAL APPROACH " + result);
        if (there < 0 || there > 2 || past > 0.04) problems.append(result).append('\n');
      }
    }
    assertEquals("", problems.toString());
  }

  @Test
  void rollingThroughTheTargetIsNotArrivingWhicheverWayItGoes() {
    var target = new Pose2d(8, 4, Rotation2d.kZero);
    assertTrue(FinalApproach.onTarget(target, target, new ChassisSpeeds()));
    for (double speed : new double[] {-1, 1}) {
      assertFalse(FinalApproach.onTarget(target, target, new ChassisSpeeds(speed, 0, 0)));
      assertFalse(FinalApproach.onTarget(target, target, new ChassisSpeeds(0, speed, 0)));
    }
    assertFalse(FinalApproach.onTarget(new Pose2d(8.05, 4, Rotation2d.kZero), target, new ChassisSpeeds()));
    assertFalse(FinalApproach.onTarget(new Pose2d(8, 4, Rotation2d.fromDegrees(3)), target, new ChassisSpeeds()));
  }
}
