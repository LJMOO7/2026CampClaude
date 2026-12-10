package frc.robot;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;
import org.junit.jupiter.api.Test;
import swervelib.SwerveDrive;

/** Drives the real robot code in the physics sim: drive past the hub while aiming, then stop. */
class AimTuningTest {
  static RobotContainer container;
  static SwerveSubsystem drive;
  static SwerveDrive swerve;
  static XboxControllerSim driver;

  static void setUp() throws Exception {
    if (container != null) return;
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.notifyNewData();
    container = new RobotContainer();
    var f = RobotContainer.class.getDeclaredField("drivebase");
    f.setAccessible(true);
    drive = (SwerveSubsystem) f.get(container);
    swerve = drive.getSwerveDrive();
    swerve.stopOdometryThread(); // step the physics ourselves, deterministically
    driver = new XboxControllerSim(0);
  }

  static void step() {
    SimHooks.stepTiming(0.02);
    DriverStationSim.notifyNewData();
    DriverStation.refreshData();
    CommandScheduler.getInstance().run();
    swerve.updateOdometry();
  }

  /** Aim error (deg) measured from where the robot is now. */
  static double errorDeg() {
    Pose2d p = drive.getPose();
    double bearing = Constants.Field.BLUE_HUB.minus(p.getTranslation()).getAngle().getDegrees();
    double e = bearing - p.getRotation().getDegrees();
    return Math.IEEEremainder(e, 360);
  }

  static double aimErrorDeg() {
    return edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getNumber("Aim/Lead Error (deg)", 0);
  }

  /**
   * Returns {max |aim error| while moving (after 0.6 s, vs its own predicted aim point),
   * seconds after stopping until within 1.5 deg of the hub and staying there,
   * how far it swings past the hub after stopping (deg)}.
   */
  /** Max |error vs the hub from where the robot is now| while moving, from the last run(). */
  static double maxNowError;

  static double[] run(double lookahead, double kp, double kd, double coast, double stick, double moveSeconds,
      boolean print) {
    container.aimKd = kd;
    container.aimLookaheadSeconds = lookahead;
    container.aimKp = kp;
    container.aimSpeedChangeSeconds = coast;
    driver.setLeftX(0); driver.setLeftY(0); driver.setRightTriggerAxis(0);
    for (int i = 0; i < 25; i++) step();
    drive.resetOdometry(new Pose2d(2.0, 0.8, Rotation2d.kZero));
    for (int i = 0; i < 5; i++) step();
    driver.setRightTriggerAxis(1);
    double maxTrack = 0;
    maxNowError = 0;
    int moveSteps = (int) Math.round(moveSeconds / 0.02);
    driver.setLeftX(-stick); // field +y (to the left, past the hub)
    for (int i = 0; i < moveSteps; i++) {
      step();
      if (i * 0.02 > 0.6) {
        maxTrack = Math.max(maxTrack, Math.abs(aimErrorDeg()));
        maxNowError = Math.max(maxNowError, Math.abs(errorDeg()));
      }
      if (print && i % 10 == 0) System.out.printf("  t=%.2f vsHub=%6.2f vsAimPoint=%6.2f%n", i * 0.02, errorDeg(), aimErrorDeg());
    }
    double leadSign = Math.signum(errorDeg());
    driver.setLeftX(0); // stop, still holding the trigger
    double settle = -1, swingPast = 0;
    for (int i = 0; i < 100; i++) {
      step();
      double e = errorDeg();
      if (Math.abs(e) > 1.5) settle = -1; else if (settle < 0) settle = (i + 1) * 0.02;
      if (Math.signum(e) == -leadSign) swingPast = Math.max(swingPast, Math.abs(e));
      if (print && i % 5 == 0) System.out.printf("  stop+%.2f vsHub=%6.2f%n", i * 0.02, e);
    }
    return new double[] {maxTrack, settle, swingPast};
  }

  /** The tuned settings in Constants.Aim: aim stays close while moving and stops without swinging past. */
  @Test
  void aimSettlesWithoutSwingingPast() throws Exception {
    setUp();
    for (double stick : new double[] {0.6, 1.0}) {
      double[] r = run(Constants.Aim.LOOKAHEAD_SECONDS, Constants.Aim.KP, Constants.Aim.KD,
          Constants.Aim.SPEED_CHANGE_SECONDS, stick, stick == 1.0 ? 0.8 : 1.2, false);
      System.out.printf("AIM stick=%.1f  error while moving max=%.2f deg  vs aim point=%.2f deg  settle=%.2f s  swing past=%.2f deg%n",
          stick, maxNowError, r[0], r[1], r[2]);
      org.junit.jupiter.api.Assertions.assertTrue(maxNowError < 2, "stays within 2 deg of the hub while moving");
      org.junit.jupiter.api.Assertions.assertTrue(r[1] > 0 && r[1] < 0.6, "settles within 0.6 s of stopping");
      org.junit.jupiter.api.Assertions.assertTrue(r[2] < 0.5, "doesn't swing more than 0.5 deg past the hub");
      org.junit.jupiter.api.Assertions.assertTrue(r[0] < 8, "stays within 8 deg of its aim point while moving");
    }
  }

  /** Sweep for re-tuning: run with the AIM_SWEEP=1 environment variable (prints a table; no assertions). */
  @Test
  void sweep() throws Exception {
    org.junit.jupiter.api.Assumptions.assumeTrue(System.getenv("AIM_SWEEP") != null, "set AIM_SWEEP=1 to run");
    setUp();
    for (double kd : new double[] {0.5, 0.7, 1.0}) {
      for (double kp : new double[] {6, 8, 10, 12}) {
        double[] r = run(Constants.Aim.LOOKAHEAD_SECONDS, kp, kd, Constants.Aim.SPEED_CHANGE_SECONDS, 0.6, 1.2, false);
        System.out.printf("SWEEP kD=%.1f kP=%4.1f  tracking max=%5.2f  settle=%.2f  swing past=%5.2f%n", kd, kp, r[0], r[1], r[2]);
      }
    }
    for (double stick : new double[] {0.3, 0.6, 1.0}) {
      for (double look : new double[] {0, 0.03, 0.05, 0.1, 0.3}) {
        double[] r = run(look, Constants.Aim.KP, Constants.Aim.KD, Math.min(Constants.Aim.SPEED_CHANGE_SECONDS, look),
            stick, stick == 1.0 ? 0.8 : 1.2, false);
        System.out.printf("LOOK stick=%.1f lookahead=%.2f  error now max=%5.2f  vs aim point max=%5.2f  settle=%.2f  swing past=%5.2f%n",
            stick, look, maxNowError, r[0], r[1], r[2]);
      }
    }
  }

  /** Robot straddling the red zone line, trigger held, no stick: count how often aiming flips on/off. */
  static int[] straddle(double x, double headingDeg, boolean print) {
    DriverStationSim.setAllianceStationId(AllianceStationID.Red1);
    driver.setLeftX(0); driver.setLeftY(0); driver.setRightTriggerAxis(0);
    for (int i = 0; i < 25; i++) step();
    drive.resetOdometry(new Pose2d(x, 0.6, Rotation2d.fromDegrees(headingDeg)));
    for (int i = 0; i < 5; i++) step();
    driver.setRightTriggerAxis(1);
    int flips = 0, onSteps = 0;
    boolean last = false;
    double minH = 999, maxH = -999;
    Rotation2d ref = null;
    for (int i = 0; i < 150; i++) {
      step();
      boolean on = edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getBoolean("Aim/Aiming", false);
      if (i > 0 && on != last) flips++;
      if (on) onSteps++;
      last = on;
      double h = drive.getPose().getRotation().getDegrees();
      // Wobble = spread of heading change since 1 s in, so the +-180 wrap doesn't read as 360.
      if (i == 50) ref = drive.getPose().getRotation();
      if (i > 50) { double d = drive.getPose().getRotation().minus(ref).getDegrees(); minH = Math.min(minH, d); maxH = Math.max(maxH, d); }
      if (print && i % 10 == 0) System.out.printf("  t=%.1f x=%.3f heading=%6.1f aiming=%s%n", i * 0.02, drive.getPose().getX(), h, on);
    }
    driver.setRightTriggerAxis(0);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    return new int[] {flips, onSteps, (int) Math.round((maxH - minH) * 10)};
  }

  @Test
  void straddlingTheLineDoesNotShake() throws Exception {
    setUp();
    double line = Constants.Field.LENGTH - Constants.Field.ALLIANCE_ZONE_DEPTH;
    int worst = 0;
    for (double offset : new double[] {0.40, 0.45, 0.50, 0.55}) {
      for (double heading : new double[] {0, 45, 135, 180}) {
        int[] r = straddle(line - offset, heading, false);
        System.out.printf("STRADDLE center %.2f m from line, start heading %3.0f: aiming flips=%d  on %d/150 loops  heading wobble after 1 s=%.1f deg%n",
            offset, heading, r[0], r[1], r[2] / 10.0);
        worst = Math.max(worst, r[0]);
      }
    }
    org.junit.jupiter.api.Assertions.assertTrue(worst <= 1, "aiming should switch at most once, not flip back and forth");
  }

  /**
   * Robot just outside the red zone, trigger held, driver holding the turn stick: turning
   * swings a corner into the zone. Counts how often aiming flips on/off.
   */
  static int turnIntoZone(double x, double turnStick, boolean print) {
    DriverStationSim.setAllianceStationId(AllianceStationID.Red1);
    driver.setLeftX(0); driver.setLeftY(0); driver.setRightX(0); driver.setRightTriggerAxis(0);
    for (int i = 0; i < 25; i++) step();
    drive.resetOdometry(new Pose2d(x, 0.6, Rotation2d.fromDegrees(90)));
    for (int i = 0; i < 5; i++) step();
    driver.setRightTriggerAxis(1);
    driver.setRightX(turnStick);
    int flips = 0;
    boolean last = false;
    for (int i = 0; i < 150; i++) {
      step();
      boolean on = edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getBoolean("Aim/Aiming", false);
      if (i > 0 && on != last) flips++;
      last = on;
      if (print && i % 5 == 0) System.out.printf("  t=%.2f heading=%6.1f aiming=%s%n", i * 0.02, drive.getPose().getRotation().getDegrees(), on);
    }
    driver.setRightX(0); driver.setRightTriggerAxis(0);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    return flips;
  }

  @Test
  void turningIntoTheZoneDoesNotShake() throws Exception {
    setUp();
    double line = Constants.Field.LENGTH - Constants.Field.ALLIANCE_ZONE_DEPTH;
    int worst = 0;
    for (double offset : new double[] {0.46, 0.50, 0.55, 0.60}) {
      for (double stick : new double[] {0.5, 1.0, -1.0}) {
        int flips = turnIntoZone(line - offset, stick, false);
        System.out.printf("TURNIN center %.2f m from line, turn stick %4.1f: aiming flips=%d%n", offset, stick, flips);
        worst = Math.max(worst, flips);
      }
    }
    org.junit.jupiter.api.Assertions.assertTrue(worst <= 1, "aiming should switch at most once, not flip back and forth");
  }

  static void clickX() {
    driver.setXButton(true); step();
    driver.setXButton(false); step();
  }

  /** Hold X long enough to remove all fake readings, then release. */
  static void holdX() {
    driver.setXButton(true);
    for (int i = 0; i < (int) Math.ceil(Constants.FAKE_VISION_CLEAR_HOLD_SECONDS / 0.02) + 3; i++) step();
    driver.setXButton(false); step();
  }

  /** Same drive each time; with fakes: tap X, drive, then hold X. Returns the final estimate. */
  static Pose2d driveWithFakes(boolean fakes) {
    driver.setLeftX(0); driver.setLeftY(0); driver.setRightX(0); driver.setRightTriggerAxis(0);
    for (int i = 0; i < 50; i++) step();
    drive.resetOdometry(new Pose2d(6, 2, Rotation2d.fromDegrees(30)));
    for (int i = 0; i < 25; i++) step();
    if (fakes) clickX(); else { step(); step(); }
    for (int i = 0; i < 25; i++) step(); // past the double-click window
    Pose2d shifted = drive.getPose();
    driver.setLeftY(-0.5); driver.setRightX(0.4); // drive and turn
    for (int i = 0; i < 50; i++) step();
    driver.setLeftY(0); driver.setRightX(0);
    for (int i = 0; i < 25; i++) step();
    if (fakes) holdX(); else { for (int i = 0; i < (int) Math.ceil(Constants.FAKE_VISION_CLEAR_HOLD_SECONDS / 0.02) + 4; i++) step(); }
    step();
    if (fakes) System.out.println("FAKE after first click: " + shifted);
    return drive.getPose();
  }

  @Test
  void holdingXRemovesFakeVisionReadings() throws Exception {
    setUp();
    // Standing still: tap X (fake reading moves the estimate), tap more, then hold X:
    // back exactly where it was.
    driver.setLeftX(0); driver.setLeftY(0); driver.setRightX(0); driver.setRightTriggerAxis(0);
    for (int i = 0; i < 50; i++) step();
    drive.resetOdometry(new Pose2d(6, 2, Rotation2d.fromDegrees(30)));
    for (int i = 0; i < 25; i++) step();
    Pose2d start = drive.getPose();
    clickX();
    for (int i = 0; i < 25; i++) step();
    Pose2d moved = drive.getPose();
    // Two more taps: more fakes. Then hold X: all gone.
    clickX();
    for (int i = 0; i < 25; i++) step();
    clickX();
    for (int i = 0; i < 25; i++) step();
    Pose2d moved3 = drive.getPose();
    holdX();
    step();
    Pose2d back = drive.getPose();
    System.out.println("FAKE still: start " + start + "  after X " + moved + "  after 3 taps " + moved3 + "  after hold " + back);
    org.junit.jupiter.api.Assertions.assertTrue(moved.getTranslation().getDistance(start.getTranslation()) > 0.05,
        "fake reading moves the estimate");
    org.junit.jupiter.api.Assertions.assertTrue(back.getTranslation().getDistance(start.getTranslation()) < 0.005,
        "holding X puts it back");
    org.junit.jupiter.api.Assertions.assertEquals(0, back.getRotation().minus(start.getRotation()).getDegrees(), 0.1);

    // Driving between: compare each run's estimate with where the sim says the robot really
    // is. (The fake heading changes which way field-oriented driving goes, so runs end in
    // different places.) After removing the fakes, the estimate should be as close to the
    // truth as plain odometry is.
    double plainErr = 0;
    for (int i = 0; i < 3; i++) {
      Pose2d est = driveWithFakes(false);
      Pose2d truth = swerve.getSimulationDriveTrainPose().orElseThrow();
      plainErr = Math.max(plainErr, est.getTranslation().getDistance(truth.getTranslation()));
      System.out.println("FAKE no fakes: estimate " + est + "  true " + truth);
    }
    Pose2d est = driveWithFakes(true);
    Pose2d truth = swerve.getSimulationDriveTrainPose().orElseThrow();
    double err = est.getTranslation().getDistance(truth.getTranslation());
    double headingErr = Math.abs(est.getRotation().minus(truth.getRotation()).getDegrees());
    System.out.println("FAKE removed:  estimate " + est + "  true " + truth);
    System.out.printf("FAKE estimate vs true: fakes removed %.4f m, %.2f deg; plain odometry up to %.4f m%n", err, headingErr, plainErr);
    org.junit.jupiter.api.Assertions.assertTrue(err <= plainErr + 0.02, "as accurate as plain odometry after removing fakes");
    org.junit.jupiter.api.Assertions.assertTrue(headingErr < 1, "heading back to the true heading");
  }

  @Test
  void maxTurnSpeed() throws Exception {
    org.junit.jupiter.api.Assumptions.assumeTrue(System.getenv("TURN_PROBE") != null, "set TURN_PROBE=1 to run");
    setUp();
    var f = swervelib.SwerveDrive.class.getDeclaredField("attainableMaxRotationalVelocityRadiansPerSecond");
    f.setAccessible(true);
    System.out.printf("TURN limit setting %.1f deg/s, physical (attainable) %.1f deg/s, module max %.2f m/s%n",
        Math.toDegrees(swerve.getMaximumChassisAngularVelocity()), Math.toDegrees(f.getDouble(swerve)), swerve.getMaximumModuleDriveVelocity());
    driver.setLeftX(0); driver.setLeftY(0); driver.setRightTriggerAxis(0);
    for (int i = 0; i < 25; i++) step();
    drive.resetOdometry(new Pose2d(8, 4, Rotation2d.kZero));
    driver.setRightX(1);
    double peak = 0;
    for (int i = 0; i < 100; i++) {
      step();
      double w = Math.abs(Math.toDegrees(drive.getSwerveDrive().getRobotVelocity().omegaRadiansPerSecond));
      peak = Math.max(peak, w);
      if (i % 10 == 9) System.out.printf("TURN t=%.1f s  turning %.0f deg/s%n", (i + 1) * 0.02, w);
    }
    driver.setRightX(0);
    System.out.printf("TURN peak %.0f deg/s%n", peak);
  }

  /** Stops any quick turn or heading hold (a right-stick nudge), then lets the robot settle. */
  static void cancelQuickTurn() {
    driver.setRightX(0.5); step(); step();
    driver.setRightX(0);
    for (int i = 0; i < 40; i++) step();
  }

  static double quickTol = Constants.QUICK_TURN_HOLD_DEGREES;
  // A quick turn must end this close to the field heading (it used to stop up to 0.5 deg short).
  static final double QUICK_LAND_DEGREES = 0.25;
  static int secondPressLoop = 5;
  static int secondPressPov = 180;

  /**
   * Starting at {@code startDeg}, press D-pad down (and again 0.1 s later if
   * {@code doublePress}). Returns {final heading (deg, -180..180), total turned (deg,
   * clockwise negative), most counterclockwise, seconds until within 0.25 deg and staying}.
   */
  static double[] quickTurn(double startDeg, boolean doublePress, double expectedHeading) {
    driver.setLeftX(0); driver.setLeftY(0); driver.setRightX(0); driver.setRightTriggerAxis(0); driver.setPOV(-1);
    cancelQuickTurn();
    drive.resetOdometry(new Pose2d(8, 4, Rotation2d.fromDegrees(startDeg)));
    for (int i = 0; i < 10; i++) step();
    double total = 0, mostCcw = 0, mostCw = 0, done = -1;
    Rotation2d last = drive.getPose().getRotation();
    for (int i = 0; i < 110; i++) {
      driver.setPOV(i == 0 ? 180 : doublePress && i == secondPressLoop ? secondPressPov : -1);
      step();
      Rotation2d h = drive.getPose().getRotation();
      total += h.minus(last).getDegrees();
      last = h;
      mostCcw = Math.max(mostCcw, total);
      mostCw = Math.min(mostCw, total);
      double err = Math.abs(h.minus(Rotation2d.fromDegrees(expectedHeading)).getDegrees());
      if (err <= quickTol) { if (done < 0) done = (i + 1) * 0.02; } else done = -1;
      if (System.getenv("QUICK_PRINT") != null && i % 3 == 0 && i < 60)
        System.out.printf("  QT t=%.2f heading=%8.3f rate=%7.2f deg/s%n", (i + 1) * 0.02, h.getDegrees(),
            Math.toDegrees(drive.getSwerveDrive().getRobotVelocity().omegaRadiansPerSecond));
    }
    return new double[] {drive.getPose().getRotation().getDegrees(), total, mostCcw, done, mostCw};
  }

  @Test
  void dpadDownQuickTurns() throws Exception {
    setUp();
    // {start heading, expected end heading}: nearest of 0/90/180/270 to 90 counterclockwise of start.
    double[][] cases = {{-10, 90}, {0, 90}, {-80, 0}, {100, 180}, {-170, -90}, {44, 90}, {-46, 0}};
    for (double[] c : cases) {
      double[] r = quickTurn(c[0], false, c[1]);
      System.out.printf("QUICK start %5.0f -> ended %8.3f (want %4.0f), turned %7.2f, most CW %.2f, within 0.5 deg to stay at %.2f s%n",
          c[0], r[0], c[1], r[1], -r[4], r[3]);
      org.junit.jupiter.api.Assertions.assertEquals(0,
          Rotation2d.fromDegrees(r[0]).minus(Rotation2d.fromDegrees(c[1])).getDegrees(), QUICK_LAND_DEGREES,
          "lands on the field heading");
      org.junit.jupiter.api.Assertions.assertTrue(r[3] > 0 && r[3] < 1.3 + Constants.QUICK_TURN_DOUBLE_PRESS_SECONDS, "settles within 1.3 s after the double-press wait");
      org.junit.jupiter.api.Assertions.assertTrue(r[4] > -0.5, "never turns clockwise");
      org.junit.jupiter.api.Assertions.assertTrue(r[3] > 0, "settles there");
    }
    // Double press (second press 0.1 s later): clockwise instead.
    // {start, expected, second press after (loops), POV of the second press}
    for (double[] c : new double[][] {{-10, -90, 5, 180}, {-80, 180, 5, 180}, {100, 0, 5, 180}, {170, 90, 5, 180},
        {-10, -90, 12, 180}, {-10, -90, 5, 225}, {-10, -90, 12, 135}}) {
      secondPressLoop = (int) c[2];
      secondPressPov = (int) c[3];
      double[] r = quickTurn(c[0], true, c[1]);
      System.out.printf("QUICK double press (2nd at %.1f s, POV %3.0f) from %5.0f -> ended %8.3f (want %4.0f), turned %7.2f, most CCW %.2f, settled at %.2f s%n",
          c[2] * 0.02, c[3], c[0], r[0], c[1], r[1], r[2], r[3]);
      org.junit.jupiter.api.Assertions.assertEquals(0,
          Rotation2d.fromDegrees(r[0]).minus(Rotation2d.fromDegrees(c[1])).getDegrees(), QUICK_LAND_DEGREES,
          "double press: clockwise");
      org.junit.jupiter.api.Assertions.assertTrue(r[2] < 0.5, "never turns counterclockwise");
    }
    // A press while it's turning (or holding) turns one stop further from its target.
    driver.setLeftX(0); driver.setLeftY(0); driver.setRightX(0); driver.setPOV(-1);
    cancelQuickTurn();
    drive.resetOdometry(new Pose2d(8, 4, Rotation2d.fromDegrees(10)));
    for (int i = 0; i < 10; i++) step();
    driver.setPOV(180); step(); driver.setPOV(-1);
    for (int i = 0; i < 29; i++) step(); // 0.6 s later: turning counterclockwise by now
    driver.setPOV(180); step(); driver.setPOV(-1);
    for (int i = 0; i < 80; i++) step();
    double late = drive.getPose().getRotation().getDegrees();
    System.out.printf("QUICK press while turning, from 10 -> ended %.3f (want 180)%n", late);
    org.junit.jupiter.api.Assertions.assertEquals(0,
        Rotation2d.fromDegrees(late).minus(Rotation2d.fromDegrees(180)).getDegrees(), Constants.QUICK_TURN_HOLD_DEGREES,
        "press while turning: one stop further");
    // Holding: pushed off by 10 degrees, it turns back.
    drive.resetOdometry(new Pose2d(8, 4, Rotation2d.fromDegrees(170)));
    for (int i = 0; i < 60; i++) step();
    double held = drive.getPose().getRotation().getDegrees();
    System.out.printf("QUICK holding 180, knocked to 170 -> back to %.3f%n", held);
    org.junit.jupiter.api.Assertions.assertEquals(0,
        Rotation2d.fromDegrees(held).minus(Rotation2d.fromDegrees(180)).getDegrees(), Constants.QUICK_TURN_HOLD_DEGREES,
        "holds the heading");

    // Moving the right stick cancels it: while waiting to start (0.1 s after the press),
    // and partway through the turn (0.5 s after).
    for (int wait : new int[] {5, 25}) {
      driver.setLeftX(0); driver.setLeftY(0); driver.setRightX(0); driver.setPOV(-1);
      cancelQuickTurn();
      driver.setPOV(180); step(); driver.setPOV(-1);
      for (int i = 0; i < wait; i++) step();
      driver.setRightX(0.5); step(); step(); driver.setRightX(0);
      for (int i = 0; i < 50; i++) step();
      double w = Math.abs(drive.getSwerveDrive().getRobotVelocity().omegaRadiansPerSecond);
      System.out.printf("QUICK stick %.1f s after the press: turning %.1f deg/s a second later%n", wait * 0.02, Math.toDegrees(w));
      org.junit.jupiter.api.Assertions.assertTrue(Math.toDegrees(w) < 5, "stopped after the stick cancelled it");
    }
  }

  @Test
  void quickTurnSweep() throws Exception {
    org.junit.jupiter.api.Assumptions.assumeTrue(System.getenv("QUICK_SWEEP") != null, "set QUICK_SWEEP=1 to run");
    setUp();
    quickTol = 2.0;
    java.util.List<double[]> list = new java.util.ArrayList<>();
    for (double decel : new double[] {25, 40, 1000})
      for (double kp : new double[] {10, 15, 20})
        for (double kd : new double[] {0, 0.5, 1, 2})
          for (double min : new double[] {10, 15})
            list.add(new double[] {decel, kp, kd, min});
    double[][] combos = list.toArray(new double[0][]);
    for (double[] k : combos) {
      double decel = k[0], kp = k[1], kd = k[2], min = k[3];
      {
        {
          container.quickTurnKp = kp; container.quickTurnKd = kd; container.quickTurnMinDegreesPerSecond = min;
          container.quickTurnDecel = decel;
          double worstSettle = 0, worstPast = 0, worstEnd = 0;
          for (double[] c : new double[][] {{10, -90}, {0, -90}, {80, 0}, {-100, 180}, {46, 0}}) {
            double[] r = quickTurn(c[0], false, c[1]);
            double end = Math.abs(Rotation2d.fromDegrees(r[0]).minus(Rotation2d.fromDegrees(c[1])).getDegrees());
            worstSettle = Math.max(worstSettle, r[3] < 0 ? 9 : r[3]);
            worstEnd = Math.max(worstEnd, end);
            worstPast = Math.max(worstPast, -(r[1] - (c[1] - c[0] > 0 ? c[1] - c[0] - 360 : c[1] - c[0])));
          }
          worstSettle -= Constants.QUICK_TURN_DOUBLE_PRESS_SECONDS; // time after the turn starts
          System.out.printf("QSWEEP decel=%5.0f kp=%4.1f kd=%.1f min=%2.0f  worst settle %.2f s  worst end error %.3f  worst past %.2f%n",
              decel, kp, kd, min, worstSettle, worstEnd, worstPast);
        }
      }
    }
  }

  /** Where the time goes in a single-press quick turn: prints heading over time. */
  @Test
  void quickTurnTimeline() throws Exception {
    org.junit.jupiter.api.Assumptions.assumeTrue(System.getenv("QUICK_TIMELINE") != null, "set QUICK_TIMELINE=1 to run");
    setUp();
    driver.setLeftX(0); driver.setLeftY(0); driver.setRightX(0); driver.setPOV(-1);
    cancelQuickTurn();
    drive.resetOdometry(new Pose2d(8, 4, Rotation2d.kZero));
    for (int i = 0; i < 10; i++) step();
    for (int i = 0; i < 90; i++) {
      driver.setPOV(i == 0 ? 180 : -1);
      step();
      double h = drive.getPose().getRotation().getDegrees();
      if (i % 2 == 1) System.out.printf("QTL t=%.2f heading=%8.2f (%.2f from -90) rate=%7.1f%n", (i + 1) * 0.02, h, h + 90,
          Math.toDegrees(drive.getSwerveDrive().getRobotVelocity().omegaRadiansPerSecond));
    }
  }

  static double blockedCount() {
    return edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getNumber("Drive/Turn Blocked Count", 0);
  }

  /** Commanded turn rate the drive is getting right now (deg/s). */
  static double commandedTurnDeg() {
    return Math.toDegrees(container.driveWithHubAim.get().omegaRadiansPerSecond);
  }

  @Test
  void blockedTurnStops() throws Exception {
    setUp();
    double before = blockedCount();
    // Normal quick turns and aiming (other tests) must not trip it.
    quickTurn(10, false, -90);
    quickTurn(80, true, 180);
    org.junit.jupiter.api.Assertions.assertEquals(before, blockedCount(), 0, "normal quick turns aren't 'blocked'");
    run(Constants.Aim.LOOKAHEAD_SECONDS, Constants.Aim.KP, Constants.Aim.KD, Constants.Aim.SPEED_CHANGE_SECONDS, 1.0, 0.8, false);
    org.junit.jupiter.api.Assertions.assertEquals(before, blockedCount(), 0, "normal aiming isn't 'blocked'");
    driver.setRightTriggerAxis(0); driver.setLeftX(0);

    // Quick turn pinned in place (something in the way).
    cancelQuickTurn();
    Pose2d pinned = new Pose2d(8, 4, Rotation2d.fromDegrees(10));
    drive.resetOdometry(pinned);
    for (int i = 0; i < 10; i++) step();
    driver.setPOV(180); step(); driver.setPOV(-1);
    double stoppedAt = -1;
    for (int i = 0; i < 75; i++) {
      drive.resetOdometry(pinned); // can't turn
      step();
      if (stoppedAt < 0 && blockedCount() > before) stoppedAt = (i + 1) * 0.02;
    }
    System.out.printf("BLOCK quick turn pinned: stopped %.2f s after the press (turn starts at %.2f s); now commanding %.1f deg/s%n",
        stoppedAt, Constants.QUICK_TURN_DOUBLE_PRESS_SECONDS, commandedTurnDeg());
    org.junit.jupiter.api.Assertions.assertTrue(stoppedAt > 0, "detected");
    org.junit.jupiter.api.Assertions.assertEquals(0, commandedTurnDeg(), 1e-9, "stopped pushing");
    step(); // alerts publish on the next loop
    edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.updateValues(); // the robot loop does this
    String[] warnings = edu.wpi.first.networktables.NetworkTableInstance.getDefault()
        .getTable("SmartDashboard").getSubTable("Alerts").getEntry("warnings").getStringArray(new String[0]);
    System.out.println("BLOCK alerts: " + java.util.Arrays.toString(warnings));
    org.junit.jupiter.api.Assertions.assertTrue(
        java.util.Arrays.stream(warnings).anyMatch(w -> w.startsWith("Turn stopped")), "turn-blocked alert shown");
    // Unpinned: it stays put (doesn't lunge to finish the turn).
    for (int i = 0; i < 25; i++) step();
    double h = drive.getPose().getRotation().getDegrees();
    System.out.printf("BLOCK after unpinning: heading %.2f (was 10)%n", h);
    org.junit.jupiter.api.Assertions.assertEquals(10, h, 1, "stays put");

    // Auto aim pinned: stops; releasing and pressing the trigger again aims again.
    double count = blockedCount();
    Pose2d zone = new Pose2d(2.0, 0.8, Rotation2d.fromDegrees(-90)); // blue zone, facing away from the hub
    drive.resetOdometry(zone);
    for (int i = 0; i < 10; i++) step();
    driver.setRightTriggerAxis(1);
    for (int i = 0; i < 40; i++) { drive.resetOdometry(zone); step(); }
    System.out.printf("BLOCK aim pinned: blocked=%s, now commanding %.1f deg/s%n", blockedCount() > count, commandedTurnDeg());
    org.junit.jupiter.api.Assertions.assertTrue(blockedCount() > count, "aim block detected");
    org.junit.jupiter.api.Assertions.assertEquals(0, commandedTurnDeg(), 1e-9, "aim stopped pushing");
    step();
    boolean aimingShown = edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getBoolean("Aim/Aiming", true);
    System.out.printf("BLOCK aim pinned: Aim/Aiming shows %s%n", aimingShown);
    org.junit.jupiter.api.Assertions.assertFalse(aimingShown, "aiming turns off");
    for (int i = 0; i < 25; i++) step();
    org.junit.jupiter.api.Assertions.assertFalse(
        edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getBoolean("Aim/Aiming", true), "stays off while the trigger is held");
    driver.setRightTriggerAxis(0); step(); step();
    driver.setRightTriggerAxis(1); step(); step();
    System.out.printf("BLOCK trigger pressed again: commanding %.1f deg/s%n", commandedTurnDeg());
    org.junit.jupiter.api.Assertions.assertTrue(Math.abs(commandedTurnDeg()) > 30, "aims again after re-pressing");
    driver.setRightTriggerAxis(0);
    for (int i = 0; i < 50; i++) step();
  }

  /** Auto aim from a standstill facing away from the hub (a big turn). */
  static void aimFromStandstill(double headingDeg) {
    cancelQuickTurn();
    drive.resetOdometry(new Pose2d(2.0, 0.8, Rotation2d.fromDegrees(headingDeg)));
    for (int i = 0; i < 10; i++) step();
    driver.setRightTriggerAxis(1);
    for (int i = 0; i < 60; i++) step();
    driver.setRightTriggerAxis(0);
    for (int i = 0; i < 5; i++) step();
  }

  /** Seconds from the start of a pinned quick turn until it's detected (-1 = never). */
  static double pinnedQuickTurnDetect() {
    cancelQuickTurn();
    double before = blockedCount();
    Pose2d pinned = new Pose2d(8, 4, Rotation2d.fromDegrees(10));
    drive.resetOdometry(pinned);
    for (int i = 0; i < 10; i++) step();
    driver.setPOV(180); step(); driver.setPOV(-1);
    for (int i = 0; i < 100; i++) {
      drive.resetOdometry(pinned);
      step();
      if (blockedCount() > before) return (i + 2) * 0.02 - Constants.QUICK_TURN_DOUBLE_PRESS_SECONDS;
    }
    return -1;
  }

  /**
   * Pinned against something (can't move or turn) while the driver drives at {@code stick}
   * (keyboard WASD is always full speed) and quick turns. Seconds from the start of the
   * turn until it's detected (-1 = never).
   */
  static double pinnedQuickTurnWhileDriving(double stick) {
    cancelQuickTurn();
    double before = blockedCount();
    Pose2d pinned = new Pose2d(8, 4, Rotation2d.fromDegrees(10));
    drive.resetOdometry(pinned);
    driver.setLeftY(-stick);
    for (int i = 0; i < 10; i++) { drive.resetOdometry(pinned); step(); }
    driver.setPOV(180); drive.resetOdometry(pinned); step(); driver.setPOV(-1);
    double detected = -1;
    for (int i = 0; i < 100; i++) {
      drive.resetOdometry(pinned);
      step();
      if (blockedCount() > before) { detected = (i + 2) * 0.02 - Constants.QUICK_TURN_DOUBLE_PRESS_SECONDS; break; }
    }
    driver.setLeftY(0);
    for (int i = 0; i < 25; i++) step();
    return detected;
  }

  /** Auto aim pinned while driving at {@code stick}: seconds until detected (-1 = never). */
  static double pinnedAimWhileDriving(double stick) {
    cancelQuickTurn();
    double before = blockedCount();
    Pose2d zone = new Pose2d(2.0, 0.8, Rotation2d.fromDegrees(-90)); // blue zone, facing away from the hub
    drive.resetOdometry(zone);
    driver.setLeftX(-stick);
    for (int i = 0; i < 10; i++) { drive.resetOdometry(zone); step(); }
    driver.setRightTriggerAxis(1);
    double detected = -1;
    for (int i = 0; i < 100; i++) {
      drive.resetOdometry(zone);
      step();
      if (blockedCount() > before) { detected = (i + 1) * 0.02; break; }
    }
    driver.setRightTriggerAxis(0); driver.setLeftX(0);
    for (int i = 0; i < 25; i++) step();
    return detected;
  }

  /** Quick turns while driving flat out with nothing in the way: false alarms. */
  static double quickTurnsWhileDriving(double stick) {
    double before = blockedCount();
    for (double[] c : new double[][] {{10, 0}, {80, 0}, {10, 1}, {-100, 1}}) {
      cancelQuickTurn();
      // Sideways across the blue alliance zone, where nothing is in the way (the middle of
      // the field has the hub).
      drive.resetOdometry(new Pose2d(2, 0.9, Rotation2d.fromDegrees(c[0])));
      for (int i = 0; i < 10; i++) step();
      driver.setLeftX(-stick); // field +y
      for (int i = 0; i < 60; i++) {
        driver.setPOV(i == 0 || (c[1] == 1 && i == 5) ? 180 : -1);
        step();
        if (Math.abs(drive.getSwerveDrive().getRobotVelocity().vxMetersPerSecond) < 0.05 && i > 30
            && Math.hypot(drive.getFieldVelocity().vxMetersPerSecond, drive.getFieldVelocity().vyMetersPerSecond) < 0.2)
          System.out.println("BLOCK warning: robot stopped moving in the clear lane at " + drive.getPose());
      }
      driver.setLeftX(0); driver.setPOV(-1);
      for (int i = 0; i < 25; i++) step();
    }
    return blockedCount() - before;
  }

  @Test
  void blockedWhileDrivingFullSpeed() throws Exception {
    setUp();
    // Keyboard driving is always full speed: pinned turns must still be caught.
    double qt = pinnedQuickTurnWhileDriving(1.0);
    double aim = pinnedAimWhileDriving(1.0);
    double qtHalf = pinnedQuickTurnWhileDriving(0.6);
    double falseAlarms = quickTurnsWhileDriving(1.0);
    double before = blockedCount();
    run(Constants.Aim.LOOKAHEAD_SECONDS, Constants.Aim.KP, Constants.Aim.KD, Constants.Aim.SPEED_CHANGE_SECONDS, 1.0, 1.2, false);
    driver.setRightTriggerAxis(0); driver.setLeftX(0);
    aimFromStandstill(-170);
    falseAlarms += blockedCount() - before;
    System.out.printf("BLOCK full-speed: pinned quick turn caught after %.2f s, pinned aim after %.2f s, 60%% stick quick turn %.2f s, false alarms %.0f%n",
        qt, aim, qtHalf, falseAlarms);
    org.junit.jupiter.api.Assertions.assertTrue(qt > 0 && qt < 0.6, "pinned quick turn caught while driving full speed: " + qt);
    org.junit.jupiter.api.Assertions.assertTrue(aim > 0 && aim < 0.6, "pinned aim caught while driving full speed: " + aim);
    org.junit.jupiter.api.Assertions.assertTrue(qtHalf > 0 && qtHalf < 0.6, "pinned quick turn caught at 60% stick: " + qtHalf);
    org.junit.jupiter.api.Assertions.assertEquals(0, falseAlarms, "no false alarms turning while driving full speed");
  }

  @Test
  void blockedSweep() throws Exception {
    org.junit.jupiter.api.Assumptions.assumeTrue(System.getenv("BLOCK_SWEEP") != null, "set BLOCK_SWEEP=1 to run");
    setUp();
    for (double tau : new double[] {0.05, 0.1, 0.15, 0.2}) {
      for (double secs : new double[] {0.06, 0.1, 0.15}) {
        for (double frac : new double[] {0.25, 0.4}) {
          double min = 30;
          container.blockedSeconds = secs; container.blockedFraction = frac; container.blockedMinDegPerSecond = min;
          container.blockedResponseSeconds = tau;
          double before = blockedCount();
          for (double[] c : new double[][] {{10, -90}, {80, 0}, {-44, -90}, {46, 0}}) quickTurn(c[0], false, c[1]);
          quickTurn(10, true, 90);
          quickTurn(80, true, 180);
          run(Constants.Aim.LOOKAHEAD_SECONDS, Constants.Aim.KP, Constants.Aim.KD, Constants.Aim.SPEED_CHANGE_SECONDS, 0.6, 1.2, false);
          run(Constants.Aim.LOOKAHEAD_SECONDS, Constants.Aim.KP, Constants.Aim.KD, Constants.Aim.SPEED_CHANGE_SECONDS, 1.0, 0.8, false);
          driver.setRightTriggerAxis(0); driver.setLeftX(0);
          aimFromStandstill(-90);
          aimFromStandstill(-170);
          double falseAlarms = blockedCount() - before;
          double detect = pinnedQuickTurnDetect();
          System.out.printf("BSWEEP response=%.2f secs=%.2f frac=%.2f  false alarms=%.0f  pinned detected after %.2f s%n",
              tau, secs, frac, falseAlarms, detect);
        }
      }
    }
  }

  @Test
  void blockedWhichScenario() throws Exception {
    org.junit.jupiter.api.Assumptions.assumeTrue(System.getenv("BLOCK_WHICH") != null, "set BLOCK_WHICH=1 to run");
    setUp();
    container.blockedSeconds = 0.1; container.blockedFraction = 0.25; container.blockedResponseSeconds = 0.1;
    String[] names = {"qt 10", "qt 80", "qt -44", "qt 46", "double 10", "double 80", "aim 0.6", "aim 1.0", "aim from -90", "aim from -170"};
    for (int k = 0; k < names.length; k++) {
      double b = blockedCount();
      switch (k) {
        case 0 -> quickTurn(10, false, -90);
        case 1 -> quickTurn(80, false, 0);
        case 2 -> quickTurn(-44, false, -90);
        case 3 -> quickTurn(46, false, 0);
        case 4 -> quickTurn(10, true, 90);
        case 5 -> quickTurn(80, true, 180);
        case 6 -> run(Constants.Aim.LOOKAHEAD_SECONDS, Constants.Aim.KP, Constants.Aim.KD, Constants.Aim.SPEED_CHANGE_SECONDS, 0.6, 1.2, false);
        case 7 -> run(Constants.Aim.LOOKAHEAD_SECONDS, Constants.Aim.KP, Constants.Aim.KD, Constants.Aim.SPEED_CHANGE_SECONDS, 1.0, 0.8, false);
        case 8 -> aimFromStandstill(-90);
        case 9 -> aimFromStandstill(-170);
      }
      driver.setRightTriggerAxis(0); driver.setLeftX(0);
      System.out.printf("BWHICH %-14s false alarms %.0f%n", names[k], blockedCount() - b);
    }
  }
}
