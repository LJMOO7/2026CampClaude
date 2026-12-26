package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;

import edu.wpi.first.math.MathUtil;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.drive.GainSearch;
import frc.robot.subsystems.drive.SwerveSubsystem;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.subsystems.drive.TurnSettings;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import swervelib.SwerveDrive;

/** Drives the real robot code in the physics sim: drive past the hub while aiming, then stop. */
class AimTuningTest {
  static RobotContainer container;
  private static TurnSettings turnSettings;
  static SwerveSubsystem drive;
  static SwerveDrive swerve;
  static XboxControllerSim driver;

  static void setUp() throws Exception {
    if (container != null) return;
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
    // Paused, time would stay at however long HAL took to start (different every run), and
    // the robot's timers would then fire a loop earlier or later from run to run. Start
    // from exactly 0. (Each test class runs in its own JVM: build.gradle forkEvery = 1.)
    SimHooks.restartTiming();
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.notifyNewData();
    container = new RobotContainer();
    turnSettings = container.drivebase().control().settings();
    drive = container.drivebase();
    swerve = drive.getSwerveDrive();
    driver = new XboxControllerSim(0);
    defaultAimMaxTurnRate = turnSettings.aimMaxTurnRate;
  }

  // Auto aim's max turn as the robot code starts with it (the robot's full turn speed).
  static double defaultAimMaxTurnRate;

  /**
   * After each test: everything the tests change goes back to how the robot code starts, so
   * no test depends on which ran before it. All tests share one robot (setUp builds it once).
   * Steps with Blue1 set, so followAllianceChange sees the alliance now and a later test's
   * resetOdometry isn't undone by a teleport to the corner, and for 0.5 s with the controls
   * released, so the robot is at rest (a test can end while it's still driving or turning).
   */
  @AfterEach
  void restoreDefaults() {
    if (container == null) return; // skipped before setUp
    driver.setLeftX(0); driver.setLeftY(0); driver.setRightX(0); driver.setRightY(0);
    driver.setLeftTriggerAxis(0); driver.setRightTriggerAxis(0); driver.setPOV(-1);
    driver.setAButton(false); driver.setBButton(false); driver.setXButton(false); driver.setYButton(false);
    driver.setStartButton(false); driver.setBackButton(false);
    drive.setPoseOnly(false);
    turnSettings.aimLookaheadSeconds = Constants.Aim.LOOKAHEAD_SECONDS;
    turnSettings.aimKp = Constants.Aim.KP;
    turnSettings.aimSpeedChangeSeconds = Constants.Aim.SPEED_CHANGE_SECONDS;
    turnSettings.aimKd = Constants.Aim.KD;
    turnSettings.aimMaxTurnRate = defaultAimMaxTurnRate;
    turnSettings.quickTurnKp = Constants.QUICK_TURN_KP;
    turnSettings.quickTurnKd = Constants.QUICK_TURN_KD;
    turnSettings.quickTurnDecel = Constants.QUICK_TURN_DECEL;
    turnSettings.quickTurnMinDegreesPerSecond = Constants.QUICK_TURN_MIN_DEGREES_PER_SECOND;
    turnSettings.quickTurnSettleDegrees = Constants.QUICK_TURN_SETTLE_DEGREES;
    turnSettings.quickTurnCoastSeconds = Constants.QUICK_TURN_COAST_SECONDS;
    turnSettings.blockedMinDegPerSecond = Constants.Blocked.MIN_TURN_DEG_PER_S;
    turnSettings.blockedFraction = Constants.Blocked.FRACTION;
    turnSettings.blockedSeconds = Constants.Blocked.SECONDS;
    turnSettings.blockedResponseSeconds = Constants.Blocked.RESPONSE_SECONDS;
    turnSettings.blockedSpeedChangeGap = Constants.Blocked.SPEED_CHANGE_GAP;
    turnSettings.blockedSpeedChangeAccel = Constants.Blocked.SPEED_CHANGE_ACCEL;
    drive.simFollowsRealPose = true;
    drive.simRampSeconds = 0;
    drive.setSimFriction(0);
    quickTol = Constants.QUICK_TURN_SETTLE_DEGREES;
    secondPressLoop = 5;
    secondPressPov = 180;
    DriverStationSim.setTest(false); // back to teleop (the tuning tests use Test mode)
    DriverStationSim.setEnabled(true);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    for (int i = 0; i < 25; i++) step();
  }

  static void step() {
    SimHooks.stepTiming(0.02);
    DriverStationSim.notifyNewData();
    DriverStation.refreshData();
    CommandScheduler.getInstance().run();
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

  /** Max |error vs the hub from where the robot is now| while moving, from the last run(). */
  static double maxNowError;

  /**
   * Returns {max |aim error| while moving (after 0.6 s, vs its own predicted aim point),
   * seconds after stopping until within 1.5 deg of the hub and staying there,
   * how far it swings past the hub after stopping (deg)}.
   */
  static double[] run(double lookahead, double kp, double kd, double coast, double stick, double moveSeconds,
      boolean print) {
    turnSettings.aimKd = kd;
    turnSettings.aimLookaheadSeconds = lookahead;
    turnSettings.aimKp = kp;
    turnSettings.aimSpeedChangeSeconds = coast;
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
    // Plain odometry, like the real robot: the sim's pose snap when the robot stops
    // (SwerveSubsystem.simFollowsRealPose) shows up here as a small extra correction.
    drive.simFollowsRealPose = false;
    try {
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
    } finally {
      drive.simFollowsRealPose = true;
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

  static void addFakeVision() {
    driver.setXButton(true); step();
    driver.setXButton(false); step();
  }

  /** Hold X long enough to remove all fake readings, then release. */
  static void clearFakeVision() {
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
    if (fakes) addFakeVision(); else { step(); step(); }
    for (int i = 0; i < 25; i++) step(); // past the double-click window
    Pose2d shifted = drive.getPose();
    driver.setLeftY(-0.5); driver.setRightX(0.4); // drive and turn
    for (int i = 0; i < 50; i++) step();
    driver.setLeftY(0); driver.setRightX(0);
    for (int i = 0; i < 25; i++) step();
    if (fakes) clearFakeVision(); else { for (int i = 0; i < (int) Math.ceil(Constants.FAKE_VISION_CLEAR_HOLD_SECONDS / 0.02) + 4; i++) step(); }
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
    addFakeVision();
    for (int i = 0; i < 25; i++) step();
    Pose2d moved = drive.getPose();
    // Two more taps: more fakes. Then hold X: all gone.
    addFakeVision();
    for (int i = 0; i < 25; i++) step();
    addFakeVision();
    for (int i = 0; i < 25; i++) step();
    Pose2d moved3 = drive.getPose();
    org.junit.jupiter.api.Assertions.assertTrue(drive.hasFakeVision(), "alert shows while fakes are in");
    clearFakeVision();
    step();
    org.junit.jupiter.api.Assertions.assertFalse(drive.hasFakeVision(), "alert gone after clearing");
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

  // "Settled" = within the quick turn's tuned settle band.
  static double quickTol = Constants.QUICK_TURN_SETTLE_DEGREES;
  // A quick turn stops once within QUICK_TURN_SETTLE_DEGREES, so it can end up to that far off
  // the field heading.
  static final double QUICK_LAND_DEGREES = Constants.QUICK_TURN_SETTLE_DEGREES;
  // The tuned quick-turn gains take about 1.0 s for a 100 deg turn; this leaves some margin.
  static final double QUICK_SETTLE_SECONDS = 1.3;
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
      org.junit.jupiter.api.Assertions.assertTrue(r[3] > 0 && r[3] < QUICK_SETTLE_SECONDS + Constants.QUICK_TURN_DOUBLE_PRESS_SECONDS, "settles within " + QUICK_SETTLE_SECONDS + " s after the double-press wait");
      org.junit.jupiter.api.Assertions.assertTrue(r[4] > -0.5, "never turns clockwise");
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
    for (int i = 0; i < 120; i++) step();
    double late = drive.getPose().getRotation().getDegrees();
    System.out.printf("QUICK press while turning, from 10 -> ended %.3f (want 180)%n", late);
    org.junit.jupiter.api.Assertions.assertEquals(0,
        Rotation2d.fromDegrees(late).minus(Rotation2d.fromDegrees(180)).getDegrees(), QUICK_LAND_DEGREES,
        "press while turning: one stop further");
    // Holding: pushed off by 10 degrees, it turns back.
    drive.resetOdometry(new Pose2d(8, 4, Rotation2d.fromDegrees(170)));
    for (int i = 0; i < 60; i++) step();
    double held = drive.getPose().getRotation().getDegrees();
    System.out.printf("QUICK holding 180, knocked to 170 -> back to %.3f%n", held);
    org.junit.jupiter.api.Assertions.assertEquals(0,
        Rotation2d.fromDegrees(held).minus(Rotation2d.fromDegrees(180)).getDegrees(), QUICK_LAND_DEGREES,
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

  /**
   * Disabling the robot forgets the quick turn, both partway through the turn and while a
   * press is still waiting out the double-press window. Enabling again with the sticks
   * centered must not turn the robot.
   */
  /** Times the turn command switched between holding still (0) and turning, over {@code loops} loops. */
  private static int holdSwitches(int loops, Runnable eachLoop) {
    int switches = 0;
    boolean turning = Math.abs(commandedTurnDeg()) > 1e-6;
    for (int i = 0; i < loops; i++) {
      eachLoop.run();
      step();
      boolean now = Math.abs(commandedTurnDeg()) > 1e-6;
      if (now != turning) switches++;
      turning = now;
    }
    return switches;
  }

  /** After a quick turn the robot holds still anywhere it is allowed to land: no twitching. */
  @Test
  void quickTurnHoldsStillWhereItLands() throws Exception {
    setUp();
    // On for the turn, off when it lands, and at most one small correction if it coasts past.
    for (boolean slow : new boolean[] {true, false}) {
      if (slow) drive.setSlowSpeed(); else drive.setFastSpeed();
      for (double start : new double[] {-10, 0, 44, 100, -80, -46}) {
        cancelQuickTurn();
        drive.resetOdometry(new Pose2d(8, 4, Rotation2d.fromDegrees(start)));
        for (int i = 0; i < 10; i++) step();
        driver.setPOV(180); step(); driver.setPOV(-1);
        int switches = holdSwitches(160, () -> {});
        double want = Math.round((start + 90) / 90) * 90;
        double off = Math.IEEEremainder(drive.getPose().getRotation().getDegrees() - want, 360);
        System.out.printf("QUICK TWITCH slow %s start %.0f: switched %d times, ended %.2f deg off%n", slow, start,
            switches, off);
        assertTrue(switches >= 2 && switches <= 4, "turns, then stays stopped, but switched " + switches + " times");
        assertEquals(0, off, QUICK_LAND_DEGREES, "lands on the field heading");
      }
    }
    // Holding 0 (from -46), resting a little off, as if the wheels can't make so small a turn.
    for (double off : new double[] {0.3, 0.6, 0.75, 0.95, -0.75}) {
      int switches = holdSwitches(50,
          () -> drive.resetOdometry(new Pose2d(8, 4, Rotation2d.fromDegrees(off))));
      System.out.printf("QUICK TWITCH resting %.2f deg off: switched %d times in 1 s%n", off, switches);
      assertEquals(0, switches, "holds still " + off + " deg off");
    }
    // Pushed further than the hold limit, it turns back, without twitching.
    for (double push : new double[] {2, -3, 5, -10, 20}) {
      drive.resetOdometry(new Pose2d(8, 4, Rotation2d.fromDegrees(push)));
      int switches = holdSwitches(75, () -> {});
      double off = drive.getPose().getRotation().getDegrees();
      System.out.printf("QUICK TWITCH pushed %.0f deg: switched %d times, ended %.2f deg off%n", push, switches, off);
      assertTrue(switches >= 2 && switches <= 4, "turns back once, but switched " + switches + " times");
      assertEquals(0, off, QUICK_LAND_DEGREES, "turns back after a push");
    }
  }

  /**
   * The real wheels lose some of what they're asked for to friction (SwerveSubsystem.setSimFriction),
   * so near the target the robot used to creep, or stop 1 to 2.5 degrees short. From easy-rolling
   * wheels to stiff ones, a quick turn gets there without a long crawl, a swing past or twitching.
   */
  @Test
  void quickTurnReachesTheTargetDespiteWheelFriction() throws Exception {
    setUp();
    drive.simRampSeconds = 0.25; // the real motors' ramp
    StringBuilder problems = new StringBuilder();
    for (double friction : new double[] {0, 0.1, 0.2, 0.25, 0.3}) {
      drive.setSimFriction(friction);
      for (double start : new double[] {-40, 0, 40}) {
        cancelQuickTurn();
        drive.resetOdometry(new Pose2d(8, 4, Rotation2d.fromDegrees(start)));
        for (int i = 0; i < 10; i++) step();
        double want = Math.round((start + 90) / 90) * 90;
        double seconds = 0, there = -1, past = 0, off = 0;
        int switches = 0;
        boolean turning = false;
        driver.setPOV(180); step(); driver.setPOV(-1);
        for (int i = 0; i < 150; i++) {
          step();
          boolean now = Math.abs(commandedTurnDeg()) > 1e-6;
          if (now != turning) switches++;
          turning = now;
          if (switches > 0) seconds += 0.02; // from when it starts turning, after the double-press wait
          off = Math.IEEEremainder(want - drive.getPose().getRotation().getDegrees(), 360);
          past = Math.max(past, -off);
          if (Math.abs(off) > QUICK_LAND_DEGREES + 0.1) there = -1; else if (there < 0) there = seconds;
        }
        String result = String.format("friction %.2f V, start %3.0f: there in %.2f s, %.2f deg past, ended %.2f deg off, switched %d times",
            friction, start, there, past, off, switches);
        System.out.println("QUICK FRICTION " + result);
        if (there < 0 || there > 1.7 || past > 1 || switches != 2) problems.append(result).append('\n');
      }
    }
    assertEquals("", problems.toString(), "slow, short, past or twitching");
  }

  /** One quick turn's result: {seconds from its first turn command until it stays there, most past (deg), end error (deg), starts and stops}. */
  private static double[] measureQuickTurn(double start, int direction, boolean twoStops, double spin, double stick) {
    driver.setLeftX(0);
    cancelQuickTurn();
    drive.resetOdometry(new Pose2d(8, 4, Rotation2d.fromDegrees(start)));
    for (int i = 0; i < 10; i++) step();
    driver.setLeftX(stick);
    driver.setRightX(spin);
    if (spin != 0 || stick != 0) for (int i = 0; i < 15; i++) step();
    driver.setRightX(0);
    if (spin != 0) step(); // the stick has to be let go before the press, or it cancels the turn
    double seconds = 0, there = -1, past = 0, off = 0, want = Double.NaN;
    int switches = 0;
    boolean turning = false;
    for (int i = 0; i < 170; i++) {
      boolean press = i == 0 || direction < 0 && i == 5 || twoStops && i == 20;
      driver.setPOV(press ? 180 : -1);
      step();
      if (i == 20) {
        if (spin == 0) want = Math.round((start + direction * 90) / 90) * 90 + (twoStops ? direction * 90 : 0);
      }
      boolean nowTurning = Math.abs(commandedTurnDeg()) > 1e-6;
      if (i > 12 && nowTurning != turning) switches++;
      turning = nowTurning;
      if (i > 12) seconds += 0.02;
      double heading = drive.getPose().getRotation().getDegrees();
      // Already spinning, the nearest stop depends on how far it got: whichever it ends at.
      double target = Double.isNaN(want) ? Math.round(heading / 90) * 90 : want;
      off = Math.IEEEremainder(target - heading, 360);
      if (i > 25 && Math.abs(off) < 45 && !Double.isNaN(want)) past = Math.max(past, -off * direction);
      if (Math.abs(off) > QUICK_LAND_DEGREES + 0.1) there = -1; else if (there < 0) there = seconds;
    }
    driver.setLeftX(0);
    return new double[] {there, past, off, switches};
  }

  /**
   * Short, long and half turns, both ways, from rest, already spinning and while driving, with the real
   * motors' ramp and up to 0.3 V of wheel friction. (At 0.35 V the push near the target can run out: one
   * 180 degree turn stopped 1.2 degrees off.) To compare other gains, run it with
   * QUICK_GAINS=8.5:1.4,10:1.8 (KP:KD) set: it prints each result, and checks only the gains in Constants.
   */
  @Test
  void quickTurnWorksFromAnyStart() throws Exception {
    setUp();
    drive.simRampSeconds = 0.25;
    String inUse = Constants.QUICK_TURN_KP + ":" + Constants.QUICK_TURN_KD;
    StringBuilder problems = new StringBuilder();
    for (String gains : System.getenv().getOrDefault("QUICK_GAINS", inUse).split(",")) {
      turnSettings.quickTurnKp = Double.parseDouble(gains.split(":")[0]);
      turnSettings.quickTurnKd = Double.parseDouble(gains.split(":")[1]);
      for (double friction : new double[] {0, 0.2, 0.3}) {
        drive.setSimFriction(friction);
        // {name, start heading, direction, two stops, right stick before the press, left stick during it}
        Object[][] cases = {{"46 deg", 44.0, 1, false, 0.0, 0.0}, {"90 deg", 0.0, 1, false, 0.0, 0.0},
            {"136 deg", -46.0, 1, false, 0.0, 0.0}, {"180 deg", 0.0, 1, true, 0.0, 0.0},
            {"90 deg clockwise", 0.0, -1, false, 0.0, 0.0}, {"136 deg clockwise", 46.0, -1, false, 0.0, 0.0},
            {"already turning that way", 0.0, 1, false, -0.6, 0.0}, {"turning the other way", 0.0, 1, false, 0.6, 0.0},
            {"while driving", 0.0, 1, false, 0.0, 0.4}};
        for (Object[] c : cases) {
          double[] r = measureQuickTurn((double) c[1], (int) c[2], (boolean) c[3], (double) c[4], (double) c[5]);
          String result = String.format("gains %s, friction %.2f V, %s: there in %.2f s, %.2f deg past, ended %.2f deg off, switched %.0f times",
              gains, friction, c[0], r[0], r[1], r[2], r[3]);
          System.out.println("QUICK START " + result);
          // 4 switches: it stopped right at the edge of the band and made one small correction.
          if (gains.equals(inUse) && (r[0] < 0 || r[0] > 2.2 || r[1] > 1 || r[3] > 4)) problems.append(result).append('\n');
        }
      }
    }
    assertEquals("", problems.toString(), "slow, short, past or twitching");
  }

  @Test
  void disablingForgetsTheQuickTurn() throws Exception {
    setUp();
    int windowLoops = (int) Math.round(Constants.QUICK_TURN_DOUBLE_PRESS_SECONDS / 0.02);
    try {
      // {loops after the press before disabling}: mid-turn, then still inside the window.
      for (int loops : new int[] {windowLoops + 3, 2}) {
        driver.setLeftX(0); driver.setLeftY(0); driver.setRightX(0); driver.setRightTriggerAxis(0); driver.setPOV(-1);
        cancelQuickTurn();
        // From -40 the quick turn goes to 90: a 130 degree turn, so it is still turning
        // a few loops after it starts.
        drive.resetOdometry(new Pose2d(8, 4, Rotation2d.fromDegrees(-40)));
        for (int i = 0; i < 10; i++) step();
        driver.setPOV(180); step(); driver.setPOV(-1);
        for (int i = 0; i < loops; i++) step();
        double atDisable = drive.getPose().getRotation().getDegrees();
        DriverStationSim.setEnabled(false);
        // 1 s, well past the double-press window. (The sim keeps running the wheels at their
        // last speeds while disabled, so the sim robot keeps spinning; a real robot's motors
        // stop. So this checks the turn the drive is told to make, not the heading.)
        for (int i = 0; i < 50; i++) step();
        // The speeds last sent to the swerve drive (YAGSL telemetry). It still holds the
        // last command from before disabling until the drive command runs again.
        Object beforeEnable = swervelib.telemetry.SwerveDriveTelemetry.desiredChassisSpeedsObj;
        DriverStationSim.setEnabled(true);
        double mostCommanded = 0;
        int commands = 0;
        for (int i = 0; i < 100; i++) {
          step();
          var sent = swervelib.telemetry.SwerveDriveTelemetry.desiredChassisSpeedsObj;
          if (sent == beforeEnable) continue; // nothing new sent yet
          commands++;
          mostCommanded = Math.max(mostCommanded, Math.abs(Math.toDegrees(sent.omegaRadiansPerSecond)));
        }
        System.out.printf("DISABLE %d loops after the press: heading %.1f at disable; most turn commanded in the 2 s after enabling %.2f deg/s%n",
            loops, atDisable, mostCommanded);
        assertTrue(Math.abs(Rotation2d.fromDegrees(atDisable).minus(Rotation2d.fromDegrees(90)).getDegrees()) > 30,
            "test setup: still far from the target when disabled");
        assertTrue(commands > 90, "the drive command runs again after enabling: " + commands + " loops");
        assertEquals(0, mostCommanded, 1e-9, "no turn commanded after enabling with the sticks centered");
      }
    } finally {
      DriverStationSim.setEnabled(true);
      step();
    }
  }



  static double blockedCount() {
    return edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getNumber("Drive/Turn Blocked Count", 0);
  }

  /** Commanded turn rate the drive is getting right now (deg/s). */
  static double commandedTurnDeg() {
    return Math.toDegrees(container.drivebase().control().requestedTurnRate());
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
        java.util.Arrays.stream(warnings).anyMatch(w -> w.startsWith("Turn Stopped")), "turn-blocked alert shown");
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

  /** Whether the Elastic Alerts tile shows the turn-blocked warning right now. */
  static boolean turnBlockedAlertShown() {
    edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.updateValues(); // the robot loop does this
    String[] warnings = edu.wpi.first.networktables.NetworkTableInstance.getDefault()
        .getTable("SmartDashboard").getSubTable("Alerts").getEntry("warnings").getStringArray(new String[0]);
    return java.util.Arrays.stream(warnings).anyMatch(w -> w.startsWith("Turn Stopped"));
  }

  /** The turn-blocked alert stays up 5 s after a blocked turn is stopped, so it can be read, then goes away. */
  @Test
  void turnBlockedAlertStaysUpFiveSeconds() throws Exception {
    setUp();
    cancelQuickTurn();
    double before = blockedCount();
    // Quick turn pinned in place (something in the way), as in blockedTurnStops.
    Pose2d pinned = new Pose2d(8, 4, Rotation2d.fromDegrees(10));
    drive.resetOdometry(pinned);
    for (int i = 0; i < 10; i++) step();
    driver.setPOV(180); step(); driver.setPOV(-1);
    for (int i = 0; i < 100 && blockedCount() <= before; i++) {
      drive.resetOdometry(pinned); // can't turn
      step();
    }
    assertTrue(blockedCount() > before, "blocked turn detected");
    // Detected during this loop; the alert is updated at the start of each loop.
    for (int i = 0; i < 245; i++) step(); // 4.9 s later
    assertTrue(turnBlockedAlertShown(), "alert still shown 4.9 s after the turn was stopped");
    for (int i = 0; i < 10; i++) step(); // 5.1 s later
    assertFalse(turnBlockedAlertShown(), "alert gone 5.1 s after the turn was stopped");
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

  // From the last aimZigzag: lowest and highest y reached, and the least room left between
  // the robot and the hub or side walls (meters; below 0 it touched something).
  static double minY, maxY, clearance;

  /**
   * Auto aim held while driving side to side across the blue alliance zone at {@code stick},
   * snapping the stick from one way to the other every {@code legSeconds}. Returns how
   * many times the blocked-turn safety went off (nothing is in the way: all false alarms;
   * x = 1.2 would touch the tower at the middle of the alliance wall).
   */
  static double aimZigzag(double x, double stick, double legSeconds, boolean print) {
    cancelQuickTurn();
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    step(); // let the alliance change go through before setting the pose (followAllianceChange)
    drive.resetOdometry(new Pose2d(x, 4.0, Rotation2d.fromDegrees(30)));
    for (int i = 0; i < 10; i++) step();
    double before = blockedCount();
    driver.setRightTriggerAxis(1);
    for (int i = 0; i < 25; i++) step(); // aim first
    int legSteps = (int) Math.round(legSeconds / 0.02);
    minY = 99; maxY = -99; clearance = 99;
    for (int leg = 0; leg < 8; leg++) {
      double dir = leg % 2 == 0 ? 1 : -1; // +1 = field +y
      driver.setLeftX(-dir * stick);
      int steps = leg == 0 ? legSteps / 2 : legSteps; // start in the middle of the lane
      for (int i = 0; i < steps; i++) {
        step();
        minY = Math.min(minY, drive.getPose().getY()); maxY = Math.max(maxY, drive.getPose().getY());
        // Room between the robot (0.6 m from center to a corner) and the hub (a 1.2 m square)
        // or the side walls: below 0 it touched something.
        var sim = drive.getSwerveDrive().getMapleSimDrive().get().getSimulatedDriveTrainPose().getTranslation();
        double dx = Math.max(0, Math.abs(sim.getX() - Constants.Field.BLUE_HUB.getX()) - 0.6);
        double dy = Math.max(0, Math.abs(sim.getY() - Constants.Field.BLUE_HUB.getY()) - 0.6);
        clearance = Math.min(clearance, Math.min(Math.hypot(dx, dy), Math.min(sim.getY(), 8.07 - sim.getY())) - 0.6);
        if (print) {
          System.out.printf("ZZ x=%.2f hdg=%6.1f simX=%.2f simY=%.2f ", drive.getPose().getX(), drive.getPose().getRotation().getDegrees(),
              drive.getSwerveDrive().getMapleSimDrive().get().getSimulatedDriveTrainPose().getX(),
              drive.getSwerveDrive().getMapleSimDrive().get().getSimulatedDriveTrainPose().getY());
          System.out.printf("ZZ leg=%d t=%.2f y=%.2f vy=%5.2f cmd=%7.1f expect=%7.1f actual=%7.1f blocked=%.0f%n", leg, i * 0.02,
              drive.getPose().getY(), drive.getFieldVelocity().vyMetersPerSecond, Math.toDegrees(drive.control().requestedTurnRate()),
              Math.toDegrees(drive.control().expectedTurnRate()),
              Math.toDegrees(drive.getSwerveDrive().getRobotVelocity().omegaRadiansPerSecond), blockedCount() - before);
        }
      }
    }
    driver.setLeftX(0); driver.setRightTriggerAxis(0);
    for (int i = 0; i < 25; i++) step();
    return blockedCount() - before;
  }

  /**
   * Plain odometry (not following the sim pose) stays close to where the sim robot really is through hard
   * reversals, spinning, and bumping a wall (SwerveSubsystem.SimPigeon2). With YAGSL's
   * generic sim gyro, bumps alone shifted the heading 3 to 11 degrees.
   */
  @Test
  void estimatedPoseStaysOnTheSimRobot() throws Exception {
    setUp();
    drive.simFollowsRealPose = false; // measure plain odometry with the sim gyro
    try {
    double[][] drive_ = {{0,-1,0},{0,1,0},{0,1,0},{0,-1,0},{-1,0,0},{1,0,0},{1,0,0},{-1,0,0},
        {0.7,-0.7,0},{-0.7,0.7,0},{-0.7,0.7,0},{0.7,-0.7,0}};
    double[][] spin = {{0,0,1},{0,0,-1},{0,0,1},{0,0,-1},{0,-1,1},{0,1,-1},{-1,0,1},{1,0,-1}};
    // Left into the side wall, push, turn while pushing, then back out.
    double[][] wall = {{-1,0,0},{-1,0,0},{-1,0,0},{-1,0,0},{-1,0,0},{-1,0,1},{-1,0,-1},
        {1,0,0},{1,0,0},{1,0,0},{1,0,0},{1,0,0}};
    for (double[][] legs : new double[][][] {drive_, spin, wall}) {
      String name = legs == drive_ ? "reversals" : legs == spin ? "spinning" : "wall";
      double pos = 0, hdg = 0;
      for (int rep = 0; rep < 3; rep++) {
        driver.setLeftX(0); driver.setLeftY(0); driver.setRightX(0); driver.setRightTriggerAxis(0);
        for (int i = 0; i < 40; i++) step();
        Pose2d start = new Pose2d(8.27, 4.03, Rotation2d.kZero);
        swerve.resetOdometry(start);
        drive.resetOdometry(start);
        for (int i = 0; i < 10; i++) step();
        for (double[] l : legs) {
          driver.setLeftX(l[0]); driver.setLeftY(l[1]); driver.setRightX(l[2]);
          for (int i = 0; i < 25; i++) step();
        }
        driver.setLeftX(0); driver.setLeftY(0); driver.setRightX(0);
        for (int i = 0; i < 40; i++) step();
        Pose2d est = drive.getPose(), truth = swerve.getSimulationDriveTrainPose().orElseThrow();
        pos = Math.max(pos, est.getTranslation().getDistance(truth.getTranslation()));
        hdg = Math.max(hdg, Math.abs(est.getRotation().minus(truth.getRotation()).getDegrees()));
      }
      System.out.printf("POSE %s: estimate off by up to %.3f m, %.2f deg%n", name, pos, hdg);
      org.junit.jupiter.api.Assertions.assertTrue(pos < 0.15, name + ": position stays close");
      org.junit.jupiter.api.Assertions.assertTrue(hdg < 2.5, name + ": heading stays close");
    }
    } finally {
      drive.simFollowsRealPose = true;
    }
  }


  /** Red driver stick for a field velocity (fraction of max speed). */
  static void redStick(double vx, double vy) {
    driver.setLeftY(MathUtil.clamp(vx, -1, 1));
    driver.setLeftX(MathUtil.clamp(vy, -1, 1));
  }

  /**
   * Drives around the red half for {@code seconds} like a driver on the keyboard (full
   * stick, sudden changes, turning, bumping things), then drives to the middle of the red
   * zone on the hub's line by watching the real sim robot (like watching the dashboard),
   * and holds auto aim. Returns {how far the real robot points off the hub (deg), how far
   * the code's position is off (m), its heading (deg)}.
   */
  static double[] driveAroundThenAim(long seed, double seconds) {
    DriverStationSim.setAllianceStationId(AllianceStationID.Red1);
    java.util.Random rnd = new java.util.Random(seed);
    driver.setLeftX(0); driver.setLeftY(0); driver.setRightX(0); driver.setRightTriggerAxis(0);
    for (int i = 0; i < 25; i++) step();
    drive.resetOdometry(new Pose2d(14.54, 4.0345, Rotation2d.fromDegrees(180)));
    for (int i = 0; i < 10; i++) step();
    double vx = 0, vy = 0, w = 0;
    int legLeft = 0;
    for (int i = 0; i < seconds * 50; i++) {
      Pose2d t = swerve.getSimulationDriveTrainPose().orElseThrow();
      if (legLeft-- <= 0) {
        legLeft = 10 + rnd.nextInt(40);
        int dir = rnd.nextInt(9);
        vx = dir == 8 ? 0 : Math.round(Math.cos(dir * Math.PI / 4));
        vy = dir == 8 ? 0 : Math.round(Math.sin(dir * Math.PI / 4));
        w = rnd.nextInt(3) - 1;
        // Head back when near the edge of the red half.
        if (t.getX() < 10.0) vx = 1;
        if (t.getY() < 1.2) vy = 1;
        if (t.getY() > 6.9) vy = -1;
      }
      redStick(vx, vy);
      driver.setRightX(w * 0.8);
      step();
    }
    driver.setRightX(0);
    // Drive to the target by eye (real pose), slowing near each waypoint. Straight at it can
    // catch on the hub's ramps, and a straight leg in x can push into the red trench wall
    // or the tower. So route around the hub (x 11.3-12.5, y 3.4-4.6), the red trench wall
    // (x 11.2-12.6, y 1.3-1.6) and the tower (x 15.4-15.5, y 3.7-4.9): out of the trench
    // along x, then to a clear lane (y 2.5 or 5.6), along it to x = 14.54, then to the target.
    Translation2d target = new Translation2d(14.54, 4.0345);
    Translation2d p0 = swerve.getSimulationDriveTrainPose().orElseThrow().getTranslation();
    double laneY = p0.getY() < 4.0345 ? 2.5 : 5.6;
    java.util.List<Translation2d> wps = new java.util.ArrayList<>();
    // Both red trench walls are solid in the sim. Leave the trench before turning in.
    if ((p0.getY() < 1.3 || p0.getY() > 6.79) && p0.getX() > 10.7 && p0.getX() < 13.1) {
      wps.add(new Translation2d(13.4, p0.getY()));
    }
    wps.add(null); // (current x, lane)
    wps.add(new Translation2d(14.54, laneY));
    wps.add(target);
    int phase = 0;
    for (int i = 0; i < 1500; i++) {
      Translation2d at = swerve.getSimulationDriveTrainPose().orElseThrow().getTranslation();
      Translation2d goal = wps.get(phase) == null ? new Translation2d(at.getX(), laneY) : wps.get(phase);
      Translation2d d = goal.minus(at);
      var v = swerve.getMapleSimDrive().orElseThrow().getDriveTrainSimulatedChassisSpeedsFieldRelative();
      if (phase < wps.size() - 1 && d.getNorm() < 0.05) { phase++; continue; }
      if (phase == wps.size() - 1 && d.getNorm() < 0.03 && Math.hypot(v.vxMetersPerSecond, v.vyMetersPerSecond) < 0.05) break;
      double k = Math.min(1, d.getNorm() * 1.2) / Math.max(d.getNorm(), 1e-9);
      redStick(Math.max(Math.abs(d.getX() * k), 0.12) * Math.signum(d.getX()) * (Math.abs(d.getX()) > 0.01 ? 1 : 0),
               Math.max(Math.abs(d.getY() * k), 0.12) * Math.signum(d.getY()) * (Math.abs(d.getY()) > 0.01 ? 1 : 0));
      step();
    }
    redStick(0, 0);
    Translation2d homed = swerve.getSimulationDriveTrainPose().orElseThrow().getTranslation();
    assertTrue(homed.getDistance(target) < 0.1, String.format(
        "seed %d: driving to the middle of the zone stopped at (%.2f, %.2f), %.2f m from the target (%.2f, %.2f), "
            + "after starting from (%.2f, %.2f) with waypoint %d of %d next: stuck on something?",
        seed, homed.getX(), homed.getY(), homed.getDistance(target), target.getX(), target.getY(),
        p0.getX(), p0.getY(), phase + 1, wps.size()));
    for (int i = 0; i < 25; i++) step();
    driver.setRightTriggerAxis(1);
    for (int i = 0; i < 150; i++) step();
    driver.setRightTriggerAxis(0);
    Pose2d est = drive.getPose(), truth = swerve.getSimulationDriveTrainPose().orElseThrow();
    Translation2d hub = Constants.Field.RED_HUB;
    double off = hub.minus(truth.getTranslation()).getAngle().minus(truth.getRotation()).getDegrees();
    return new double[] {off, est.getTranslation().getDistance(truth.getTranslation()),
        est.getRotation().minus(truth.getRotation()).getDegrees(), truth.getX(), truth.getY()};
  }

  /**
   * Drive around the red half for a minute (bumping things), drive to the middle of the
   * red zone by watching the real sim robot, and hold auto aim: the real robot points at
   * the hub. Plain odometry ended 0.5 to 1 m off here (SwerveSubsystem.simFollowsRealPose).
   */
  @Test
  void aimIsCenteredAfterDrivingAround() throws Exception {
    setUp();
    try {
      for (long seed = 1; seed <= 4; seed++) {
        double[] r = driveAroundThenAim(seed, 60);
        System.out.printf("AROUND seed %d: real robot at (%.2f,%.2f) points %.2f deg off the hub; code pose off %.3f m, %.2f deg%n",
            seed, r[3], r[4], r[0], r[1], r[2]);
        org.junit.jupiter.api.Assertions.assertTrue(Math.hypot(r[3] - 14.54, r[4] - 4.0345) < 0.1,
            String.format("seed %d: reached the middle of the zone (ended at %.2f, %.2f)", seed, r[3], r[4]));
        org.junit.jupiter.api.Assertions.assertTrue(r[1] < 0.01, "code's position is on the sim robot");
        org.junit.jupiter.api.Assertions.assertTrue(Math.abs(r[0]) < 1, "real robot points at the hub");
      }
    } finally {
      DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
      step();
    }
  }

  /**
   * Tap A: heading zeroed, position kept. Hold A: also moves to your alliance's origin
   * corner (blue: next to the field's (0, 0); red: the diagonally opposite corner).
   */
  @Test
  void holdingATeleportsIntoYourAllianceCorner() throws Exception {
    setUp();
    try {
    for (AllianceStationID station : new AllianceStationID[] {AllianceStationID.Blue1, AllianceStationID.Red1}) {
      DriverStationSim.setAllianceStationId(station);
      boolean red = station == AllianceStationID.Red1;
      driver.setLeftX(0); driver.setLeftY(0); driver.setRightX(0); driver.setRightTriggerAxis(0);
      for (int i = 0; i < 25; i++) step();
      drive.resetOdometry(new Pose2d(6, 2, Rotation2d.fromDegrees(30)));
      for (int i = 0; i < 10; i++) step();
      driver.setAButton(true); step();
      driver.setAButton(false); step();
      for (int i = 0; i < 40; i++) step();
      Pose2d tapped = drive.getPose();
      org.junit.jupiter.api.Assertions.assertEquals(6, tapped.getX(), 0.05, "tap keeps the position");
      org.junit.jupiter.api.Assertions.assertEquals(red ? 180 : 0, Math.abs(tapped.getRotation().getDegrees()), 0.5, "tap zeroes the heading");
      org.junit.jupiter.api.Assertions.assertEquals(red ? 180 : 0,
          Math.abs(swerve.getSimulationDriveTrainPose().orElseThrow().getRotation().getDegrees()), 0.5,
          "sim: the robot itself turns to face away from the wall");
      driver.setAButton(true);
      for (int i = 0; i < (int) Math.ceil(Constants.RESET_POSE_HOLD_SECONDS / 0.02) + 3; i++) step();
      driver.setAButton(false); step();
      for (int i = 0; i < 25; i++) step(); // let the physics settle against the walls
      Pose2d held = drive.getPose();
      Pose2d real = swerve.getSimulationDriveTrainPose().orElseThrow();
      System.out.println("HOLD A " + station + ": tap " + tapped + "  hold " + held + "  sim robot " + real);
      // Tucked into your origin corner: blue (0, 0), red the diagonally opposite one.
      double halfLength = Constants.ROBOT_LENGTH_WITH_BUMPERS / 2, halfWidth = Constants.ROBOT_WIDTH_WITH_BUMPERS / 2;
      double x = red ? Constants.Field.LENGTH - halfLength : halfLength;
      double y = red ? Constants.Field.WIDTH - halfWidth : halfWidth;
      org.junit.jupiter.api.Assertions.assertEquals(x, held.getX(), 0.05, "x in your corner");
      org.junit.jupiter.api.Assertions.assertEquals(y, held.getY(), 0.05, "y in your corner");
      org.junit.jupiter.api.Assertions.assertEquals(red ? 180 : 0, Math.abs(held.getRotation().getDegrees()), 0.5, "facing away from your wall");
      org.junit.jupiter.api.Assertions.assertEquals(0, real.getTranslation().getDistance(held.getTranslation()), 0.02, "the sim robot teleported there");
      // Driving afterwards: the code's position moves as far as the sim robot does.
      Pose2d realBefore = swerve.getSimulationDriveTrainPose().orElseThrow();
      driver.setLeftY(-0.5);
      for (int i = 0; i < 25; i++) step();
      driver.setLeftY(0);
      for (int i = 0; i < 40; i++) step();
      double realMoved = swerve.getSimulationDriveTrainPose().orElseThrow().getTranslation().getDistance(realBefore.getTranslation());
      double codeMoved = drive.getPose().getTranslation().getDistance(held.getTranslation());
      System.out.printf("HOLD A then drive: sim robot moved %.3f m, code %.3f m%n", realMoved, codeMoved);
      org.junit.jupiter.api.Assertions.assertTrue(realMoved > 0.5, "it drove");
      org.junit.jupiter.api.Assertions.assertEquals(realMoved, codeMoved, 0.03, "code's position follows the sim robot from the corner");
    }
    } finally {
      driver.setAButton(false); driver.setLeftY(0);
      DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
      step();
    }
  }

  @Test
  void changingAllianceInTheSimTeleportsToThatCorner() throws Exception {
    setUp();
    double half = Constants.ROBOT_LENGTH_WITH_BUMPERS / 2;
    try {
      DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
      for (int i = 0; i < 10; i++) step();
      for (AllianceStationID station : new AllianceStationID[] {AllianceStationID.Red1, AllianceStationID.Blue2}) {
        drive.resetOdometry(new Pose2d(6, 2, Rotation2d.fromDegrees(30)));
        for (int i = 0; i < 10; i++) step();
        DriverStationSim.setAllianceStationId(station);
        for (int i = 0; i < 25; i++) step();
        boolean red = station == AllianceStationID.Red1;
        Pose2d real = swerve.getSimulationDriveTrainPose().orElseThrow();
        org.junit.jupiter.api.Assertions.assertEquals(red ? Constants.Field.LENGTH - half : half, real.getX(), 0.05);
        org.junit.jupiter.api.Assertions.assertEquals(red ? Constants.Field.WIDTH - half : half, real.getY(), 0.05);
        org.junit.jupiter.api.Assertions.assertEquals(0, real.getTranslation().getDistance(drive.getPose().getTranslation()), 0.02);
      }
      // Another station on the same alliance leaves the robot where it is.
      drive.resetOdometry(new Pose2d(6, 2, Rotation2d.kZero));
      DriverStationSim.setAllianceStationId(AllianceStationID.Blue3);
      for (int i = 0; i < 25; i++) step();
      org.junit.jupiter.api.Assertions.assertEquals(6, drive.getPose().getX(), 0.05);
    } finally {
      DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    }
  }

  @Test
  void aFreshSimStartsInYourAllianceCorner() throws Exception {
    setUp();
    try {
      for (AllianceStationID station : new AllianceStationID[] {AllianceStationID.Blue1, AllianceStationID.Red1}) {
        drive.resetOdometry(new Pose2d(16, 4, Rotation2d.k180deg)); // where the sim spawns: the red tower
        container.drivebase().alignment().forgetAllianceForTest(); // as if the sim had just started
        DriverStationSim.setAllianceStationId(station);
        for (int i = 0; i < 25; i++) step();
        boolean red = station == AllianceStationID.Red1;
        double half = Constants.ROBOT_LENGTH_WITH_BUMPERS / 2;
        Pose2d real = swerve.getSimulationDriveTrainPose().orElseThrow();
        org.junit.jupiter.api.Assertions.assertEquals(red ? Constants.Field.LENGTH - half : half, real.getX(), 0.05, station + " x");
        org.junit.jupiter.api.Assertions.assertEquals(red ? Constants.Field.WIDTH - half : half, real.getY(), 0.05, station + " y");
        org.junit.jupiter.api.Assertions.assertEquals(red ? 180 : 0, Math.abs(real.getRotation().getDegrees()), 0.5);
      }
    } finally {
      DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    }
  }

  /**
   * Real robot (its version of followAllianceChange, called directly): when the alliance
   * first becomes known or changes while disabled, the heading is zeroed for that alliance
   * like tapping A, and the position is kept. Never while enabled.
   */
  @Test
  void realRobotZeroesTheHeadingWhenTheAllianceIsKnownWhileDisabled() throws Exception {
    setUp();
    try {
      // {station, forget the alliance first (as if the robot code had just started)}
      Object[][] cases = {{AllianceStationID.Blue1, true}, {AllianceStationID.Red1, false}, {AllianceStationID.Blue2, false}};
      for (Object[] c : cases) {
        AllianceStationID station = (AllianceStationID) c[0];
        boolean red = station == AllianceStationID.Red1;
        DriverStationSim.setEnabled(true);
        driver.setLeftX(0); driver.setLeftY(0); driver.setRightX(0); driver.setRightTriggerAxis(0); driver.setPOV(-1);
        for (int i = 0; i < 25; i++) step();
        drive.resetOdometry(new Pose2d(6, 2, Rotation2d.fromDegrees(30)));
        for (int i = 0; i < 10; i++) step();
        DriverStationSim.setEnabled(false);
        step();
        if ((boolean) c[1]) container.drivebase().alignment().forgetAllianceForTest();
        // No step between setting the alliance and the call: the sim's version (bound to
        // the loop) would otherwise act on it first.
        DriverStationSim.setAllianceStationId(station);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
        container.drivebase().alignment().followAllianceChange(false);
        Pose2d after = drive.getPose();
        System.out.println("REAL ALLIANCE " + station + " while disabled: " + after);
        assertEquals(red ? 180 : 0, Math.abs(after.getRotation().getDegrees()), 0.5, station + ": heading zeroed for the alliance");
        assertEquals(6, after.getX(), 0.05, station + ": position kept (x)");
        assertEquals(2, after.getY(), 0.05, station + ": position kept (y)");
      }
      // Enabled: a change only gets noted. The heading stays, then and after disabling.
      DriverStationSim.setEnabled(true);
      for (int i = 0; i < 5; i++) step();
      drive.resetOdometry(new Pose2d(6, 2, Rotation2d.fromDegrees(30)));
      for (int i = 0; i < 5; i++) step();
      DriverStationSim.setAllianceStationId(AllianceStationID.Red1);
      DriverStationSim.notifyNewData();
      DriverStation.refreshData();
      container.drivebase().alignment().followAllianceChange(false);
      assertEquals(30, drive.getPose().getRotation().getDegrees(), 0.5, "enabled: heading not touched");
      DriverStationSim.setEnabled(false);
      step();
      container.drivebase().alignment().followAllianceChange(false);
      assertEquals(30, drive.getPose().getRotation().getDegrees(), 0.5, "no zero later for a change made while enabled");
    } finally {
      DriverStationSim.setEnabled(true);
      DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
      step();
    }
  }

  /** Sim: disabling while a stick is held stops the robot, like the real robot's motors. */
  @Test
  void disablingWhileDrivingStopsTheSimRobot() throws Exception {
    setUp();
    try {
      drive.resetOdometry(new Pose2d(8.27, 2.0, Rotation2d.kZero));
      for (int i = 0; i < 10; i++) step();
      driver.setLeftY(-0.8); driver.setRightX(0.6);
      for (int i = 0; i < 40; i++) step();
      var moving = swerve.getMapleSimDrive().orElseThrow().getDriveTrainSimulatedChassisSpeedsFieldRelative();
      org.junit.jupiter.api.Assertions.assertTrue(Math.hypot(moving.vxMetersPerSecond, moving.vyMetersPerSecond) > 1, "driving");
      DriverStationSim.setEnabled(false); // stick still held
      for (int i = 0; i < 50; i++) step();
      var v = swerve.getMapleSimDrive().orElseThrow().getDriveTrainSimulatedChassisSpeedsFieldRelative();
      System.out.printf("DISABLE stop: %.3f m/s, %.1f deg/s%n", Math.hypot(v.vxMetersPerSecond, v.vyMetersPerSecond), Math.toDegrees(v.omegaRadiansPerSecond));
      org.junit.jupiter.api.Assertions.assertTrue(Math.hypot(v.vxMetersPerSecond, v.vyMetersPerSecond) < 0.05, "stopped driving");
      org.junit.jupiter.api.Assertions.assertTrue(Math.abs(Math.toDegrees(v.omegaRadiansPerSecond)) < 3, "stopped turning");
    } finally {
      driver.setLeftY(0); driver.setRightX(0);
      DriverStationSim.setEnabled(true);
      for (int i = 0; i < 10; i++) step();
    }
  }


  @Test
  void aimWhileZigzaggingAcrossTheZoneHasNoFalseAlarms() throws Exception {
    setUp();
    double total = 0;
    try {
      // 0 = the sim as is; 0.25 = like the real robot, motors ramp over 0.25 s.
      for (double ramp : new double[] {0, 0.25}) {
        drive.simRampSeconds = ramp;
        // {x, leg seconds}. Aiming while driving sideways drifts the robot toward the hub, so
        // lanes nearer the hub only get short legs.
        for (double[] lane : new double[][] {{1.9, 0.35}, {1.9, 0.8}, {1.9, 1.1}, {2.4, 0.35}, {2.4, 0.8}}) {
          for (double stick : new double[] {1.0, 0.6}) {
            double x = lane[0], leg = lane[1];
            if (ramp > 0 && leg > 1) continue; // drifts into the hub
            {
              double n = aimZigzag(x, stick, leg, false);
              System.out.printf("ZIGZAG ramp=%.2f x=%.1f stick=%.1f leg=%.2f s  y %.1f..%.1f  room %.2f m  false alarms=%.0f%n",
                  ramp, x, stick, leg, minY, maxY, clearance, n);
              org.junit.jupiter.api.Assertions.assertTrue(clearance > 0, "lane stays clear of the hub and walls");
              total += n;
            }
          }
        }
      }
    } finally {
      drive.simRampSeconds = 0;
    }
    org.junit.jupiter.api.Assertions.assertEquals(0, total, "no false alarms aiming while changing direction");
  }

  /** In Zone (blue): on once any part is in, stays on until 10 cm out; aiming matches it. */
  @Test
  void inZoneHoldsUntilTenCentimetersOut() throws Exception {
    setUp();
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    driver.setLeftX(0); driver.setLeftY(0); driver.setRightTriggerAxis(0);
    for (int i = 0; i < 10; i++) step();
    // Find x0, where the robot is right at the line (depth 0) at this y.
    double x0 = 4.4;
    for (int k = 0; k < 6; k++) {
      drive.resetOdometry(new Pose2d(x0, 1.0, Rotation2d.fromDegrees(90)));
      step();
      x0 += edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getNumber("Aim/Into Zone (m)", 0);
    }
    double[][] steps = {{-0.5, 0}, {0.05, 1}, {-0.05, 1}, {-0.08, 1}, {-0.13, 0}, {-0.05, 0}, {0.02, 1}};
    for (double[] st : steps) {
      drive.resetOdometry(new Pose2d(x0 - st[0], 1.0, Rotation2d.fromDegrees(90)));
      step(); step();
      boolean in = edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getBoolean("Aim/In Zone", false);
      assertEquals(st[1] == 1, in, "depth " + st[0] + " m");
    }
    // Aiming agrees with the tile: in at -0.05 after being in, out at -0.05 after being out.
    drive.resetOdometry(new Pose2d(x0 - 0.05, 1.0, Rotation2d.fromDegrees(90))); step(); step();
    driver.setRightTriggerAxis(1); step(); step();
    assertTrue(edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getBoolean("Aim/Aiming", false), "aims when In Zone is on");
    drive.resetOdometry(new Pose2d(x0 + 0.05, 1.0, Rotation2d.fromDegrees(90))); step(); step();
    assertTrue(edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getBoolean("Aim/Aiming", false), "keeps aiming 5 cm out");
    driver.setRightTriggerAxis(0);
    for (int i = 0; i < 10; i++) step();
  }



  /**
   * In Test mode (tuning only runs there), presses a Tuning button and steps until it
   * finishes (or maxSeconds). Returns the status.
   */
  static String tune(edu.wpi.first.wpilibj2.command.Command button, double maxSeconds) {
    DriverStationSim.setTest(true);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    driver.setLeftX(0); driver.setLeftY(0); driver.setRightX(0); driver.setRightTriggerAxis(0); driver.setPOV(-1);
    for (int i = 0; i < 25; i++) step();
    drive.resetOdometry(new Pose2d(2.0, 2.0, Rotation2d.kZero)); // clear of the hub and walls
    for (int i = 0; i < 10; i++) step();
    CommandScheduler.getInstance().schedule(button);
    for (int i = 0; i < maxSeconds / 0.02 && button.isScheduled(); i++) step();
    return edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getString("Tuning/Status", "");
  }

  @Test
  void tuneButtonsStartLowAndTuneKpAndKd() throws Exception {
    setUp();
    try {
      String aim = tune(container.coordinator.tuneAutoAim, 120);
      System.out.println("TUNE AIM " + aim);
      assertTrue(aim.contains("done"), aim);
      assertTrue(turnSettings.aimKp > GainSearch.START_KP, "aim KP raised: " + turnSettings.aimKp);
      assertTrue(turnSettings.aimKd > 0, "aim KD tuned: " + turnSettings.aimKd);
      String quick = tune(container.coordinator.tuneQuickTurn, 120);
      System.out.println("TUNE QUICK " + quick);
      assertTrue(quick.contains("done"), quick);
      assertTrue(turnSettings.quickTurnKp > GainSearch.START_KP, "quick KP raised: " + turnSettings.quickTurnKp);
      assertTrue(turnSettings.quickTurnKd > 0, "quick KD tuned: " + turnSettings.quickTurnKd);
    } finally {
      turnSettings.aimKp = Constants.Aim.KP; turnSettings.aimKd = Constants.Aim.KD;
      turnSettings.quickTurnKp = Constants.QUICK_TURN_KP; turnSettings.quickTurnKd = Constants.QUICK_TURN_KD;
    }
  }

  @Test
  void tuneAutoAimFacesAwayThenAimsAtTheHubOnTheDashboard() throws Exception {
    setUp();
    DriverStationSim.setTest(true); // tuning only runs in Test mode
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    driver.setLeftX(0); driver.setLeftY(0); driver.setRightX(0); driver.setRightTriggerAxis(0); driver.setPOV(-1);
    for (int i = 0; i < 25; i++) step();
    drive.resetOdometry(new Pose2d(2.0, 2.0, Rotation2d.kZero));
    for (int i = 0; i < 10; i++) step();
    CommandScheduler.getInstance().schedule(container.coordinator.tuneAutoAim);
    boolean aimingOnTarget = false, facedAway = false, aimingOffTarget = false;
    for (int i = 0; i < 120 / 0.02 && container.coordinator.tuneAutoAim.isScheduled(); i++) {
      step();
      boolean aiming = edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getBoolean("Aim/Aiming", false);
      boolean onTarget = edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getBoolean("Aim/On Target", false);
      double err = Math.abs(edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getNumber("Aim/Error (deg)", 0));
      if (!aiming && err > 160) facedAway = true;
      if (aiming && err > 90) aimingOffTarget = true;
      if (aiming && onTarget) aimingOnTarget = true;
    }
    step(); step(); // the Aim tiles update at the start of each loop
    String status = edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getString("Tuning/Status", "");
    System.out.println("TUNE AIM AT HUB " + status);
    try {
      assertTrue(status.contains("done"), status);
      assertTrue(facedAway, "turned to face away from the hub");
      assertTrue(aimingOffTarget, "Aiming shown while turning back toward the hub");
      assertTrue(aimingOnTarget, "On Target turned green while aiming");
      assertFalse(edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getBoolean("Aim/Aiming", true), "not Aiming after");
      assertTrue(Math.abs(errorDeg()) < 5, "ends facing the hub: " + errorDeg());
    } finally {
      turnSettings.aimKp = Constants.Aim.KP; turnSettings.aimKd = Constants.Aim.KD;
    }
  }

  @Test
  void movingAStickStopsTuningAndPutsTheGainsBack() throws Exception {
    setUp();
    tune(container.coordinator.tuneAutoAim, 1.5); // part way in
    assertTrue(container.coordinator.tuneAutoAim.isScheduled(), "still tuning");
    driver.setLeftY(0.5);
    for (int i = 0; i < 3; i++) step();
    driver.setLeftY(0);
    String status = edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getString("Tuning/Status", "");
    assertFalse(container.coordinator.tuneAutoAim.isScheduled(), "stopped");
    assertTrue(status.contains("stopped") && status.contains("stick"), status);
    assertEquals(Constants.Aim.KP, turnSettings.aimKp, 1e-9);
    assertEquals(Constants.Aim.KD, turnSettings.aimKd, 1e-9);
    for (int i = 0; i < 25; i++) step();
  }

  @Test
  void tunePressOutsideTestModeDoesNothing() throws Exception {
    setUp();
    DriverStationSim.setTest(false); // teleop
    for (int i = 0; i < 10; i++) step();
    drive.resetOdometry(new Pose2d(2.0, 2.0, Rotation2d.kZero));
    for (int i = 0; i < 25; i++) step();
    for (var button : new edu.wpi.first.wpilibj2.command.Command[] {container.coordinator.tuneAutoAim, container.coordinator.tuneQuickTurn}) {
      Pose2d before = drive.getPose();
      CommandScheduler.getInstance().schedule(button);
      double mostTurn = 0, mostSpeed = 0;
      for (int i = 0; i < 100; i++) {
        step();
        var v = swerve.getRobotVelocity();
        mostTurn = Math.max(mostTurn, Math.abs(Math.toDegrees(v.omegaRadiansPerSecond)));
        mostSpeed = Math.max(mostSpeed, Math.hypot(v.vxMetersPerSecond, v.vyMetersPerSecond));
      }
      String status = edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getString("Tuning/Status", "");
      assertFalse(button.isScheduled(), "not running");
      assertTrue(status.contains("only works in Test mode"), status);
      assertEquals(Constants.Aim.KP, turnSettings.aimKp, 1e-9);
      assertEquals(Constants.QUICK_TURN_KP, turnSettings.quickTurnKp, 1e-9);
      assertTrue(mostTurn < 2 && mostSpeed < 0.05, "didn't move: " + mostTurn + " deg/s, " + mostSpeed + " m/s");
      assertEquals(0, drive.getPose().getRotation().minus(before.getRotation()).getDegrees(), 1.0, "same heading");
      assertTrue(drive.getPose().getTranslation().getDistance(before.getTranslation()) < 0.02, "same place");
      assertEquals(drive.getDefaultCommand(), drive.getCurrentCommand(), "sticks still drive");
    }
  }

  @Test
  void operatorStickStopsTuning() throws Exception {
    setUp();
    var operator = new XboxControllerSim(1);
    try {
      tune(container.coordinator.tuneQuickTurn, 1.5); // part way in
      assertTrue(container.coordinator.tuneQuickTurn.isScheduled(), "still tuning");
      operator.setRightX(0.5);
      for (int i = 0; i < 3; i++) step();
      String status = edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getString("Tuning/Status", "");
      assertFalse(container.coordinator.tuneQuickTurn.isScheduled(), "stopped");
      assertTrue(status.contains("stopped") && status.contains("operator"), status);
      assertEquals(Constants.QUICK_TURN_KP, turnSettings.quickTurnKp, 1e-9);
      assertEquals(Constants.QUICK_TURN_KD, turnSettings.quickTurnKd, 1e-9);
    } finally {
      operator.setRightX(0);
      for (int i = 0; i < 25; i++) step();
    }
  }

  @Test
  void slowModeCapsAutoAimAndQuickTurn() throws Exception {
    setUp();
    drive.setSlowSpeed();
    try {
      double limitDeg = Math.toDegrees(swerve.getMaximumChassisAngularVelocity());
      assertTrue(limitDeg < Math.toDegrees(defaultAimMaxTurnRate) * 0.5, "slow mode lowers the turn limit: " + limitDeg);
      // Quick turn: never asks for more than the slow-mode limit, still lands on the heading.
      double mostQuick = 0;
      driver.setLeftX(0); driver.setLeftY(0); driver.setRightX(0); driver.setRightTriggerAxis(0); driver.setPOV(-1);
      cancelQuickTurn();
      drive.resetOdometry(new Pose2d(8, 4, Rotation2d.fromDegrees(-80)));
      for (int i = 0; i < 10; i++) step();
      for (int i = 0; i < 150; i++) {
        driver.setPOV(i == 0 ? 180 : -1);
        step();
        mostQuick = Math.max(mostQuick, Math.abs(Math.toDegrees(drive.control().requestedTurnRate())));
      }
      System.out.printf("SLOW limit %.1f deg/s, quick turn asked at most %.1f, ended %.2f%n", limitDeg, mostQuick,
          drive.getPose().getRotation().getDegrees());
      assertTrue(mostQuick > limitDeg * 0.9, "quick turn uses the slow-mode limit: " + mostQuick);
      assertTrue(mostQuick <= limitDeg + 1e-6, "quick turn capped: " + mostQuick);
      assertEquals(0, drive.getPose().getRotation().getDegrees(), QUICK_LAND_DEGREES, "quick turn lands on 0");
      // Auto aim from facing well away from the hub.
      cancelQuickTurn();
      drive.resetOdometry(new Pose2d(2.0, 0.8, Rotation2d.kZero));
      for (int i = 0; i < 5; i++) step();
      drive.resetOdometry(new Pose2d(2.0, 0.8, Rotation2d.fromDegrees(errorDeg() + 150)));
      for (int i = 0; i < 10; i++) step();
      double mostAim = 0;
      driver.setRightTriggerAxis(1);
      for (int i = 0; i < 150; i++) {
        step();
        mostAim = Math.max(mostAim, Math.abs(Math.toDegrees(drive.control().requestedTurnRate())));
      }
      System.out.printf("SLOW auto aim asked at most %.1f deg/s, error %.2f deg%n", mostAim, errorDeg());
      assertTrue(mostAim > limitDeg * 0.9, "auto aim uses the slow-mode limit: " + mostAim);
      assertTrue(mostAim <= limitDeg + 1e-6, "auto aim capped: " + mostAim);
      assertTrue(Math.abs(errorDeg()) < 2, "auto aim settles on the hub: " + errorDeg());
    } finally {
      driver.setRightTriggerAxis(0);
      drive.setFastSpeed();
    }
  }

  /** The whole robot program drives the LED strip on its PWM port, with the right color per state. */
  @Test
  void robotProgramDrivesTheLedStrip() throws Exception {
    setUp();
    var strip = edu.wpi.first.wpilibj.simulation.AddressableLEDSim.createForChannel(Constants.LEDs.PWM_PORT);
    assertTrue(strip.getInitialized(), "LED strip on PWM " + Constants.LEDs.PWM_PORT + " opened by the robot program");
    assertTrue(strip.getRunning());
    assertEquals(Constants.LEDs.LENGTH, strip.getLength());
    for (int port = 0; port < 10; port++) { // roboRIO PWM ports 0-9
      if (port == Constants.LEDs.PWM_PORT) continue;
      assertFalse(new edu.wpi.first.wpilibj.simulation.PWMSim(port).getInitialized(),
          "only the LED strip uses PWM (port " + port + ")");
    }
    double b = Constants.LEDs.BRIGHTNESS;
    for (int i = 0; i < 5; i++) step();
    var shown = container.coordinator.leds.activeState();
    assertEquals(frc.robot.subsystems.leds.LEDEffect.GREEN, container.coordinator.leds.sentPattern(), "teleop enabled (state " + shown + ")");
    assertEquals(b, container.coordinator.leds.ledColor(0).green, 0.01, "teleop enabled: green on the strip");
    assertEquals(0, container.coordinator.leds.ledColor(0).red, 0.01);
    DriverStationSim.setEnabled(false);
    for (int i = 0; i < 5; i++) step();
    assertEquals(frc.robot.subsystems.leds.LEDEffect.RED, container.coordinator.leds.sentPattern(),
        "disabled: red (the roboRIO keeps sending LED data while disabled)");
    assertEquals(b, container.coordinator.leds.ledColor(0).red, 0.01);
    DriverStationSim.setEnabled(true);
    for (int i = 0; i < 5; i++) step();
    assertEquals(frc.robot.subsystems.leds.LEDEffect.GREEN, container.coordinator.leds.sentPattern());
  }

  static void pressBack() {
    driver.setBackButton(true); step(); driver.setBackButton(false); step();
  }

  /**
   * Back toggles pose-only driving. In the sim it drives with the same physics as normal
   * driving (wheels turn, the sim robot drives); only the real robot keeps its wheels stopped.
   */
  @Test
  void backTogglesPoseOnlyDriving() throws Exception {
    setUp();
    // Start in front of the blue hub and drive straight through it.
    drive.resetOdometry(new Pose2d(3.0, Constants.Field.BLUE_HUB.getY(), Rotation2d.kZero));
    for (int i = 0; i < 25; i++) step();
    pressBack();
    assertTrue(drive.isPoseOnly(), "Back turns pose-only driving on");
    assertFalse(drive.poseOnlyStopsWheels(), "the sim drives the wheels (real physics)");
    driver.setLeftY(-1); // forward (field +x on blue), toward the hub
    double maxWheel = 0, maxGap = 0;
    for (int i = 0; i < 60; i++) {
      step();
      for (var state : swerve.getStates()) maxWheel = Math.max(maxWheel, Math.abs(state.speedMetersPerSecond));
      maxGap = Math.max(maxGap, swerve.getSimulationDriveTrainPose().orElseThrow().getTranslation()
          .getDistance(drive.getPose().getTranslation()));
    }
    driver.setLeftY(0);
    for (int i = 0; i < 10; i++) step();
    Pose2d end = drive.getPose();
    System.out.printf("POSE ONLY through the hub: ended at x=%.2f, wheels %.2f m/s, sim gap %.3f m%n", end.getX(), maxWheel, maxGap);
    assertTrue(maxWheel > 2, "wheels drove it (physics, not a teleport): " + maxWheel);
    assertTrue(end.getX() > Constants.Field.BLUE_HUB.getX() + 1.0, "drove through the hub: x=" + end.getX());
    assertTrue(maxGap < 0.1, "position follows the sim robot: " + maxGap);
    pressBack();
    assertFalse(drive.isPoseOnly(), "Back again turns it off");
    driver.setLeftY(-0.5);
    for (int i = 0; i < 25; i++) step();
    driver.setLeftY(0);
    for (int i = 0; i < 30; i++) step();
    assertTrue(drive.getPose().getX() > end.getX() + 0.3, "drives normally again afterwards");
  }

}
