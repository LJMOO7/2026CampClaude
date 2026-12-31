// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.FieldObject2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.pathing.AutoStart;
import frc.robot.pathing.AvoidObstacles;
import frc.robot.pathing.RoutePath;
import frc.robot.simulation.AutoScenarios;
import frc.robot.subsystems.drive.BLinePaths;
import frc.robot.subsystems.drive.SwerveSubsystem;
import java.io.IOException;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkInput;

/** Owns auto selection, the steps of an auto and simulation scenario playback. */
final class Autonomous {
  private final SwerveSubsystem drivebase;
  private static final String NO_AUTO = "None";
  private static final String TEST_START_KEY = "Auto/Test Start Anywhere";
  private static final String LAST_AUTO_KEY = "Auto/Last Selected";
  private static final String KEEP_RUNNING_KEY = "Auto/Keep Running Scenarios";
  @AutoLog
  public static class AutoSelectionInputs {
    public String selectedAuto = NO_AUTO;
    public boolean testStartAnywhere;
  }

  private final AutoSelectionInputsAutoLogged autoInputs = new AutoSelectionInputsAutoLogged();
  private final SendableChooser<String> autoChooser;
  private final List<FieldObject2d> autoPaths = new ArrayList<>();
  /** Read before the robot is enabled, since reading files takes too long in the robot loop. */
  private final Map<String, AutoSequence> autos = new HashMap<>();

  Autonomous(SwerveSubsystem drivebase) {
    this.drivebase = drivebase;
    // Holds auto names, not commands: every start builds a fresh auto (see startAutoCommand).
    autoChooser = new SendableChooser<>();
    autoChooser.addOption(NO_AUTO, NO_AUTO);
    var autoNames = new ArrayList<String>();
    for (String name : AutoSequence.names()) {
      try {
        autos.put(name, AutoSequence.load(name));
        autoChooser.addOption(name, name);
        autoNames.add(name);
      } catch (IOException | RuntimeException e) {
        DriverStation.reportWarning("Left out auto " + name + ": " + e, false);
      }
    }
    // Fresh installations start on None. Restore a valid choice saved by the dashboard.
    String defaultAuto = AutoStart.rememberedAuto(
        SmartDashboard.getString(LAST_AUTO_KEY, NO_AUTO), autoNames, NO_AUTO, NO_AUTO);
    SmartDashboard.putString(LAST_AUTO_KEY, defaultAuto);
    SmartDashboard.setPersistent(LAST_AUTO_KEY);
    autoChooser.setDefaultOption(defaultAuto, defaultAuto);
    autoChooser.onChange(name -> {
      // Null when a dashboard asks for an auto that isn't on the robot, such as one since deleted.
      if (name == null) {
        DriverStation.reportWarning("The dashboard picked an auto that isn't on the robot: no auto will run", false);
        return;
      }
      SmartDashboard.putString(LAST_AUTO_KEY, name);
    });
    SmartDashboard.putData("Auto Chooser", autoChooser);
    // Persistent: the switch keeps its setting across restarts (saved in networktables.json). Safe to
    // leave on: it does nothing when FMS is attached.
    SmartDashboard.setDefaultBoolean(TEST_START_KEY, false);
    SmartDashboard.setPersistent(TEST_START_KEY);
    Logger.registerDashboardInput(new LoggedNetworkInput() {
      @Override
      public void periodic() {
        if (!Logger.hasReplaySource()) {
          String selection = autoChooser.getSelected();
          autoInputs.selectedAuto = selection == null ? NO_AUTO : selection;
          autoInputs.testStartAnywhere = SmartDashboard.getBoolean(TEST_START_KEY, false);
        }
        Logger.processInputs("Auto", autoInputs);
      }
    });
    SmartDashboard.putData("Auto/Run Auto From Here", Commands.either(
        startAutoCommand(),
        Commands.runOnce(() -> SmartDashboard.putString("Auto/Start Status",
            "Turn on Test Start Anywhere first (and not on the field).")),
        this::testStartEnabled).withName("Run Auto From Here"));
    SmartDashboard.putString("Auto/Start Status", "Waiting for the auto to start");
    if (drivebase.isPhysicsSimulation()) {
      SmartDashboard.putData("Auto/Run Scenarios", scenarioCommand());
      SmartDashboard.putString("Auto/Scenario", "Press Run Scenarios to watch the hard starts");
    }
  }

  /**
   * What Robot runs every time autonomous is enabled, so change the auto while disabled and it applies
   * at the next enable. It resets the pose to the auto's start if the auto's file says so
   * (reset_pose), then runs it (see {@link #startAutoCommand}).
   * <p>With Test Start Anywhere on it runs nothing: you drive the robot, then press Run Auto From Here
   * to start the auto from where it is.
   */
  public Command getAutonomousCommand() {
    if (testStartEnabled()) {
      SmartDashboard.putString("Auto/Start Status",
          "Test Start Anywhere is on: drive the robot, then press Run Auto From Here");
      return null;
    }
    return startAutoCommand();
  }

  /**
   * The test switch on the Autonomous tab; never counts on the field (FMS attached).
   */
  private boolean testStartEnabled() {
    boolean testing = Logger.hasReplaySource()
        ? autoInputs.testStartAnywhere : SmartDashboard.getBoolean(TEST_START_KEY, false);
    return !DriverStation.isFMSAttached() && testing;
  }

  /**
   * The chosen auto, started from wherever the robot is. Built when it starts (not before) so it knows
   * the alliance, and fresh each time since a command can't be reused after it has been put inside
   * another.
   * <p>If the robot is not on the start, BLine drives it straight to the path's first point, whatever is in
   * the way. In the sim, with Test Start Anywhere off, the robot is placed on the start as a person would;
   * with it on, the robot stays where it is.
   */
  Command startAutoCommand() {
    return Commands.defer(this::buildAuto, Set.of(drivebase))
        .finallyDo(() -> {
          drivebase.control().stopPathAutoAim();
          clearAutoPaths();
        }).withName("Auto");
  }

  private Command stepCommand(AutoSequence.Step step) {
    if (step instanceof AutoSequence.Drive path) return drivebase.followBLinePath(path.path());
    if (step instanceof AutoSequence.Wait wait) return Commands.waitSeconds(wait.seconds());
    // Auto Aim only turns the robot, and only while it is in the zone. A path keeps driving.
    boolean aim = ((AutoSequence.Event) step).name().equals("Auto Aim");
    return Commands.runOnce(aim ? drivebase.control()::aimDuringPath : drivebase.control()::stopPathAutoAim);
  }

  /** Each path gets its own line so the field widget never connects separate paths. */
  private void showAutoPaths(AutoSequence auto) {
    var field = drivebase.getSwerveDrive().field;
    for (var step : auto.paths()) {
      var line = field.getObject("Auto Path " + (autoPaths.size() + 1) + " Trajectory");
      line.setPoses(BLinePaths.points(step.path()).stream().map(point -> new Pose2d(point, Rotation2d.kZero)).toList());
      autoPaths.add(line);
    }
  }

  /** The auto called {@code name}, read again if it wasn't there when the robot started. */
  private AutoSequence auto(String name) throws IOException {
    var auto = autos.get(name);
    return auto != null ? auto : AutoSequence.load(name);
  }

  private void clearAutoPaths() {
    for (var path : autoPaths) {
      path.setPoses();
    }
    autoPaths.clear();
  }

  /**
   * The way the auto leaves its start (in the sim, scenarios may use another auto's).
   */
  private Rotation2d travelOf(String autoName) throws Exception {
    if (drivebase.isPhysicsSimulation() && AutoScenarios.goal != null) {
      return Rotation2d.fromDegrees(AutoScenarios.goal.travelDeg());
    }
    return BLinePaths.startTravel(auto(autoName).paths().get(0).path());
  }

  /**
   * Sim only: runs the hard situations from {@link AutoScenarios} one after another with the chosen
   * auto: puts the robot on each spot, starts the auto from there, and says how it went. Watch it on
   * the Field widget; results are in Auto/Scenario and Auto/Scenario Results.
   */
  Command scenarioCommand() {
    var fixedSpots = AutoScenarios.spots();
    int total = fixedSpots.size() + AutoScenarios.randomCount();
    // this pass's spots: the fixed ones, then new made-up ones each pass (filled in at the pass start)
    var spots = new java.util.ArrayList<AutoScenarios.Spot>(fixedSpots);
    for (int i = fixedSpots.size(); i < total; i++) {
      spots.add(new AutoScenarios.Spot("Random", 8, 4, 0));
    }
    var run = new AutoScenarios.Run();
    var lines = new java.util.ArrayList<String>();
    var report = new java.util.ArrayList<java.util.Map<String, Object>>();
    var reportFile = java.nio.file.Path.of("logs", "scenario-report", "data.json");
    boolean[] previousToggle = { false };
    int[] scenarioCycles = { 0 };
    int[] pass = { 0 };
    String[] currentLabel = { "" };
    boolean[] stop = { false };
    var controlFile = java.nio.file.Path.of("logs", "scenario-report", "control.json");
    var steps = new java.util.ArrayList<Command>();
    SmartDashboard.putBoolean(KEEP_RUNNING_KEY, SmartDashboard.getBoolean(KEEP_RUNNING_KEY, false));
    steps.add(Commands.runOnce(() -> {
      pass[0]++;
      AutoScenarios.goal = AutoScenarios.goalForPass(pass[0]);
      // Pass 1 is the chosen auto; later passes each use one of the made-up starts on the starting line.
      var testAutos = new java.util.ArrayList<String>();
      for (String n : AutoSequence.names()) {
        if (n.startsWith(AutoScenarios.TEST_AUTO_PREFIX)) {
          testAutos.add(n);
        }
      }
      java.util.Collections.sort(testAutos);
      AutoScenarios.autoOverride = AutoScenarios.forcedAuto() != null ? AutoScenarios.forcedAuto()
          : (pass[0] > 1 && !testAutos.isEmpty() && AutoScenarios.ROTATE_AUTOS)
              ? testAutos.get((pass[0] - 2) % testAutos.size())
              : null;
      var made = AutoScenarios.randomSpots(pass[0]);
      for (int k = 0; k < made.size(); k++) {
        spots.set(fixedSpots.size() + k, made.get(k));
      }
      lines.clear();
      report.clear();
      AutoScenarios.writeReport(reportFile, "Pass " + pass[0] + ": starting", report, null, total);
      if (pass[0] == 1) {
        previousToggle[0] = SmartDashboard.getBoolean(TEST_START_KEY, false);
      }
      SmartDashboard.putBoolean(TEST_START_KEY, true);
      SmartDashboard.putString("Auto/Scenario Results", "");
    }));
    for (int i = 0; i < total; i++) {
      final int index = i;
      steps.add(Commands.runOnce(() -> {
        var spot = spots.get(index);
        String label = (index + 1) + "/" + total + " " + spot.name();
        currentLabel[0] = label;
        SmartDashboard.putString("Auto/Scenario", label);
        try {
          String name = selectedAuto();
          Pose2d start = AutoScenarios.goal != null ? AutoScenarios.goal.pose() : startPoseOf(name);
          Rotation2d travel = travelOf(name);
          run.goalName = AutoScenarios.goal != null ? AutoScenarios.goal.name()
              : (AutoScenarios.autoOverride != null ? AutoScenarios.autoOverride : "the auto's start");
          drivebase.resetOdometry(AutoScenarios.pose(spot));
          drivebase.zeroSimVelocity();
          scenarioCycles[0] = 0;
          drivebase.control().headingWasReset();
          run.reset(start.getTranslation(), new Translation2d(1, 0).rotateBy(travel),
              AvoidObstacles.gap(AutoScenarios.pose(spot).getTranslation()));
          run.driveMeters = AutoScenarios.pose(spot).getTranslation().getDistance(start.getTranslation());
        } catch (Exception e) {
          DriverStation.reportWarning("Scenario setup failed: " + e, false);
        }
      }));
      steps.add(Commands.waitSeconds(0.6));
      steps.add(Commands.deadline(
          Commands.waitUntil(() -> run.arrived).withTimeout(AutoScenarios.MAX_SECONDS),
          Commands.defer(() -> AutoScenarios.goal == null ? startAutoCommand() : goalCommand(), Set.of(drivebase)),
          Commands.run(() -> {
            var p = drivebase.getPose();
            var v = drivebase.getFieldVelocity();
            run.sample(0.02, p.getTranslation(), new Translation2d(v.vxMetersPerSecond, v.vyMetersPerSecond),
                p.getRotation().getRadians(), drivebase.getLastCommandedSpeed(), drivebase.getLastAvoidChange());
            if (++scenarioCycles[0] % 10 == 0) { // live, for the report page
              AutoScenarios.writeReport(reportFile, "Pass " + pass[0] + ": " + currentLabel[0], report,
                  AutoScenarios.entry(spots.get(index), run, false), total);
            }
          })));
      steps.add(Commands.runOnce(() -> {
        var spot = spots.get(index);
        String line = run.summary(spot);
        lines.add(line);
        System.out.println("[Scenario] " + line);
        SmartDashboard.putString("Auto/Scenario Results", AutoScenarios.all(lines));
        report.add(AutoScenarios.entry(spot, run, true));
        AutoScenarios.writeReport(reportFile, "Pass " + pass[0] + ": " + currentLabel[0] + " done", report, null,
            total);
      }));
    }
    steps.add(Commands.runOnce(() -> {
      long bad = lines.stream().filter(l -> !l.contains(": OK ")).count();
      boolean again = AutoScenarios.keepRunning(controlFile, SmartDashboard.getBoolean(KEEP_RUNNING_KEY, false));
      stop[0] = !again;
      AutoScenarios.saveResults(java.nio.file.Path.of("logs", "scenario-report", "results"), pass[0], report);
      String done = "Pass " + pass[0] + " done: " + (lines.size() - bad) + " ok, " + bad
          + " not ok of " + lines.size() + (again ? " (running again)" : "");
      SmartDashboard.putString("Auto/Scenario", done);
      AutoScenarios.writeReport(reportFile, done, report, null, total);
    }));
    steps.add(Commands.waitSeconds(1.5)); // a moment to read the result before the next pass
    return Commands.sequence(steps.toArray(new Command[0]))
        .repeatedly()
        .until(() -> stop[0])
        .beforeStarting(() -> {
          pass[0] = 0;
          stop[0] = false;
        })
        .finallyDo(() -> {
          AutoScenarios.goal = null;
          AutoScenarios.autoOverride = null;
          SmartDashboard.putBoolean(TEST_START_KEY, previousToggle[0]);
        })
        .withName("Run Scenarios");
  }

  /**
   * Sim only: drives out of the scenario goal in a straight line, like an auto would.
   */
  private Command goalCommand() {
    Pose2d goal = AutoScenarios.goal.pose();
    var out = new Pose2d(goal.getTranslation().plus(new Translation2d(3.0, goal.getRotation())), goal.getRotation());
    var leave = new RoutePath(RoutePath.waypointsFromPoses(List.of(goal, out)), List.of(), List.of(),
        drivebase.startConstraints(), new RoutePath.End(0, goal.getRotation()));
    return drivebase.followPath(leave);
  }

  /**
   * The chosen auto (in the sim, scenario passes may use one of the made-up starts instead).
   */
  String selectedAuto() {
    if (drivebase.isPhysicsSimulation() && AutoScenarios.autoOverride != null) {
      return AutoScenarios.autoOverride;
    }
    String selection = Logger.hasReplaySource() ? autoInputs.selectedAuto : autoChooser.getSelected();
    return selection == null ? NO_AUTO : selection; // null: the dashboard asked for an auto that isn't here
  }

  private Pose2d startPoseOf(String name) throws IOException {
    return BLinePaths.startPose(auto(name).paths().get(0).path());
  }

  private Command buildAuto() {
    String name = selectedAuto();
    if (name == null || NO_AUTO.equals(name)) {
      SmartDashboard.putString("Auto/Start Status", "No auto selected");
      return Commands.none();
    }
    AutoSequence chosen;
    try {
      chosen = auto(name);
    } catch (IOException | RuntimeException e) {
      DriverStation.reportError("Couldn't read auto " + name + ": " + e, false);
      SmartDashboard.putString("Auto/Start Status", "Couldn't read " + name + " · stopped");
      return Commands.runOnce(() -> drivebase.drive(new ChassisSpeeds()), drivebase);
    }
    Command auto = Commands.deadline(
        Commands.sequence(chosen.steps().stream().map(this::stepCommand).toArray(Command[]::new)),
        Commands.run(drivebase.control()::aimBetweenPaths));
    showAutoPaths(chosen);
    if (chosen.paths().isEmpty()) {
      SmartDashboard.putString("Auto/Start Status", "Auto has no path: running it as is");
      return auto;
    }
    Pose2d start = BLinePaths.startPose(chosen.paths().get(0).path());
    // Test Start Anywhere on: nothing moves the robot's pose, not even an auto that resets it.
    boolean testing = testStartEnabled();
    // An auto with reset_pose says the robot is on its start, so the pose is set there. In the sim, with
    // the test switch off, the robot is also placed on the start as a person would.
    boolean resetsPose = chosen.resetsPose();
    if (!testing && (resetsPose || drivebase.isPhysicsSimulation())) {
      drivebase.resetOdometry(start);
      drivebase.zeroSimVelocity();
      drivebase.control().headingWasReset();
    }
    Pose2d now = drivebase.getPose();
    double meters = AutoStart.offsetMeters(now, start);
    double degrees = AutoStart.offsetDegrees(now, start);
    SmartDashboard.putNumber("Auto/Start Offset (m)", round(meters, 2));
    SmartDashboard.putNumber("Auto/Start Offset (deg)", round(degrees, 1));
    String off = String.format("%.2f m, %.0f deg off the start", meters, degrees);
    if (!testing && meters > Constants.AutoStart.MAX_CORRECTION_METERS) {
      SmartDashboard.putString("Auto/Start Status",
          off + ": too far, so the pose is probably wrong. Reset it to the start");
      drivebase.resetOdometry(start);
      drivebase.control().headingWasReset();
      return auto;
    }
    SmartDashboard.putString("Auto/Start Status", resetsPose && !testing
        ? "Pose set to the start, running" : off + ": running");
    return auto;
  }

  private static double round(double value, int decimals) {
    double scale = Math.pow(10, decimals);
    return Math.round(value * scale) / scale;
  }
}
