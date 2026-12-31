// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.FieldObject2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.drive.ActionCommand;
import frc.robot.subsystems.drive.BLinePaths;
import frc.robot.subsystems.drive.DriveAction;
import frc.robot.subsystems.drive.SwerveSubsystem;
import frc.robot.util.DashboardButton;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Collection;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkInput;

/** Owns auto selection, the steps of an auto and the pose it starts from. */
final class Autonomous {
  private final SwerveSubsystem drivebase;
  private static final String NO_AUTO = "None";
  private static final String TEST_START_KEY = "Auto/Test Start Anywhere";
  private static final String LAST_AUTO_KEY = "Auto/Last Selected";
  @AutoLog
  public static class AutoSelectionInputs {
    public String selectedAuto = NO_AUTO;
    public boolean testStartAnywhere;
  }

  /** Sim only: the auto a test runs instead of the chosen one. */
  static String autoOverride;

  private final AutoSelectionInputsAutoLogged autoInputs = new AutoSelectionInputsAutoLogged();
  private final SendableChooser<String> autoChooser;
  private final List<FieldObject2d> autoPaths = new ArrayList<>();
  /** Read before the robot is enabled, since reading files takes too long in the robot loop. */
  private final Map<String, AutoSequence> autos = new HashMap<>();

  Autonomous(SwerveSubsystem drivebase) {
    this.drivebase = drivebase;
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
    String defaultAuto = rememberedAuto(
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
    var fromHere = new ActionCommand(drivebase, new Auto("Run Auto From Here", true));
    SmartDashboard.putData("Auto/Run Auto From Here", new DashboardButton(fromHere.getName(), false,
        fromHere::isScheduled, () -> CommandScheduler.getInstance().schedule(fromHere), fromHere::cancel));
    SmartDashboard.putString("Auto/Start Status", "Waiting for the auto to start");
  }

  /**
   * What Robot runs every time autonomous is enabled, so change the auto while disabled and it applies
   * at the next enable. It resets the pose to the auto's start if the auto's file says so
   * (reset_pose), then runs it (see {@link Auto}).
   * <p>With Test Start Anywhere on it runs nothing: you drive the robot, then press Run Auto From Here
   * to start the auto from where it is.
   */
  DriveAction autonomousAction() {
    if (testStartEnabled()) {
      SmartDashboard.putString("Auto/Start Status",
          "Test Start Anywhere is on: drive the robot, then press Run Auto From Here");
      return null;
    }
    return start();
  }

  /**
   * The test switch on the Autonomous tab; never counts on the field (FMS attached).
   */
  private boolean testStartEnabled() {
    boolean testing = Logger.hasReplaySource()
        ? autoInputs.testStartAnywhere : SmartDashboard.getBoolean(TEST_START_KEY, false);
    return !DriverStation.isFMSAttached() && testing;
  }

  /** The chosen auto, from wherever the robot is. */
  DriveAction start() {
    return new Auto("Auto", false);
  }

  /**
   * Runs the chosen auto's steps in turn. It reads the choice when it starts (not before) so it knows the
   * alliance. A step that finishes starts the next one in the same loop, which first updates a loop later.
   * <p>If the robot is not on the start, BLine drives it straight to the path's first point, whatever is in
   * the way. In the sim, with Test Start Anywhere off, the robot is placed on the start as a person would;
   * with it on, the robot stays where it is.
   */
  private final class Auto implements DriveAction {
    private final String name;
    private final boolean needsTestStart;
    private final Timer waited = new Timer();
    private List<AutoSequence.Step> steps = List.of();
    private int index;
    private DriveAction path; // while a Drive step runs

    /** @param needsTestStart only explains itself unless Test Start Anywhere is on */
    Auto(String name, boolean needsTestStart) {
      this.name = name;
      this.needsTestStart = needsTestStart;
    }

    @Override
    public String name() {
      return name;
    }

    @Override
    public void start() {
      index = 0;
      steps = List.of();
      if (needsTestStart && !testStartEnabled()) {
        SmartDashboard.putString("Auto/Start Status", "Turn on Test Start Anywhere first (and not on the field).");
        return;
      }
      steps = prepare();
      startStep();
    }

    @Override
    public void update() {
      if (!done()) {
        if (path != null) path.update();
        if (stepDone()) {
          endPath(false);
          index++;
          startStep();
        }
      }
      drivebase.control().aimBetweenPaths();
    }

    @Override
    public boolean done() {
      return index == steps.size();
    }

    @Override
    public void end(boolean interrupted) {
      endPath(interrupted);
      drivebase.control().stopPathAutoAim();
      clearAutoPaths();
    }

    private void startStep() {
      if (done()) return;
      var step = steps.get(index);
      if (step instanceof AutoSequence.Drive drive) {
        path = drivebase.followBLinePath(drive.path());
        path.start();
      } else if (step instanceof AutoSequence.Wait) {
        waited.restart();
      } else if (((AutoSequence.Event) step).name().equals("Auto Aim")) {
        // Auto Aim only turns the robot, and only while it is in the zone. A path keeps driving.
        drivebase.control().aimDuringPath();
      } else {
        drivebase.control().stopPathAutoAim();
      }
    }

    private boolean stepDone() {
      if (path != null) return path.done();
      return !(steps.get(index) instanceof AutoSequence.Wait wait) || waited.hasElapsed(wait.seconds());
    }

    private void endPath(boolean interrupted) {
      if (path != null) path.end(interrupted);
      path = null;
    }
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
   * The chosen auto (simulator tests may pick another).
   */
  String selectedAuto() {
    if (drivebase.isPhysicsSimulation() && autoOverride != null) {
      return autoOverride;
    }
    String selection = Logger.hasReplaySource() ? autoInputs.selectedAuto : autoChooser.getSelected();
    return selection == null ? NO_AUTO : selection; // null: the dashboard asked for an auto that isn't here
  }

  /** Shows the chosen auto, sets the pose to its start if it should, and returns its steps. */
  private List<AutoSequence.Step> prepare() {
    String name = selectedAuto();
    if (name == null || NO_AUTO.equals(name)) {
      SmartDashboard.putString("Auto/Start Status", "No auto selected");
      return List.of();
    }
    AutoSequence chosen;
    try {
      chosen = auto(name);
    } catch (IOException | RuntimeException e) {
      DriverStation.reportError("Couldn't read auto " + name + ": " + e, false);
      SmartDashboard.putString("Auto/Start Status", "Couldn't read " + name + " · stopped");
      drivebase.drive(new ChassisSpeeds());
      return List.of();
    }
    showAutoPaths(chosen);
    if (chosen.paths().isEmpty()) {
      SmartDashboard.putString("Auto/Start Status", "Auto has no path: running it as is");
      return chosen.steps();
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
    double meters = offsetMeters(now, start);
    double degrees = offsetDegrees(now, start);
    SmartDashboard.putNumber("Auto/Start Offset (m)", round(meters, 2));
    SmartDashboard.putNumber("Auto/Start Offset (deg)", round(degrees, 1));
    String off = String.format("%.2f m, %.0f deg off the start", meters, degrees);
    if (!testing && meters > Constants.AutoStart.MAX_CORRECTION_METERS) {
      SmartDashboard.putString("Auto/Start Status",
          off + ": too far, so the pose is probably wrong. Reset it to the start");
      drivebase.resetOdometry(start);
      drivebase.control().headingWasReset();
      return chosen.steps();
    }
    SmartDashboard.putString("Auto/Start Status", resetsPose && !testing
        ? "Pose set to the start, running" : off + ": running");
    return chosen.steps();
  }

  /** Meters between the two poses. */
  static double offsetMeters(Pose2d current, Pose2d start) {
    return current.getTranslation().getDistance(start.getTranslation());
  }

  /** Degrees (0 to 180) between the two headings. */
  static double offsetDegrees(Pose2d current, Pose2d start) {
    return Math.abs(MathUtil.inputModulus(
        current.getRotation().minus(start.getRotation()).getDegrees(), -180, 180));
  }

  /**
   * The auto to start with: the one remembered from the last pick if it still exists (or is the
   * "none" choice), otherwise the fallback.
   */
  static String rememberedAuto(String remembered, Collection<String> existing,
      String none, String fallback) {
    if (remembered != null && (remembered.equals(none) || existing.contains(remembered))) {
      return remembered;
    }
    return fallback;
  }

  private static double round(double value, int decimals) {
    double scale = Math.pow(10, decimals);
    return Math.round(value * scale) / scale;
  }
}
