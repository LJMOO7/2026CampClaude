// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Meter;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.swerve.SwerveSetpoint;
import com.pathplanner.lib.util.swerve.SwerveSetpointGenerator;
import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.trajectory.Trajectory;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Config;
import frc.robot.Constants;
import frc.robot.field.FieldGame;
import frc.robot.pathing.AvoidObstacles;
import frc.robot.simulation.Traffic;
import frc.robot.subsystems.vision.Vision;
import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.json.simple.parser.ParseException;
import org.littletonrobotics.junction.Logger;
import swervelib.SwerveDrive;
import swervelib.SwerveDriveTest;
import swervelib.SwerveModule;
import swervelib.math.SwerveMath;
import swervelib.parser.SwerveControllerConfiguration;
import swervelib.parser.SwerveDriveConfiguration;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;
import swervelib.telemetry.SwerveDriveTelemetry;

public class SwerveSubsystem extends SubsystemBase {

  private final SwerveDrive swerveDrive;
  private final boolean replay = Logger.hasReplaySource();
  private final DriveIO driveIO;
  private final GyroIO gyroIO;
  private final DriveIOInputsAutoLogged driveInputs = new DriveIOInputsAutoLogged();
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private SwerveDrivePoseEstimator replayEstimator;
  private Pose2d replayInitialPose;
  private RobotConfig pathConfig;
  private final PathHeadingController pathController = new PathHeadingController(
      new PIDConstants(5.0, 0.0, 0.0), new PIDConstants(5.0, 0.0, 0.0));
  /**
   * Enable vision odometry updates while driving.
   */
  private final boolean visionDriveTest = false;
  /**
   * PhotonVision class to keep an accurate odometry.
   */
  private Vision vision;

  public SwerveSubsystem(File directory) {
    boolean blueAlliance = false;
    Pose2d startingPose = blueAlliance ? new Pose2d(new Translation2d(Meter.of(1),
        Meter.of(4)),
        Rotation2d.fromDegrees(0))
        : new Pose2d(new Translation2d(Meter.of(16),
            Meter.of(4)),
            Rotation2d.fromDegrees(180));
    // Configure the Telemetry before creating the SwerveDrive to avoid unnecessary
    // objects being created.
    // HIGH (every module's and the gyro's details, sent inside the odometry loop) only in the
    // sim; it costs loop time on the roboRIO. POSE is the lowest level that still sends what
    // the Elastic layout uses: INFO feeds the Swerve widget (/SmartDashboard/swerve), and
    // POSE adds the Field widget (/SmartDashboard/Field).
    SwerveDriveTelemetry.verbosity = RobotBase.isSimulation() ? TelemetryVerbosity.HIGH : TelemetryVerbosity.POSE;
    if (RobotBase.isSimulation()) {
      addMissingTrenchWall();
      applySimField();
    }
    try {
      swerveDrive = new SwerveParser(directory).createSwerveDrive(Constants.MAX_SPEED, startingPose);
    } catch (Exception e) {
      throw new RuntimeException(e);
    }
    driveIO = replay ? inputs -> {} : DriveIO.yagSl(swerveDrive);
    gyroIO = replay ? inputs -> {} : GyroIO.yagSl(swerveDrive);
    if (replay) {
      swerveDrive.stopOdometryThread();
    }
    if (RobotBase.isSimulation()) sizeSimRobot();
    swerveDrive.setHeadingCorrection(false); // Heading correction should only be used while controlling the robot via
                                             // angle.
    swerveDrive.setCosineCompensator(false);// !SwerveDriveTelemetry.isSimulation); // Disables cosine compensation for
                                            // simulations since it causes discrepancies not seen in real life.
    swerveDrive.setAngularVelocityCompensation(true,
        true,
        0.1); // Correct for skew that gets worse as angular velocity increases. Start with a
              // coefficient of 0.1.
    // Sim: use maple-sim's Pigeon 2 gyro model (the robot has a Pigeon 2) instead of the
    // generic gyro YAGSL always picks. See setSimGyroModel.
    setSimGyroModel(SIM_GYRO_DRIFT_DEG_PER_30S, SIM_GYRO_RATE_NOISE);
    swerveDrive.setModuleEncoderAutoSynchronize(false,
        1); // Enable if you want to resynchronize your absolute encoders and motor encoders
            // periodically when they are not moving.
    // swerveDrive.pushOffsetsToEncoders(); // Set the absolute encoder to be used
    // over the internal encoder and push the offsets onto it. Throws warning if not
    // possible
    if (visionDriveTest) {
      setupPhotonVision();
      // Stop the odometry thread if we are using vision that way we can synchronize
      // updates better.
      swerveDrive.stopOdometryThread();
    }
    setupPathPlanner();
  }

  public SwerveSubsystem(SwerveDriveConfiguration driveCfg, SwerveControllerConfiguration controllerCfg) {
    swerveDrive = new SwerveDrive(driveCfg,
        controllerCfg,
        Constants.MAX_SPEED,
        new Pose2d(new Translation2d(Meter.of(2), Meter.of(0)),

            Rotation2d.fromDegrees(0)));
    driveIO = replay ? inputs -> {} : DriveIO.yagSl(swerveDrive);
    gyroIO = replay ? inputs -> {} : GyroIO.yagSl(swerveDrive);
    if (replay) {
      swerveDrive.stopOdometryThread();
    }
    maximumChassisLinearVelocity = swerveDrive.getMaximumChassisVelocity();
    maximumChassisAngularVelocity = swerveDrive.getMaximumChassisAngularVelocity();
  }

  private double maximumChassisAngularVelocity;
  private double maximumChassisLinearVelocity;

  // Top speeds in feet per second (kept in feet so D-pad steps stay whole numbers).
  // D-pad left/right on the driver controller changes the one for the current mode
  // (adjustTopSpeed). Slow mode starts at SLOW_MULTIPLIER of the fast speed each time
  // it's switched on.
  private double fastSpeedFeet = 0;
  private double slowSpeedFeet = 0;
  private boolean slowMode = false;
  private static final double SLOW_MULTIPLIER = 0.2;

  // Fills in the speeds from the swerve config the first time they're needed.
  private void readBaseSpeeds() {
    if (maximumChassisAngularVelocity == 0) {
      maximumChassisAngularVelocity = swerveDrive.getMaximumChassisAngularVelocity();
      maximumChassisLinearVelocity = swerveDrive.getMaximumChassisVelocity();
    }
    if (fastSpeedFeet == 0) {
      // Rounded: the meters/feet conversion leaves tiny errors like 14.999999999999998.
      fastSpeedFeet = Math.round(Units.metersToFeet(maximumChassisLinearVelocity) * 1000) / 1000.0;
    }
  }

  // Applies the current mode's top speed to the swerve drive. Max turn speed scales
  // with it: half the full top speed turns at half the full turn speed.
  private void applySpeeds() {
    readBaseSpeeds();
    double speed = Units.feetToMeters(slowMode ? slowSpeedFeet : fastSpeedFeet);
    double fraction = Math.min(speed / maximumChassisLinearVelocity, 1);
    swerveDrive.setMaximumAllowableSpeeds(speed, maximumChassisAngularVelocity * fraction);
  }

  /** True while slow mode is on (driver Y toggles it). */
  public boolean isSlowMode() {
    return slowMode;
  }

  /** True when the Pigeon 2 gyro isn't talking (the same check as the Gyro Disconnected alert). */
  public boolean isGyroDisconnected() {
    return !gyroInputs.connected;
  }

  public double getGyroYawRadians() {
    return gyroInputs.rotation.getZ();
  }

  public double getGyroYawRateRadiansPerSecond() {
    return gyroInputs.yawRateRadiansPerSecond;
  }

  public boolean isPhysicsSimulation() {
    return RobotBase.isSimulation() && !replay;
  }

  public void setFastSpeed() {
    slowMode = false;
    applySpeeds();
  }

  public void setSlowSpeed() {
    readBaseSpeeds();
    slowMode = true;
    // 20% of fast, but never below Constants.MIN_SLOW_SPEED (or above the fast speed).
    double slow = Math.max(fastSpeedFeet * SLOW_MULTIPLIER, Units.metersToFeet(Constants.MIN_SLOW_SPEED));
    slowSpeedFeet = Math.round(Math.min(slow, fastSpeedFeet) * 1000) / 1000.0;
    applySpeeds();
  }

  /**
   * Raises or lowers the current mode's top speed to the next whole step (multiple of
   * {@code stepFeetPerSecond}): from 2.6, up goes to 3 and down to 2; from 3, up goes
   * to 4 and down to 2. Positive step = up, negative = down.
   * Fast mode stays between Constants.MIN_TOP_SPEED and Constants.MAX_SPEED; slow mode
   * between Constants.MIN_SLOW_SPEED and the fast speed. A step past those is ignored.
   */
  public void adjustTopSpeed(double stepFeetPerSecond) {
    readBaseSpeeds();
    double current = slowMode ? slowSpeedFeet : fastSpeedFeet;
    double step = Math.abs(stepFeetPerSecond);
    double eps = 1e-6;
    double next = stepFeetPerSecond > 0
        ? (Math.floor(current / step + eps) + 1) * step
        : (Math.ceil(current / step - eps) - 1) * step;
    double min = Units.metersToFeet(slowMode ? Constants.MIN_SLOW_SPEED : Constants.MIN_TOP_SPEED);
    double max = slowMode ? fastSpeedFeet : Units.metersToFeet(maximumChassisLinearVelocity);
    if (next >= min - eps && next <= max + eps) {
      next = Math.round(next * 1000) / 1000.0;
      if (slowMode) {
        slowSpeedFeet = next;
      } else {
        fastSpeedFeet = next;
      }
    }
    applySpeeds();
  }

  /**
   * Sets the current mode's top speed to {@code feetPerSecond}, kept within the same
   * limits as adjustTopSpeed (fast: Constants.MIN_TOP_SPEED to MAX_SPEED; slow:
   * Constants.MIN_SLOW_SPEED to the fast speed). Used when Max Speed is typed in on the
   * dashboard.
   */
  public void setTopSpeed(double feetPerSecond) {
    readBaseSpeeds();
    double min = Units.metersToFeet(slowMode ? Constants.MIN_SLOW_SPEED : Constants.MIN_TOP_SPEED);
    double max = slowMode ? fastSpeedFeet : Units.metersToFeet(maximumChassisLinearVelocity);
    double next = Math.round(MathUtil.clamp(feetPerSecond, min, max) * 100) / 100.0;
    if (slowMode) {
      slowSpeedFeet = next;
    } else {
      fastSpeedFeet = next;
    }
    applySpeeds();
  }

  // Alert (Elastic "Alerts" tile) when the Pigeon 2 gyro stops talking.
  private final Alert gyroAlert = new Alert(
      "Gyro Disconnected: The Pigeon 2 isn't responding.",
      AlertType.kError);

  private static final String MAX_SPEED_KEY = "swerve/Max Speed (ft per s)";
  // Last Max Speed the robot published; a different value on the dashboard means
  // someone typed one in.
  private double publishedMaxSpeed = Double.NaN;

  public void setupPhotonVision() {
    vision = new Vision();
  }

  // Robot pose in WPILib's typed Pose2d format, for AdvantageScope.
  // The Field2d pose (SmartDashboard/Field/Robot) stores the heading in degrees,
  // which AdvantageScope reads as radians, so the robot looks like it spins about 57x too fast.
  private final StructPublisher<Pose2d> posePublisher = NetworkTableInstance.getDefault()
      .getStructTopic("/Robot/Pose", Pose2d.struct).publish();

  @Override
  public void periodic() {
    // When vision is enabled we must manually update odometry in SwerveDrive
    if (visionDriveTest) {
      swerveDrive.updateOdometry();
      vision.updatePoseEstimation(swerveDrive);
    }
    if (!replay) {
      followSimPose();
    }
    driveIO.updateInputs(driveInputs);
    gyroIO.updateInputs(gyroInputs);
    Logger.processInputs("Drive", driveInputs);
    Logger.processInputs("Gyro", gyroInputs);
    if (replay && driveInputs.modulePositions.length == swerveDrive.getModules().length) {
      var yaw = Rotation2d.fromRadians(gyroInputs.rawYawRadians);
      if (replayEstimator == null) {
        replayEstimator = new SwerveDrivePoseEstimator(swerveDrive.kinematics, yaw, driveInputs.modulePositions,
            replayInitialPose == null ? driveInputs.estimatedPose : replayInitialPose);
      }
      replayEstimator.updateWithTime(Timer.getFPGATimestamp(), yaw, driveInputs.modulePositions);
    }
    Logger.recordOutput("Drive/Pose", getPose());
    Logger.recordOutput("Drive/WantedState", wantedState);
    Logger.recordOutput("Drive/CurrentState", currentState);
    posePublisher.set(getPose());
    gyroAlert.set(isGyroDisconnected());
    // Current top speed in feet per second: the fast or slow mode speed, which the
    // D-pad changes (fast starts at Constants.MAX_SPEED; slow at 20% of fast).
    // Rounded to 2 decimals: the meters/feet conversion leaves tiny errors like 1.0000000000000002.
    // It can also be typed in on the dashboard (Elastic: type it, then the submit
    // button): that sets the current mode's top speed, within its limits.
    double typed = SmartDashboard.getNumber(MAX_SPEED_KEY, publishedMaxSpeed);
    if (!Double.isNaN(publishedMaxSpeed) && Math.abs(typed - publishedMaxSpeed) > 1e-6) {
      setTopSpeed(typed);
    }
    publishedMaxSpeed = Math.round(Units.metersToFeet(swerveDrive.getMaximumChassisVelocity()) * 100) / 100.0;
    SmartDashboard.putNumber(MAX_SPEED_KEY, publishedMaxSpeed);
    // How fast the robot is actually moving (any direction, not turning), in feet per second.
    ChassisSpeeds velocity = getRobotVelocity();
    SmartDashboard.putNumber("swerve/Speed (ft per s)",
        Math.round(Units.metersToFeet(Math.hypot(velocity.vxMetersPerSecond, velocity.vyMetersPerSecond)) * 100) / 100.0);
    // How fast the robot is actually turning (either direction), in degrees per second.
    SmartDashboard.putNumber("swerve/Turn Speed (deg per s)",
        Math.round(Math.abs(Math.toDegrees(velocity.omegaRadiansPerSecond)) * 10) / 10.0);
  }

  @Override
  public void simulationPeriodic() {
  }

  private static final java.util.List<org.dyn4j.dynamics.Body> stockObstacles = new java.util.ArrayList<>();
  private static final java.util.List<org.dyn4j.dynamics.Body> fieldObstacles = new java.util.ArrayList<>();
  private static boolean stockTaken;

  /**
   * Sim only: the sim's robot is smaller than the real bumpered robot (about 0.64 m, not 0.85),
   * so it drove into the edges of obstacles. Make its collision shape the bumpered size.
   */
  private void sizeSimRobot() {
    swerveDrive.getMapleSimDrive().ifPresent(sim -> {
      var old = sim.getFixture(0);
      var filter = old.getFilter();
      double friction = old.getFriction(), restitution = old.getRestitution();
      sim.removeAllFixtures();
      var fixture = sim.addFixture(org.dyn4j.geometry.Geometry.createRectangle(
          Constants.ROBOT_LENGTH_WITH_BUMPERS, Constants.ROBOT_WIDTH_WITH_BUMPERS));
      fixture.setFilter(filter);
      fixture.setFriction(friction);
      fixture.setRestitution(restitution);
    });
  }

  /**
   * Sim: make the arena's obstacles match the field in FieldGame (the one picked on the web page).
   * Rebuilt keeps the arena's own hubs, trenches and towers; any other field swaps those out for
   * the shapes in AvoidObstacles, so the robot hits exactly what the page draws.
   */
  @SuppressWarnings("unchecked")
  public static synchronized void applySimField() {
    try {
      var arena = swervelib.simulation.ironmaple.simulation.SimulatedArena.getInstance();
      var field = swervelib.simulation.ironmaple.simulation.SimulatedArena.class.getDeclaredField("physicsWorld");
      field.setAccessible(true);
      var world = (org.dyn4j.world.World<org.dyn4j.dynamics.Body>) field.get(arena);
      if (!stockTaken) { // first call: remember the arena's own fixed obstacles (not its border walls)
        stockTaken = true;
        for (var body : new java.util.ArrayList<>(world.getBodies())) {
          boolean fixed = body.getMass().getType() == org.dyn4j.geometry.MassType.INFINITE;
          boolean wall = body.getFixtures().stream().anyMatch(f -> f.getShape() instanceof org.dyn4j.geometry.Segment);
          // The arena's tower uprights and trench walls are the wrong size or place: AvoidObstacles has them
          // as measured off the field image, so they are added below instead.
          var box = body.getFixture(0).getShape().createAABB(body.getTransform());
          boolean upright = box.getWidth() < 0.1 && box.getHeight() > 0.5 && box.getHeight() < 1.5;
          boolean trench = box.getWidth() > 1.0 && box.getHeight() < 0.4;
          // A flat wall along the field's side is a Segment as wide as the field: not a trench wall, keep it.
          if (!wall && (upright || trench)) world.removeBody(body);
          else if (fixed && !wall) stockObstacles.add(body);
        }
      }
      for (var body : fieldObstacles) world.removeBody(body);
      fieldObstacles.clear();
      for (var body : stockObstacles) {
        if (FieldGame.rebuilt()) {
          if (!world.containsBody(body)) world.addBody(body);
        } else {
          world.removeBody(body);
        }
      }
      for (var box : AvoidObstacles.BOXES) {
        if (FieldGame.rebuilt() && box.hy() > 0.5) continue; // Rebuilt keeps the arena's hubs
        var obstacle = new org.dyn4j.dynamics.Body();
        obstacle.setMass(org.dyn4j.geometry.MassType.INFINITE);
        var fixture = obstacle.addFixture(org.dyn4j.geometry.Geometry.createRectangle(2 * box.hx(), 2 * box.hy()));
        fixture.setFriction(0.6);
        fixture.setRestitution(0.3);
        obstacle.getTransform().setRotation(Math.toRadians(box.degrees()));
        obstacle.getTransform().setTranslation(box.cx(), box.cy());
        world.addBody(obstacle);
        fieldObstacles.add(obstacle);
      }
    } catch (ReflectiveOperationException | RuntimeException e) {
      DriverStation.reportWarning("Couldn't set up the sim field: " + e, false);
    }
  }

  /**
   * Sim only: the sim's field has three of the four trench walls (its list repeats the blue
   * bottom one instead of adding the red top one), so the robot could drive through the red
   * top trench. Adds the missing wall, the same size as the others.
   */
  @SuppressWarnings("unchecked")
  private static void addMissingTrenchWall() {
    try {
      var arena = swervelib.simulation.ironmaple.simulation.SimulatedArena.getInstance();
      var field = swervelib.simulation.ironmaple.simulation.SimulatedArena.class.getDeclaredField("physicsWorld");
      field.setAccessible(true);
      var world = (org.dyn4j.world.World<org.dyn4j.dynamics.Body>) field.get(arena);
      double x = 8.27 + Units.inchesToMeters(120.0) + Units.inchesToMeters(47.0 / 2);
      double y = 4.035 + Units.inchesToMeters(73.0) + Units.inchesToMeters(47.0 / 2) + Units.inchesToMeters(6);
      for (var body : world.getBodies()) {
        var at = body.getTransform().getTranslation();
        if (Math.abs(at.x - x) < 0.05 && Math.abs(at.y - y) < 0.05) {
          return; // already there
        }
      }
      var wall = new org.dyn4j.dynamics.Body();
      wall.setMass(org.dyn4j.geometry.MassType.INFINITE);
      var fixture = wall.addFixture(org.dyn4j.geometry.Geometry.createRectangle(
          Units.inchesToMeters(53), Units.inchesToMeters(12)));
      fixture.setFriction(0.6);
      fixture.setRestitution(0.3);
      wall.getTransform().setTranslation(x, y);
      world.addBody(wall);
    } catch (ReflectiveOperationException | RuntimeException e) {
      DriverStation.reportWarning("Couldn't add the missing sim trench wall: " + e, false);
    }
  }

  private volatile boolean avoidObstacles = false;

  /** Takes the part of {@code robotRelative} that heads into an obstacle out of it. */
  /** For the sim report: what the path follower asked for last loop, and how far avoidance moved it. */
  private volatile double lastCommandedSpeed;
  private volatile double lastAvoidChange;

  public double getLastCommandedSpeed() {
    return lastCommandedSpeed;
  }

  public double getLastAvoidChange() {
    return lastAvoidChange;
  }

  private ChassisSpeeds avoid(ChassisSpeeds robotRelative) {
    Pose2d pose = getPose();
    ChassisSpeeds field = ChassisSpeeds.fromRobotRelativeSpeeds(robotRelative, pose.getRotation());
    // A path follower that has fallen behind asks for far more than the robot can do; judge the
    // obstacles by what the robot will actually do.
    Translation2d wanted = new Translation2d(field.vxMetersPerSecond, field.vyMetersPerSecond);
    double top = swerveDrive.getMaximumChassisVelocity();
    if (wanted.getNorm() > top) {
      wanted = wanted.times(top / wanted.getNorm());
    }
    var safe = AvoidObstacles.adjust(pose,
        new ChassisSpeeds(wanted.getX(), wanted.getY(), field.omegaRadiansPerSecond),
        getFieldVelocity());
    lastCommandedSpeed = Math.hypot(field.vxMetersPerSecond, field.vyMetersPerSecond);
    lastAvoidChange = Math.hypot(safe.vxMetersPerSecond - wanted.getX(), safe.vyMetersPerSecond - wanted.getY())
        + Math.abs(safe.omegaRadiansPerSecond - field.omegaRadiansPerSecond);
    return ChassisSpeeds.fromFieldRelativeSpeeds(safe, pose.getRotation());
  }

  /** Sim only: stops the simulated robot dead, so a teleport doesn't carry the old speed. */
  public void zeroSimVelocity() {
    if (RobotBase.isSimulation()) {
      swerveDrive.getMapleSimDrive().ifPresent(sim -> sim.setRobotSpeeds(new ChassisSpeeds()));
      simRamped = new ChassisSpeeds();
      swerveDrive.setChassisSpeeds(new ChassisSpeeds());
    }
  }

  public void setPathHeadingTarget(Supplier<Optional<Rotation2d>> headingTarget) {
    pathController.setHeadingTarget(headingTarget);
  }

  public void setupPathPlanner() {
    RobotConfig config;
    try {
      config = RobotConfig.fromGUISettings();
      pathConfig = config;

      final boolean enableFeedforward = true;
      // Configure AutoBuilder last
      AutoBuilder.configure(
          this::getPose,
          pose -> {
            if (pathPlannerMayResetPose) {
              resetOdometry(pose);
            }
          },
          this::getRobotVelocity,
          // ChassisSpeeds supplier. MUST BE ROBOT RELATIVE
          (speedsRobotRelative, moduleFeedForwards) -> {
            speedsRobotRelative = Traffic.giveWay(speedsRobotRelative, getPose());
            if (avoidObstacles) {
              speedsRobotRelative = avoid(speedsRobotRelative);
            }
            Logger.recordOutput("Drive/RobotRelativeRequest", speedsRobotRelative);
            // The original wheel forces may still push into the wall after a braking
            // correction. In that case follow just the adjusted velocity setpoints.
            if (enableFeedforward && !(avoidObstacles && lastAvoidChange > 1e-3) && Traffic.others.isEmpty()) {
              swerveDrive.drive(
                  speedsRobotRelative,
                  swerveDrive.kinematics.toSwerveModuleStates(speedsRobotRelative),
                  moduleFeedForwards.linearForces());
            } else {
              swerveDrive.setChassisSpeeds(speedsRobotRelative);
            }
          },
          // Method that will drive the robot given ROBOT RELATIVE ChassisSpeeds. Also
          // optionally outputs individual module feedforwards
          pathController,
          config,
          () -> {
            // Boolean supplier that controls when the path will be mirrored for the red
            // alliance
            // This will flip the path being followed to the red side of the field.
            // THE ORIGIN WILL REMAIN ON THE BLUE SIDE

            var alliance = DriverStation.getAlliance();
            if (alliance.isPresent()) {
              return alliance.get() == DriverStation.Alliance.Red;
            }
            return false;
          },
          this
      );

    } catch (Exception e) {
      e.printStackTrace();
    }

    CommandScheduler.getInstance().schedule(PathfindingCommand.warmupCommand());
  }

  public Command getAutonomousCommand(String pathName) {
    return new PathPlannerAuto(pathName);
  }

  private PathConstraints driveConstraints() {
    return new PathConstraints(
        swerveDrive.getMaximumChassisVelocity(), 5.0,
        swerveDrive.getMaximumChassisAngularVelocity(), Units.degreesToRadians(720));
  }

  public Command driveToPose(Pose2d pose) {
    return AutoBuilder.pathfindToPose(
        pose,
        driveConstraints(),
        edu.wpi.first.units.Units.MetersPerSecond.of(0) // Goal end velocity in meters/sec
    );
  }

  /** The limits for driving to an auto's start. */
  public PathConstraints startConstraints() {
    return driveConstraints();
  }

  public RobotConfig pathConfig() {
    return pathConfig;
  }

  /** Follows {@code path} exactly as given (it is in field coordinates; not flipped). */
  public Command followPath(com.pathplanner.lib.path.PathPlannerPath path) {
    // With active avoidance while it drives (a safety net on top of the planned route).
    return AutoBuilder.followPath(path)
        .beforeStarting(() -> avoidObstacles = true)
        .finallyDo(() -> avoidObstacles = false);
  }

  /**
   * Drive with {@link SwerveSetpointGenerator} from 254, implemented by
   * PathPlanner.
   *
   * @param robotRelativeChassisSpeed Robot relative {@link ChassisSpeeds} to
   *                                  achieve.
   * @return {@link Command} to run.
   * @throws IOException    If the PathPlanner GUI settings is invalid
   * @throws ParseException If PathPlanner GUI settings is nonexistent.
   */
  private Command driveWithSetpointGenerator(Supplier<ChassisSpeeds> robotRelativeChassisSpeed)
      throws IOException, ParseException {
    SwerveSetpointGenerator setpointGenerator = new SwerveSetpointGenerator(RobotConfig.fromGUISettings(),
        swerveDrive.getMaximumChassisAngularVelocity());
    AtomicReference<SwerveSetpoint> prevSetpoint = new AtomicReference<>(
        new SwerveSetpoint(swerveDrive.getRobotVelocity(),
            swerveDrive.getStates(),
            DriveFeedforwards.zeros(swerveDrive.getModules().length)));
    AtomicReference<Double> previousTime = new AtomicReference<>();

    return startRun(() -> previousTime.set(Timer.getFPGATimestamp()),
        () -> {
          double newTime = Timer.getFPGATimestamp();
          SwerveSetpoint newSetpoint = setpointGenerator.generateSetpoint(prevSetpoint.get(),
              robotRelativeChassisSpeed.get(),
              newTime - previousTime.get());
          swerveDrive.drive(newSetpoint.robotRelativeSpeeds(),
              newSetpoint.moduleStates(),
              newSetpoint.feedforwards().linearForces());
          prevSetpoint.set(newSetpoint);
          previousTime.set(newTime);

        });
  }

  /**
   * Drive with 254's Setpoint generator; port written by PathPlanner.
   *
   * @param fieldRelativeSpeeds Field-Relative {@link ChassisSpeeds}
   * @return Command to drive the robot using the setpoint generator.
   */
  public Command driveWithSetpointGeneratorFieldRelative(Supplier<ChassisSpeeds> fieldRelativeSpeeds) {
    try {
      return driveWithSetpointGenerator(() -> {
        return ChassisSpeeds.fromFieldRelativeSpeeds(fieldRelativeSpeeds.get(), getHeading());

      });
    } catch (Exception e) {
      DriverStation.reportError(e.toString(), true);
    }
    return Commands.none();

  }

  public Command sysIdDriveMotorCommand() {
    return SwerveDriveTest.generateSysIdCommand(
        SwerveDriveTest.setDriveSysIdRoutine(
            new Config(),
            this, swerveDrive, 12, true),
        3.0, 5.0, 3.0);
  }

  public Command sysIdAngleMotorCommand() {
    return SwerveDriveTest.generateSysIdCommand(
        SwerveDriveTest.setAngleSysIdRoutine(
            new Config(),
            this, swerveDrive),
        3.0, 5.0, 3.0);
  }

  public Command centerModulesCommand() {
    return run(() -> Arrays.asList(swerveDrive.getModules())
        .forEach(it -> it.setAngle(0.0)));
  }

  /**
   * Returns a Command that drives the swerve drive to a specific distance at a
   * given speed.
   *
   * @param distanceInMeters       the distance to drive in meters
   * @param speedInMetersPerSecond the speed at which to drive in meters per
   *                               second
   * @return a Command that drives the swerve drive to a specific distance at a
   *         given speed
   */
  public Command driveToDistanceCommand(double distanceInMeters, double speedInMetersPerSecond) {
    return run(() -> drive(new ChassisSpeeds(speedInMetersPerSecond, 0, 0)))
        .until(() -> swerveDrive.getPose().getTranslation().getDistance(new Translation2d(0, 0)) > distanceInMeters);
  }

  /**
   * Replaces the swerve module feedforward with a new SimpleMotorFeedforward
   * object.
   *
   * @param kS the static gain of the feedforward
   * @param kV the velocity gain of the feedforward
   * @param kA the acceleration gain of the feedforward
   */
  public void replaceSwerveModuleFeedforward(double kS, double kV, double kA) {
    swerveDrive.replaceSwerveModuleFeedforward(new SimpleMotorFeedforward(kS, kV, kA));
  }

  /**
   * Command to drive the robot using translative values and heading as angular
   * velocity.
   *
   * @param translationX     Translation in the X direction. Cubed for smoother
   *                         controls.
   * @param translationY     Translation in the Y direction. Cubed for smoother
   *                         controls.
   * @param angularRotationX Angular velocity of the robot to set. Cubed for
   *                         smoother controls.
   * @return Drive command.
   */
  public Command driveCommand(DoubleSupplier translationX, DoubleSupplier translationY,
      DoubleSupplier angularRotationX) {
    return run(() -> {
      swerveDrive.drive(SwerveMath.scaleTranslation(new Translation2d(
          translationX.getAsDouble() * swerveDrive.getMaximumChassisVelocity(),
          translationY.getAsDouble() * swerveDrive.getMaximumChassisVelocity()), 0.8),
          Math.pow(angularRotationX.getAsDouble(), 3) * swerveDrive.getMaximumChassisAngularVelocity(),
          true,
          false);
    });
  }

  /**
   * Command to drive the robot using translative values and heading as a
   * setpoint.
   *
   * @param translationX Translation in the X direction. Cubed for smoother
   *                     controls.
   * @param translationY Translation in the Y direction. Cubed for smoother
   *                     controls.
   * @param headingX     Heading X to calculate angle of the joystick.
   * @param headingY     Heading Y to calculate angle of the joystick.
   * @return Drive command.
   */
  public Command driveCommand(DoubleSupplier translationX, DoubleSupplier translationY, DoubleSupplier headingX,
      DoubleSupplier headingY) {
    // swerveDrive.setHeadingCorrection(true); // Normally you would want heading
    // correction for this kind of control.
    return run(() -> {

      Translation2d scaledInputs = SwerveMath.scaleTranslation(new Translation2d(translationX.getAsDouble(),
          translationY.getAsDouble()), 0.8);

      driveFieldOriented(swerveDrive.swerveController.getTargetSpeeds(scaledInputs.getX(), scaledInputs.getY(),
          headingX.getAsDouble(),
          headingY.getAsDouble(),
          swerveDrive.getOdometryHeading().getRadians(),
          swerveDrive.getMaximumChassisVelocity()));
    });
  }

  /**
   * The primary method for controlling the drivebase. Takes a
   * {@link Translation2d} and a rotation rate, and
   * calculates and commands module states accordingly. Can use either open-loop
   * or closed-loop velocity control for
   * the wheel velocities. Also has field- and robot-relative modes, which affect
   * how the translation vector is used.
   *
   * @param translation   {@link Translation2d} that is the commanded linear
   *                      velocity of the robot, in meters per
   *                      second. In robot-relative mode, positive x is torwards
   *                      the bow (front) and positive y is
   *                      torwards port (left). In field-relative mode, positive x
   *                      is away from the alliance wall
   *                      (field North) and positive y is torwards the left wall
   *                      when looking through the driver station
   *                      glass (field West).
   * @param rotation      Robot angular rate, in radians per second. CCW positive.
   *                      Unaffected by field/robot
   *                      relativity.
   * @param fieldRelative Drive mode. True for field-relative, false for
   *                      robot-relative.
   */
  public void drive(Translation2d translation, double rotation, boolean fieldRelative) {
    swerveDrive.drive(translation,
        rotation,
        fieldRelative,
        false); // Open loop is disabled since it shouldn't be used most of the time.
  }

  public void driveFieldOriented(ChassisSpeeds velocity) {
    Logger.recordOutput("Drive/FieldRelativeRequest", velocity);
    swerveDrive.driveFieldOriented(velocity);
  }

  public Command driveFieldOriented(Supplier<ChassisSpeeds> velocity) {
    return run(() -> {
      if (poseOnlyStopsWheels()) {
        drivePoseOnly(velocity.get());
        return;
      }
      driveFieldOriented(simRamp(velocity.get()));
    });
  }

  // Pose-only driving (Back toggles it): the wheels stay stopped and the sticks move only
  // the code's position, to put it back on the real robot's position by hand when it's
  // lost (no AprilTags to correct it). Nothing can block it: on the real robot only the
  // estimate moves. In the sim the sim robot drives normally (same wheels, acceleration and
  // momentum as regular driving) but its bumpers stop colliding, so it drives through the
  // hub, walls and other elements.
  private boolean poseOnly = false;
  private double poseOnlyTurnRate = 0; // rad/s the estimate was last turned at

  /** Turns pose-only driving on or off. */
  public void setPoseOnly(boolean on) {
    boolean wasOn = poseOnly;
    poseOnly = on;
    if (wantedState != DriveState.X_LOCK) {
      wantedState = on ? DriveState.POSE_ONLY : DriveState.DRIVING;
      applyDriveState();
    }
    poseOnlyTurnRate = 0;
    if (wasOn && !on && RobotBase.isReal()) {
      poseWasReset(); // the hand-placed position is final now: tell the headset once
    }
    swerveDrive.getMapleSimDrive().ifPresent(sim -> {
      // Sensor fixtures still move with the physics but get no collision response, so
      // field elements don't block the robot. Back to solid when pose-only ends (the
      // physics pushes it out if it stopped inside something).
      for (var fixture : sim.getFixtures()) {
        fixture.setSensor(on);
      }
    });
  }

  public boolean isPoseOnly() {
    return poseOnly;
  }

  /** Pose-only driving is on and this is the real robot: the wheels stay stopped. */
  public boolean poseOnlyStopsWheels() {
    return poseOnly && !isPhysicsSimulation();
  }

  /** Pose-only driving: the turn rate (rad/s) the estimate is turning at, in place of the gyro's. */
  public double getPoseOnlyTurnRate() {
    return poseOnlyTurnRate;
  }

  /**
   * Real robot only: moves the position by one loop (20 ms) of the field-relative speeds,
   * with the wheels stopped so the robot doesn't drive. Sets the pose without telling the
   * headset every loop (setPoseOnly(false) does, once); only the code's position moves.
   */
  private void drivePoseOnly(ChassisSpeeds fieldSpeeds) {
    double dt = 0.02;
    swerveDrive.drive(new ChassisSpeeds()); // wheels stopped: the robot doesn't move
    simRamped = new ChassisSpeeds();
    poseOnlyTurnRate = fieldSpeeds.omegaRadiansPerSecond;
    if (fieldSpeeds.vxMetersPerSecond == 0 && fieldSpeeds.vyMetersPerSecond == 0
        && fieldSpeeds.omegaRadiansPerSecond == 0) {
      return; // sticks centered: leave the pose alone
    }
    Pose2d p = getPose();
    resetEstimator(new Pose2d(
        p.getX() + fieldSpeeds.vxMetersPerSecond * dt,
        p.getY() + fieldSpeeds.vyMetersPerSecond * dt,
        p.getRotation().plus(Rotation2d.fromRadians(fieldSpeeds.omegaRadiansPerSecond * dt))));
    fakeVisionShift = Pose2d.kZero;
    simPoseOffset = Pose2d.kZero;
  }

  /**
   * Tests only: makes the sim respond like the real robot's ramp-limited motors. The real
   * SPARK MAXes take rampRate (0.25 s, physicalproperties.json) to go from 0 to full
   * power, so a wheel takes about that long to go from stopped to full speed, and twice
   * that to reverse. The sim's wheels change speed almost instantly. When above 0, each
   * part of the requested speed (x, y, turn) changes no faster than full speed per
   * simRampSeconds. Ignored on the real robot.
   */
  public double simRampSeconds = 0;
  private ChassisSpeeds simRamped = new ChassisSpeeds();

  private ChassisSpeeds simRamp(ChassisSpeeds requested) {
    if (simRampSeconds <= 0 || !RobotBase.isSimulation()) {
      simRamped = requested;
      return requested;
    }
    double dt = 0.02;
    double maxSpeed = swerveDrive.getMaximumChassisVelocity();
    double maxTurn = swerveDrive.getMaximumChassisAngularVelocity();
    double dv = maxSpeed / simRampSeconds * dt, dw = maxTurn / simRampSeconds * dt;
    simRamped = new ChassisSpeeds(
        simRamped.vxMetersPerSecond + MathUtil.clamp(requested.vxMetersPerSecond - simRamped.vxMetersPerSecond, -dv, dv),
        simRamped.vyMetersPerSecond + MathUtil.clamp(requested.vyMetersPerSecond - simRamped.vyMetersPerSecond, -dv, dv),
        simRamped.omegaRadiansPerSecond + MathUtil.clamp(requested.omegaRadiansPerSecond - simRamped.omegaRadiansPerSecond, -dw, dw));
    return simRamped;
  }

  public void drive(ChassisSpeeds velocity) {
    swerveDrive.drive(velocity);
  }

  /**
   * Resets odometry to the given pose. Gyro angle and module positions do not
   * need to be reset when calling this
   * method. However, if either gyro angle or module position is reset, this must
   * be called in order for odometry to
   * keep working.
   *
   * @param initialHolonomicPose The pose to set the odometry to
   */
  private boolean pathPlannerMayResetPose = true;

  /**
   * Whether an auto's own Reset Odometry (PathPlanner sets the pose to the first point as the
   * auto begins) takes effect. Off while testing from anywhere, so nothing moves the robot.
   */
  public void setPathPlannerMayResetPose(boolean allowed) {
    pathPlannerMayResetPose = allowed;
  }

  public void resetOdometry(Pose2d initialHolonomicPose) {
    if (replay) {
      resetEstimator(initialHolonomicPose);
    } else {
      swerveDrive.resetOdometry(initialHolonomicPose);
    }
    // A reset sets the pose outright (and in the sim moves the sim robot there): no fakes
    // or offsets left in it.
    fakeVisionShift = Pose2d.kZero;
    simPoseOffset = Pose2d.kZero;
    poseWasReset();
  }

  private final List<Consumer<Pose2d>> poseResetListeners = new ArrayList<>();

  /**
   * Calls {@code listener} with the new pose every time the pose is set outright (a pose or
   * gyro reset, including PathPlanner's at the start of an auto). QuestNav uses it to keep
   * the headset in agreement.
   */
  public void onPoseReset(Consumer<Pose2d> listener) {
    poseResetListeners.add(listener);
  }

  private void poseWasReset() {
    Pose2d pose = getPose();
    for (Consumer<Pose2d> listener : poseResetListeners) {
      listener.accept(pose);
    }
  }

  /**
   * Adds a field position reading from a sensor other than the wheels (QuestNav) to the
   * pose estimate. {@code timestampSeconds} is when it was measured (FPGA time).
   */
  public void addVisionMeasurement(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
    if (replayEstimator != null) {
      replayEstimator.addVisionMeasurement(pose, timestampSeconds, stdDevs);
    } else if (!replay) {
      swerveDrive.addVisionMeasurement(pose, timestampSeconds, stdDevs);
    }
  }

  /**
   * Tells the code the robot is at {@code pose}. On the real robot that's resetOdometry. In
   * the sim the sim robot stays where it is (resetOdometry would move it there, and a spot
   * like (0, 0) is inside the field walls); the code keeps the difference as simPoseOffset,
   * so its position still follows the sim robot as it drives (followSimPose).
   */
  public void setPoseKeepingSimRobot(Pose2d pose) {
    var real = swerveDrive.getSimulationDriveTrainPose();
    if (real.isEmpty() || replay) {
      resetOdometry(pose);
      return;
    }
    fakeVisionShift = Pose2d.kZero;
    simPoseOffset = compose(pose, inverse(real.get()));
    resetEstimator(pose);
    poseWasReset();
  }

  /** Sets only the code's pose estimate (not the sim robot). */
  private void resetEstimator(Pose2d pose) {
    if (replay) {
      if (replayEstimator == null) {
        replayInitialPose = pose;
      } else {
        replayEstimator.resetPosition(Rotation2d.fromRadians(gyroInputs.rawYawRadians), driveInputs.modulePositions, pose);
      }
      return;
    }
    if (odometryLock == null) {
      try {
        var f = SwerveDrive.class.getDeclaredField("odometryLock");
        f.setAccessible(true);
        odometryLock = (java.util.concurrent.locks.Lock) f.get(swerveDrive);
      } catch (ReflectiveOperationException e) {
        throw new IllegalStateException("Couldn't reach YAGSL's odometry lock", e);
      }
    }
    odometryLock.lock();
    try {
      swerveDrive.swerveDrivePoseEstimator.resetPosition(swerveDrive.getYaw(), swerveDrive.getModulePositions(), pose);
    } finally {
      odometryLock.unlock();
    }
  }

  public Pose2d getPose() {
    if (!replay) return swerveDrive.getPose();
    if (replayEstimator != null) return replayEstimator.getEstimatedPosition();
    return replayInitialPose == null ? driveInputs.estimatedPose : replayInitialPose;
  }

  public void setChassisSpeeds(ChassisSpeeds chassisSpeeds) {
    swerveDrive.setChassisSpeeds(chassisSpeeds);
  }

  public void postTrajectory(Trajectory trajectory) {
    swerveDrive.postTrajectory(trajectory);
  }

  /**
   * Resets the gyro angle to zero and resets odometry to the same position, but
   * facing toward 0.
   */
  public void zeroGyro() {
    if (replay) {
      resetOdometry(new Pose2d(getPose().getTranslation(), Rotation2d.kZero));
      return;
    }
    swerveDrive.zeroGyro();
    poseWasReset();
  }

  /**
   * Checks if the alliance is red, defaults to false if alliance isn't available.
   *
   * @return true if the red alliance, false if blue. Defaults to false if none is
   *         available.
   */
  private boolean isRedAlliance() {
    var alliance = DriverStation.getAlliance();
    return alliance.isPresent() ? alliance.get() == DriverStation.Alliance.Red : false;
  }

  /**
   * This will zero (calibrate) the robot to assume the current position is facing
   * forward
   * <p>
   * If red alliance rotate the robot 180 after the drviebase zero command
   */
  public void zeroGyroWithAlliance() {
    var simPose = swerveDrive.getSimulationDriveTrainPose();
    if (simPose.isPresent() && !replay) {
      // Sim: nobody can point the sim robot away from the wall by hand, so turn it there
      // in place (resetOdometry moves the sim robot too), keeping where it is.
      resetOdometry(new Pose2d(simPose.get().getTranslation(),
          isRedAlliance() ? Rotation2d.k180deg : Rotation2d.kZero));
      return;
    }
    if (isRedAlliance()) {
      zeroGyro();
      resetOdometry(new Pose2d(getPose().getTranslation(), Rotation2d.fromDegrees(180)));
    } else {
      zeroGyro();
    }
  }

  // Idle mode last asked of the SPARK MAXes (sent in the background): null until the first
  // setMotorBrake, or after a send failed so the next call tries again.
  private volatile Boolean appliedBrake = null;
  // One thread, so brake/coast requests reach the motors in the order they were made.
  private final java.util.concurrent.ExecutorService idleModeSender =
      java.util.concurrent.Executors.newSingleThreadExecutor(r -> {
        Thread t = new Thread(r, "idle-mode-sender");
        t.setDaemon(true);
        return t;
      });

  /**
   * Sets the drive and steering motors to brake/coast mode.
   *
   * <p>YAGSL's setMotorIdleMode only changes the config it keeps for each SPARK MAX
   * (SparkMaxSwerve.setMotorBrake) without sending it, so on its own the motors never
   * changed. This also sends the idle mode to every drive and steering SPARK MAX, without
   * saving it to their flash. Only when the mode changes: configuring takes CAN time (about
   * 2 ms per motor, 8 motors), so it is sent from a background thread; doing it in
   * teleopInit overran the 20 ms loop. (YAGSL starts the steering motors in coast; they
   * brake whenever brake is asked for here.)
   *
   * @param brake True to set motors to brake mode, false for coast.
   */
  public void setMotorBrake(boolean brake) {
    if (appliedBrake != null && appliedBrake == brake) {
      return;
    }
    appliedBrake = brake; // asked for; a failed send below clears it so the next call retries
    swerveDrive.setMotorIdleMode(brake); // keeps YAGSL's copy of the drive config in step
    for (SwerveModule module : swerveDrive.getModules()) {
      module.getAngleMotor().setMotorBrake(brake); // YAGSL's copy of the steering config
    }
    brakeMode = brake;
    publishLockMode();
    idleModeSender.execute(() -> sendIdleMode(brake));
  }

  /** Blocks until every brake/coast request so far has reached the motors (for tests). */
  public void waitForIdleModeSends() throws InterruptedException, java.util.concurrent.ExecutionException {
    idleModeSender.submit(() -> { }).get();
  }

  private void sendIdleMode(boolean brake) {
    SparkMaxConfig idle = new SparkMaxConfig();
    idle.idleMode(brake ? IdleMode.kBrake : IdleMode.kCoast);
    boolean allOk = true;
    for (SwerveModule module : swerveDrive.getModules()) {
      for (Object motor : new Object[] {module.getDriveMotor().getMotor(), module.getAngleMotor().getMotor()}) {
        if (motor instanceof SparkMax spark) {
          try {
            REVLibError status = spark.configure(idle, ResetMode.kNoResetSafeParameters,
                PersistMode.kNoPersistParameters);
            if (status != REVLibError.kOk) {
              allOk = false;
              DriverStation.reportWarning("Couldn't set the idle mode of SPARK MAX " + spark.getDeviceId()
                  + ": " + status, false);
            }
          } catch (IllegalStateException e) {
            // REVLib throws on some CAN errors; a missed idle mode isn't worth stopping the robot code.
            allOk = false;
            DriverStation.reportWarning("Couldn't set the idle mode of SPARK MAX " + spark.getDeviceId()
                + ": " + e.getMessage(), false);
          }
        }
      }
    }
    // Forget it only if a motor missed it and nobody asked for something else meanwhile,
    // so the next call (for example from teleopInit) tries again.
    if (!allOk && appliedBrake != null && appliedBrake == brake) {
      appliedBrake = null;
    }
  }

  // For Elastic's Locked tile (Drive/Lock Mode): the idle mode last asked for, and whether
  // the B-button X lock is on.
  private boolean brakeMode = true;
  public enum DriveState { DRIVING, POSE_ONLY, X_LOCK }

  private DriveState wantedState = DriveState.DRIVING;
  private DriveState currentState = DriveState.DRIVING;

  public DriveState wantedState() {
    return wantedState;
  }

  public DriveState currentState() {
    return currentState;
  }

  private void applyDriveState() {
    currentState = wantedState;
    SmartDashboard.putBoolean("Drive/Locked", isXLocked());
    publishLockMode();
  }

  public void holdXLock() {
    if (currentState == DriveState.X_LOCK) {
      lock();
    }
  }

  /** Records whether the B-button X lock is on, for the Locked tile. */
  public void setXLocked(boolean locked) {
    wantedState = locked ? DriveState.X_LOCK : poseOnly ? DriveState.POSE_ONLY : DriveState.DRIVING;
    applyDriveState();
  }

  public boolean isXLocked() {
    return currentState == DriveState.X_LOCK;
  }

  /** "Brake" or "Coast" (after 10 s disabled), plus " + Locked" while the X lock is on. */
  String lockMode() {
    return (brakeMode ? "Brake" : "Coast") + (isXLocked() ? " + Locked" : "");
  }

  private void publishLockMode() {
    SmartDashboard.putString("Drive/Lock Mode", lockMode());
  }

  /**
   * Gets the current yaw angle of the robot, as reported by the swerve pose
   * estimator in the underlying drivebase.
   * Note, this is not the raw gyro reading, this may be corrected from calls to
   * resetOdometry().
   *
   * @return The yaw angle
   */
  public Rotation2d getHeading() {
    return getPose().getRotation();
  }

  /**
   * Get the chassis speeds based on controller input of 2 joysticks. One for
   * speeds in which direction. The other for
   * the angle of the robot.
   *
   * @param xInput   X joystick input for the robot to move in the X direction.
   * @param yInput   Y joystick input for the robot to move in the Y direction.
   * @param headingX X joystick which controls the angle of the robot.
   * @param headingY Y joystick which controls the angle of the robot.
   * @return {@link ChassisSpeeds} which can be sent to the Swerve Drive.
   */
  public ChassisSpeeds getTargetSpeeds(double xInput, double yInput, double headingX, double headingY) {
    Translation2d scaledInputs = SwerveMath.cubeTranslation(new Translation2d(xInput, yInput));
    return swerveDrive.swerveController.getTargetSpeeds(scaledInputs.getX(),
        scaledInputs.getY(),
        headingX,
        headingY,
        getHeading().getRadians(),
        Constants.MAX_SPEED);
  }

  /**
   * Get the chassis speeds based on controller input of 1 joystick and one angle.
   * Control the robot at an offset of
   * 90deg.
   *
   * @param xInput X joystick input for the robot to move in the X direction.
   * @param yInput Y joystick input for the robot to move in the Y direction.
   * @param angle  The angle in as a {@link Rotation2d}.
   * @return {@link ChassisSpeeds} which can be sent to the Swerve Drive.
   */
  public ChassisSpeeds getTargetSpeeds(double xInput, double yInput, Rotation2d angle) {
    Translation2d scaledInputs = SwerveMath.cubeTranslation(new Translation2d(xInput, yInput));

    return swerveDrive.swerveController.getTargetSpeeds(scaledInputs.getX(),
        scaledInputs.getY(),
        angle.getRadians(),
        getHeading().getRadians(),
        Constants.MAX_SPEED);
  }

  public ChassisSpeeds getFieldVelocity() {
    return replay ? ChassisSpeeds.fromRobotRelativeSpeeds(getRobotVelocity(), getHeading())
        : swerveDrive.getFieldVelocity();
  }

  public ChassisSpeeds getRobotVelocity() {
    return replay ? driveInputs.robotVelocity : swerveDrive.getRobotVelocity();
  }

  public void lock() {
    swerveDrive.lockPose();
  }

  /**
   * Point all wheels straight ahead at zero speed. Used when the X lock is released:
   * with no stick input, YAGSL keeps each wheel at its last angle, so without this
   * the wheels would stay in the X and the robot would look like it was still locked.
   */
  public void straightenWheels() {
    int count = swerveDrive.getModules().length;
    // With zero speed requested, WPILib's swerve math returns the last saved wheel
    // headings (the X from lockPose), so reset those too.
    Rotation2d[] headings = new Rotation2d[count];
    Arrays.fill(headings, Rotation2d.kZero);
    swerveDrive.kinematics.resetHeadings(headings);
    // force = true: YAGSL normally ignores angle changes at zero speed (anti-jitter).
    for (var module : swerveDrive.getModules()) {
      module.setDesiredState(new SwerveModuleState(0, Rotation2d.kZero), false, true);
    }
  }

  public Rotation2d getPitch() {
    return swerveDrive.getPitch();
  }

  // Total shift fake vision readings have made to the position estimate, as a move of the
  // whole field: estimate with fakes = shift applied to estimate without them. Driving
  // afterwards doesn't change it, so it can be undone later (removeFakeVisionReadings).
  private Pose2d fakeVisionShift = Pose2d.kZero;

  // a then b, as poses (b expressed in a's frame).
  private static Pose2d compose(Pose2d a, Pose2d b) {
    return a.transformBy(new Transform2d(b.getTranslation(), b.getRotation()));
  }

  private static Pose2d inverse(Pose2d a) {
    return Pose2d.kZero.plus(new Transform2d(a, Pose2d.kZero));
  }

  /**
   * Add a fake vision reading for testing purposes.
   */
  public void addFakeVisionReading() {
    Pose2d before = getPose();
    swerveDrive.addVisionMeasurement(new Pose2d(3, 3, Rotation2d.fromDegrees(65)), Timer.getFPGATimestamp());
    Pose2d after = getPose();
    fakeVisionShift = compose(compose(after, inverse(before)), fakeVisionShift);
  }

  /**
   * Undoes every fake vision reading: puts the position estimate back where plain
   * odometry would have it, keeping any driving done since.
   */
  public void removeFakeVisionReadings() {
    var real = swerveDrive.getSimulationDriveTrainPose();
    if (real.isPresent()) {
      // Sim: back on the sim robot (plus any pose offset), without moving the sim robot.
      fakeVisionShift = Pose2d.kZero;
      resetEstimator(compose(simPoseOffset, real.get()));
      return;
    }
    resetOdometry(compose(inverse(fakeVisionShift), getPose()));
    fakeVisionShift = Pose2d.kZero;
  }

  // Sim gyro: maple-sim's numbers for a Pigeon 2 (COTS.ofPigeon2): drifts about 0.5
  // degrees per 30 s, and each turn-rate reading is off by a random amount averaging 2% of
  // the rate.
  public static final double SIM_GYRO_DRIFT_DEG_PER_30S = 0.5;
  public static final double SIM_GYRO_RATE_NOISE = 0.02;

  /**
   * Simulated Pigeon 2. YAGSL always simulates a generic gyro (COTS.ofGenericGyro: 5
   * degrees of drift per 30 s, 6% turn-rate noise), whatever gyro the robot has, and
   * maple-sim's gyro also jumps several degrees whenever the robot bumps a wall or the
   * tower (its "impact" drift). Together they made the estimated heading wander up to
   * about 12 degrees in a few minutes of driving, so the estimated position drifted 0.4 to
   * 1 m from where the sim robot really was and auto aim pointed off center. This one has
   * the Pigeon 2's noise and no impact jumps.
   */
  private static final class SimPigeon2 extends swervelib.simulation.ironmaple.simulation.drivesims.GyroSimulation {
    private final double driftDegPer30s, rateNoise;
    private final java.util.Random random = new java.util.Random(1208); // same noise every run
    private Rotation2d reading;
    private double measuredRate = 0;

    SimPigeon2(double driftDegPer30s, double rateNoise, Rotation2d start) {
      super(driftDegPer30s, rateNoise);
      this.driftDegPer30s = driftDegPer30s;
      this.rateNoise = rateNoise;
      reading = start;
    }

    @Override
    public void updateSimulationSubTick(double actualRadPerSec) {
      double dt = swervelib.simulation.ironmaple.simulation.SimulatedArena.getSimulationDt()
          .in(edu.wpi.first.units.Units.Seconds);
      measuredRate = actualRadPerSec + random.nextGaussian() * rateNoise * Math.abs(actualRadPerSec);
      double driftDeg = random.nextGaussian() * driftDegPer30s / 30 * dt;
      reading = reading.plus(Rotation2d.fromRadians(measuredRate * dt + Math.toRadians(driftDeg)));
    }

    @Override
    public void setRotation(Rotation2d rotation) {
      reading = rotation;
    }

    @Override
    public Rotation2d getGyroReading() {
      return reading;
    }

    @Override
    public edu.wpi.first.units.measure.AngularVelocity getMeasuredAngularVelocity() {
      return edu.wpi.first.units.Units.RadiansPerSecond.of(measuredRate);
    }

    @Override
    public Rotation2d[] getCachedGyroReadings() {
      Rotation2d[] readings = super.getCachedGyroReadings();
      java.util.Arrays.fill(readings, reading);
      return readings;
    }
  }

  /**
   * Sim only: replaces YAGSL's simulated gyro with a SimPigeon2 with these errors, keeping
   * the current reading. Does nothing on the real robot.
   */
  public void setSimGyroModel(double driftDegPer30s, double rateNoise) {
    swerveDrive.getMapleSimDrive().ifPresent(sim -> {
      try {
        var gyro = new SimPigeon2(driftDegPer30s, rateNoise, sim.getGyroSimulation().getGyroReading());
        var simField = swervelib.simulation.ironmaple.simulation.drivesims.SwerveDriveSimulation.class
            .getDeclaredField("gyroSimulation");
        simField.setAccessible(true);
        simField.set(sim, gyro);
        var imuField = SwerveDrive.class.getDeclaredField("simIMU");
        imuField.setAccessible(true);
        var imuGyroField = swervelib.simulation.SwerveIMUSimulation.class.getDeclaredField("gyroSimulation");
        imuGyroField.setAccessible(true);
        imuGyroField.set(imuField.get(swerveDrive), gyro);
      } catch (ReflectiveOperationException e) {
        DriverStation.reportWarning("Couldn't change the sim gyro: " + e, false);
      }
    });
  }

  /**
   * Sim only: whenever the robot is nearly still, put the code's position on the sim
   * robot's real position (plus any pose offset from resetting the gyro or pose, and any
   * fake vision readings, driver X). Pushing or sliding against the hub, tower, walls or trench
   * moves the robot without turning its wheels, so plain odometry drifted 0.5 to 1 m in a
   * minute of driving and auto aim pointed off center. The real robot has no camera to
   * correct that, so on the real robot this does nothing and the drift is real.
   */
  public boolean simFollowsRealPose = true;
  private java.util.concurrent.locks.Lock odometryLock;
  // Sim: where the code says the robot is, relative to the sim robot (setPoseKeepingSimRobot).
  private Pose2d simPoseOffset = Pose2d.kZero;
  private static final double SIM_FOLLOW_BELOW_METERS_PER_S = 0.2;
  private static final double SIM_FOLLOW_BELOW_DEG_PER_S = 2;

  private void followSimPose() {
    if (!simFollowsRealPose) {
      return;
    }
    swerveDrive.getSimulationDriveTrainPose().ifPresent(real -> {
      // Only while nearly still: the sim's pose is about one loop ahead of the code's, so
      // matching it while moving would put the code's pose ahead of where it would be
      // (about 9 cm at full speed), which made auto aim swing past in the sim.
      var sim = swerveDrive.getMapleSimDrive().orElseThrow();
      ChassisSpeeds v = sim.getDriveTrainSimulatedChassisSpeedsRobotRelative();
      if (Math.hypot(v.vxMetersPerSecond, v.vyMetersPerSecond) > SIM_FOLLOW_BELOW_METERS_PER_S
          || Math.abs(Math.toDegrees(v.omegaRadiansPerSecond)) > SIM_FOLLOW_BELOW_DEG_PER_S) {
        return;
      }
      // Only when it has drifted: a reset clears the estimator's history, and a vision
      // reading (fake vision, X) is ignored until there's history again.
      Pose2d target = compose(fakeVisionShift, compose(simPoseOffset, real));
      Pose2d now = getPose();
      if (now.getTranslation().getDistance(target.getTranslation()) < 0.01
          && Math.abs(now.getRotation().minus(target.getRotation()).getDegrees()) < 0.2) {
        return;
      }
      resetEstimator(target);
    });
  }

  /** Whether fake vision readings are moving the position estimate right now. */
  public boolean hasFakeVision() {
    return !fakeVisionShift.equals(Pose2d.kZero);
  }

  public SwerveDrive getSwerveDrive() {
    return swerveDrive;
  }
}
