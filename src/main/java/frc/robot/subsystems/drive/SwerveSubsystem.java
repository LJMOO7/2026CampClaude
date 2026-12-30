// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.trajectory.Trajectory;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.subsystems.vision.Vision;
import frc.robot.util.LoopTiming;
import java.io.File;
import java.util.Arrays;
import java.util.Optional;
import java.util.function.BiFunction;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import swervelib.SwerveDrive;
import swervelib.parser.SwerveControllerConfiguration;
import swervelib.parser.SwerveDriveConfiguration;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;
import swervelib.telemetry.SwerveDriveTelemetry;

public class SwerveSubsystem extends SubsystemBase {

  private final SwerveDrive swerveDrive;
  private final DriveOdometry odometry;

  public enum DriveState {
    DRIVING, HUB_AIM, QUICK_TURN, PATHER_TRIP, DRIVE_TO_POINT, POSE_ONLY, X_LOCK
  }

  private final DriveSpeeds speeds;
  private final DriveSimulation simulation;
  private final DriveBrake brake;
  private final DrivePaths paths;
  private final DriveControl control;
  private final DriveAlignment alignment;
  private final SwerveCommands commands;
  /**
   * Enable vision odometry updates while driving.
   */
  private final boolean visionDriveTest = false;
  /**
   * PhotonVision class to keep an accurate odometry.
   */
  private Vision vision;

  public SwerveSubsystem(File directory) {
    this(createDrive(directory));
    if (RobotBase.isSimulation()) simulation.sizeSimRobot();
    swerveDrive.setHeadingCorrection(false);
    swerveDrive.setCosineCompensator(false);
    swerveDrive.setAngularVelocityCompensation(true, true, 0.1);
    setSimGyroModel(SIM_GYRO_DRIFT_DEG_PER_30S, SIM_GYRO_RATE_NOISE);
    swerveDrive.setModuleEncoderAutoSynchronize(false, 1);
    if (visionDriveTest) {
      setupPhotonVision();
      swerveDrive.stopOdometryThread();
    }
    setupPathPlanner();
  }

  private static SwerveDrive createDrive(File directory) {
    Pose2d startingPose = new Pose2d(16, 4, Rotation2d.k180deg);
    // Configure the Telemetry before creating the SwerveDrive to avoid unnecessary
    // objects being created.
    // HIGH (every module's and the gyro's details, sent inside the odometry loop) only in the
    // sim; it costs loop time on the roboRIO. POSE is the lowest level that still sends what
    // the Elastic layout uses: INFO feeds the Swerve widget (/SmartDashboard/swerve), and
    // POSE adds the Field widget (/SmartDashboard/Field).
    SwerveDriveTelemetry.verbosity = RobotBase.isSimulation() ? TelemetryVerbosity.HIGH : TelemetryVerbosity.POSE;
    if (RobotBase.isSimulation()) {
      DriveSimulation.addMissingTrenchWall();
      applySimField();
    }
    try {
      return new SwerveParser(directory).createSwerveDrive(Constants.MAX_SPEED, startingPose);
    } catch (Exception e) {
      throw new RuntimeException(e);
    }
  }

  public SwerveSubsystem(SwerveDriveConfiguration driveCfg, SwerveControllerConfiguration controllerCfg) {
    this(new SwerveDrive(driveCfg, controllerCfg, Constants.MAX_SPEED, new Pose2d(2, 0, Rotation2d.kZero)));
  }

  private SwerveSubsystem(SwerveDrive swerveDrive) {
    this.swerveDrive = swerveDrive;
    speeds = new DriveSpeeds(swerveDrive);
    simulation = new DriveSimulation(this);
    odometry = new DriveOdometry(swerveDrive, simulation);
    brake = new DriveBrake(swerveDrive);
    paths = new DrivePaths(this);
    control = new DriveControl(this);
    alignment = new DriveAlignment(this);
    commands = new SwerveCommands(this);
  }

  public DriveControl control() {
    return control;
  }

  public DriveAlignment alignment() {
    return alignment;
  }

  public boolean isSlowMode() {
    return speeds.isSlowMode();
  }

  public void setSlowSpeed() {
    speeds.setSlowSpeed();
  }

  public void setFastSpeed() {
    speeds.setFastSpeed();
  }

  public void adjustTopSpeed(double stepFeetPerSecond) {
    speeds.adjustTopSpeed(stepFeetPerSecond);
  }

  public void setTopSpeed(double feetPerSecond) {
    speeds.setTopSpeed(feetPerSecond);
  }

  public boolean isGyroDisconnected() {
    return odometry.isGyroDisconnected();
  }

  /** True during and just after a slide or quick turn, which throw the pose off a little. */
  public boolean movedFastLately() {
    return odometry.movedFastLately();
  }

  /** How far the wheels say the robot has turned since the code started (radians), without the gyro. */
  public double getWheelHeadingRadians() {
    return odometry.getWheelHeadingRadians();
  }

  public double getGyroYawRadians() {
    return odometry.getGyroYawRadians();
  }

  public double getGyroYawRateRadiansPerSecond() {
    return odometry.getGyroYawRateRadiansPerSecond();
  }

  public boolean isPhysicsSimulation() {
    return odometry.isPhysicsSimulation();
  }

  public void setupPhotonVision() {
    vision = new Vision();
  }

  @Override
  public void periodic() {
    odometry.periodic(visionDriveTest ? vision : null);
    Logger.recordOutput("Drive/WantedState", wantedState());
    Logger.recordOutput("Drive/CurrentState", currentState());
    speeds.publish(getRobotVelocity());
    LoopTiming.mark("Swerve");
  }

  public static void applySimField() {
    DriveSimulation.applySimField();
  }

  public double getLastCommandedSpeed() {
    return paths.getLastCommandedSpeed();
  }

  public double getLastAvoidChange() {
    return paths.getLastAvoidChange();
  }

  /** Sim only: stops the simulated robot dead, so a teleport doesn't carry the old speed. */
  public void zeroSimVelocity() {
    if (isPhysicsSimulation()) {
      swerveDrive.getMapleSimDrive().ifPresent(sim -> sim.setRobotSpeeds(new ChassisSpeeds()));
      simRamped = new ChassisSpeeds();
      swerveDrive.setChassisSpeeds(new ChassisSpeeds());
    }
  }

  public void setPathHeadingTarget(Supplier<Optional<Rotation2d>> headingTarget) {
    paths.setPathHeadingTarget(headingTarget);
  }

  public void setupPathPlanner() {
    paths.setupPathPlanner();
  }

  public Command getAutonomousCommand(String pathName) {
    return new PathPlannerAuto(pathName);
  }

  public PathPlannerAuto buildAuto(String name, BiFunction<PathPlannerPath, Command, Command> wrapPath) {
    return paths.buildAuto(name, wrapPath);
  }

  public Command driveToPose(Pose2d pose) {
    return paths.driveToPose(pose);
  }

  public PathConstraints startConstraints() {
    return paths.startConstraints();
  }

  public RobotConfig pathConfig() {
    return paths.pathConfig();
  }

  public Command followPath(com.pathplanner.lib.path.PathPlannerPath path) {
    return paths.followPath(path);
  }

  public Command driveWithSetpointGeneratorFieldRelative(Supplier<ChassisSpeeds> fieldRelativeSpeeds) {
    return commands.driveWithSetpointGeneratorFieldRelative(fieldRelativeSpeeds);
  }

  public Command sysIdDriveMotorCommand() {
    return commands.sysIdDriveMotorCommand();
  }

  public Command sysIdAngleMotorCommand() {
    return commands.sysIdAngleMotorCommand();
  }

  public Command centerModulesCommand() {
    return commands.centerModulesCommand();
  }

  public Command driveToDistanceCommand(double distanceInMeters, double speedInMetersPerSecond) {
    return commands.driveToDistanceCommand(distanceInMeters, speedInMetersPerSecond);
  }

  public void replaceSwerveModuleFeedforward(double kS, double kV, double kA) {
    commands.replaceSwerveModuleFeedforward(kS, kV, kA);
  }

  public Command driveCommand(DoubleSupplier x, DoubleSupplier y, DoubleSupplier rotation) {
    return commands.driveCommand(x, y, rotation);
  }

  public Command driveCommand(DoubleSupplier x, DoubleSupplier y, DoubleSupplier headingX, DoubleSupplier headingY) {
    return commands.driveCommand(x, y, headingX, headingY);
  }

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
      driveFieldOriented(simFriction(simRamp(velocity.get())));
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
    control.poseOnlyChanged();
    poseOnlyTurnRate = 0;
    if (wasOn && !on && RobotBase.isReal()) {
      odometry.poseWasReset(); // the hand-placed position is final now: tell the headset once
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
    simulation.resetOffsets();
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

  ChassisSpeeds simRamp(ChassisSpeeds requested) {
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

  /**
   * Tests only: makes the sim's wheels lose this many volts to friction, like the real robot's.
   * YAGSL's drive feedforward is only volts per m/s, with nothing extra to overcome friction, so
   * the real wheels turn slower than asked, and small requests barely move the robot. The sim's
   * wheels reach any speed asked for. Ignored on the real robot.
   */
  public void setSimFriction(double volts) {
    simFrictionVolts = volts;
    // YAGSL ignores wheel speeds under 1% of top speed. simFriction does that itself, on the
    // speed asked for; YAGSL would do it on what is left after friction, and stop the wheels early.
    for (var module : swerveDrive.getModules()) module.setAntiJitter(volts <= 0);
  }

  private double simFrictionVolts = 0;

  ChassisSpeeds simFriction(ChassisSpeeds requested) {
    if (simFrictionVolts <= 0 || !RobotBase.isSimulation()) {
      return requested;
    }
    double lost = simFrictionVolts / 12 * Constants.MAX_SPEED; // m/s
    Rotation2d heading = getHeading();
    var states = swerveDrive.kinematics.toSwerveModuleStates(
        ChassisSpeeds.fromFieldRelativeSpeeds(requested, heading));
    for (var state : states) {
      double asked = Math.abs(state.speedMetersPerSecond);
      double left = asked <= 0.01 * swerveDrive.getMaximumModuleDriveVelocity() ? 0 : Math.max(0, asked - lost);
      state.speedMetersPerSecond = Math.copySign(left, state.speedMetersPerSecond);
    }
    return ChassisSpeeds.fromRobotRelativeSpeeds(swerveDrive.kinematics.toChassisSpeeds(states), heading);
  }

  public void drive(ChassisSpeeds velocity) {
    swerveDrive.drive(velocity);
  }

  public void setPathPlannerMayResetPose(boolean allowed) {
    paths.setPathPlannerMayResetPose(allowed);
  }

  public void resetOdometry(Pose2d pose) {
    odometry.resetOdometry(pose);
  }

  /** A known field spot supplies position only. Keep the heading used by field-relative driving. */
  public void resetTranslation(Translation2d position) {
    // YAGSL's odometry heading includes the gyro-to-field offset. Raw yaw can differ even
    // when the robot is perfectly aligned, for example after an alliance or auto reset.
    resetOdometry(new Pose2d(position, getHeading()));
  }

  public void onPoseReset(Consumer<Pose2d> listener) {
    odometry.onPoseReset(listener);
  }

  public void addVisionMeasurement(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
    odometry.addVisionMeasurement(pose, timestampSeconds, stdDevs);
  }

  public void setPoseKeepingSimRobot(Pose2d pose) {
    odometry.setPoseKeepingSimRobot(pose);
  }

  void resetEstimator(Pose2d pose) {
    odometry.resetEstimator(pose);
  }

  public Pose2d getPose() {
    return odometry.getPose();
  }

  public void setChassisSpeeds(ChassisSpeeds chassisSpeeds) {
    swerveDrive.setChassisSpeeds(chassisSpeeds);
  }

  public void postTrajectory(Trajectory trajectory) {
    swerveDrive.postTrajectory(trajectory);
  }

  public void zeroGyro() {
    odometry.zeroGyro();
  }

  public void zeroGyroWithAlliance() {
    odometry.zeroGyroWithAlliance();
  }

  public void setMotorBrake(boolean brakeMode) {
    brake.setMotorBrake(brakeMode);
    if (!brakeMode) control.coast();
    publishLockMode();
  }

  public void waitForIdleModeSends() throws InterruptedException, java.util.concurrent.ExecutionException {
    brake.waitForIdleModeSends();
  }

  public DriveState wantedState() {
    return control.wantedState();
  }

  public DriveState currentState() {
    return control.currentState();
  }

  public void holdXLock() {
    if (isXLocked()) lock();
  }

  public void setXLocked(boolean locked) {
    control.setXLocked(locked);
    SmartDashboard.putBoolean("Drive/Locked", isXLocked());
    publishLockMode();
  }

  public boolean isXLocked() {
    return currentState() == DriveState.X_LOCK;
  }

  String lockMode() {
    return brake.lockMode(isXLocked());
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

  public ChassisSpeeds getTargetSpeeds(double x, double y, double headingX, double headingY) {
    return commands.getTargetSpeeds(x, y, headingX, headingY);
  }

  public ChassisSpeeds getTargetSpeeds(double x, double y, Rotation2d angle) {
    return commands.getTargetSpeeds(x, y, angle);
  }

  public ChassisSpeeds getFieldVelocity() {
    return odometry.getFieldVelocity();
  }

  public ChassisSpeeds getRobotVelocity() {
    return odometry.getRobotVelocity();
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

  // Sim gyro: maple-sim's numbers for a Pigeon 2 (COTS.ofPigeon2): drifts about 0.5
  // degrees per 30 s, and each turn-rate reading is off by a random amount averaging 2% of
  // the rate.
  public static final double SIM_GYRO_DRIFT_DEG_PER_30S = 0.5;
  public static final double SIM_GYRO_RATE_NOISE = 0.02;
  public boolean simFollowsRealPose = true;

  public void addFakeVisionReading() {
    simulation.addFakeVisionReading();
  }

  public void removeFakeVisionReadings() {
    simulation.removeFakeVisionReadings();
  }

  public boolean hasFakeVision() {
    return simulation.hasFakeVision();
  }

  public void setSimGyroModel(double driftDegPer30s, double rateNoise) {
    simulation.setSimGyroModel(driftDegPer30s, rateNoise);
  }

  public SwerveDrive getSwerveDrive() {
    return swerveDrive;
  }
}
