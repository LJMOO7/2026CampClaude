// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.subsystems.vision.Vision;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Consumer;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import swervelib.SwerveDrive;

/** Live and replay pose estimation. A reset notifies the pather and QuestNav exactly once. */
final class DriveOdometry {
  /** Sliding faster than this (m/s) or turning faster than this (rad/s) throws the pose off a little. */
  private static final double SLIDE_SPEED = 0.2;
  private static final double QUICK_TURN_RATE = Math.toRadians(150);
  /** How long after that the headset may correct it faster (seconds). */
  private static final double FAST_MOTION_SECONDS = 1.5;

  private final DriveSimulation simulation;
  private final SwerveDrive swerveDrive;
  private final boolean replay = Logger.hasReplaySource();
  private final DriveIO driveIO;
  private final GyroIO gyroIO;
  private final DriveIOInputsAutoLogged driveInputs = new DriveIOInputsAutoLogged();
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private SlideOdometry replayEstimator;
  // Null if it couldn't be put into YAGSL (plain odometry then).
  private final SlideOdometry slideOdometry;
  private final LoggedNetworkBoolean slideCorrection =
      new LoggedNetworkBoolean("/SmartDashboard/Drive/Slide Correction", true);
  private double lastFastMotion = Double.NEGATIVE_INFINITY;
  private Pose2d replayInitialPose;
  private double lastSimUpdate = Double.NaN;
  private SwerveModulePosition[] lastModulePositions;
  private double wheelHeading = 0;

  // Alert (Elastic "Alerts" tile) when the Pigeon 2 gyro stops talking.
  private final Alert gyroAlert = new Alert(
      "Gyro Disconnected: The Pigeon 2 isn't responding.",
      AlertType.kError);
  // Robot pose in WPILib's typed Pose2d format, for AdvantageScope.
  // The Field2d pose (SmartDashboard/Field/Robot) stores the heading in degrees,
  // which AdvantageScope reads as radians, so the robot looks like it spins about 57x too fast.
  private final StructPublisher<Pose2d> posePublisher = NetworkTableInstance.getDefault()
      .getStructTopic("/Robot/Pose", Pose2d.struct).publish();

  DriveOdometry(SwerveDrive swerveDrive, DriveSimulation simulation) {
    this.swerveDrive = swerveDrive;
    this.simulation = simulation;
    driveIO = replay ? inputs -> {} : DriveIO.yagSl(swerveDrive);
    gyroIO = replay ? inputs -> {} : GyroIO.yagSl(swerveDrive);
    if (RobotBase.isSimulation()) {
      // In sim, resetOdometry also teleports the MapleSim chassis. Stop YAGSL's notifier
      // once so the scheduler can safely reset just the public estimator when needed.
      // YAGSL then uses five physics substeps per manual 20 ms update. Replay uses none.
      swerveDrive.stopOdometryThread();
    }
    if (replay) {
      slideOdometry = null;
    } else if (RobotBase.isSimulation()) {
      slideOdometry = SlideOdometry.install(swerveDrive);
    } else {
      swerveDrive.stopOdometryThread(); // not while its estimator is being replaced
      slideOdometry = SlideOdometry.install(swerveDrive);
      swerveDrive.setOdometryPeriod(0.02); // YAGSL's own setting; starts it again
    }
  }

  void periodic(Vision vision) {
    if (slideOdometry != null) slideOdometry.setEnabled(slideCorrection.get());
    if (replayEstimator != null) replayEstimator.setEnabled(slideCorrection.get());
    if (isPhysicsSimulation()) {
      // Training can poll the scheduler several times while simulation time is frozen.
      double now = Timer.getFPGATimestamp();
      if (now != lastSimUpdate) {
        swerveDrive.updateOdometry();
        lastSimUpdate = now;
      }
    } else if (!replay && vision != null) {
      swerveDrive.updateOdometry();
    }
    if (!replay && vision != null) vision.updatePoseEstimation(swerveDrive);
    if (isPhysicsSimulation()) simulation.followSimPose();
    driveIO.updateInputs(driveInputs);
    gyroIO.updateInputs(gyroInputs);
    Logger.processInputs("Drive", driveInputs);
    Logger.processInputs("Gyro", gyroInputs);
    trackWheelHeading();
    if (replay && driveInputs.modulePositions.length == swerveDrive.getModules().length) {
      var yaw = Rotation2d.fromRadians(gyroInputs.rawYawRadians);
      if (replayEstimator == null) {
        replayEstimator = new SlideOdometry(swerveDrive.kinematics, SlideOdometry.wheelLocations(swerveDrive), yaw,
            driveInputs.modulePositions,
            replayInitialPose == null ? driveInputs.estimatedPose : replayInitialPose);
      }
      replayEstimator.updateWithTime(Timer.getFPGATimestamp(), yaw, driveInputs.modulePositions);
    }
    var estimator = replay ? replayEstimator : slideOdometry;
    double slide = estimator == null ? 0 : estimator.getSlideSpeed();
    if (slide > SLIDE_SPEED || Math.abs(gyroInputs.yawRateRadiansPerSecond) > QUICK_TURN_RATE) {
      lastFastMotion = Timer.getFPGATimestamp();
    }
    SmartDashboard.putNumber("Drive/Slide (m per s)", Math.round(slide * 100) / 100.0);
    Logger.recordOutput("Drive/SlideSpeed", slide);
    Logger.recordOutput("Drive/Pose", getPose());
    posePublisher.set(getPose());
    gyroAlert.set(isGyroDisconnected());
  }

  /** True when the Pigeon 2 gyro isn't talking (the same check as the Gyro Disconnected alert). */
  public boolean isGyroDisconnected() {
    return !gyroInputs.connected;
  }

  /**
   * True during a slide or a quick turn and for a moment after it, when the wheels have probably
   * just thrown the pose off a little. The headset, if it is in use, then corrects it faster.
   */
  public boolean movedFastLately() {
    return Timer.getFPGATimestamp() - lastFastMotion < FAST_MOTION_SECONDS;
  }

  private void trackWheelHeading() {
    var positions = driveInputs.modulePositions;
    if (positions.length != swerveDrive.getModules().length) return;
    if (lastModulePositions != null) {
      double turned = swerveDrive.kinematics.toTwist2d(lastModulePositions, positions).dtheta;
      if (Double.isFinite(turned)) wheelHeading += turned;
    }
    lastModulePositions = new SwerveModulePosition[positions.length];
    for (int i = 0; i < positions.length; i++) {
      lastModulePositions[i] = positions[i].copy();
    }
  }

  /**
   * How far the wheels say the robot has turned since the code started (radians), without the
   * gyro. Wheels slip, so it is only good for comparing turns over a short time.
   */
  public double getWheelHeadingRadians() {
    return wheelHeading;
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

  public void resetOdometry(Pose2d initialHolonomicPose) {
    if (replay) {
      resetEstimator(initialHolonomicPose);
    } else {
      swerveDrive.resetOdometry(initialHolonomicPose);
    }
    // A reset sets the pose outright (and in the sim moves the sim robot there): no fakes
    // or offsets left in it.
    simulation.resetOffsets();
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

  void poseWasReset() {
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
    simulation.setOffset(pose, real.get());
    resetEstimator(pose);
    poseWasReset();
  }

  /** Sets only the code's pose estimate (not the sim robot). */
  void resetEstimator(Pose2d pose) {
    if (replay) {
      if (replayEstimator == null) {
        replayInitialPose = pose;
      } else {
        replayEstimator.resetPosition(Rotation2d.fromRadians(gyroInputs.rawYawRadians), driveInputs.modulePositions, pose);
      }
      return;
    }
    if (isPhysicsSimulation()) {
      // All estimator writes now run on the scheduler thread. Preserve simulated ground
      // truth and velocity during drift correction, fake vision and pose-offset tests.
      swerveDrive.swerveDrivePoseEstimator.resetPosition(swerveDrive.getYaw(), swerveDrive.getModulePositions(), pose);
    } else {
      // On hardware YAGSL owns its odometry thread and synchronizes this public reset.
      swerveDrive.resetOdometry(pose);
    }
  }

  public Pose2d getPose() {
    if (!replay) return swerveDrive.getPose();
    if (replayEstimator != null) return replayEstimator.getEstimatedPosition();
    return replayInitialPose == null ? driveInputs.estimatedPose : replayInitialPose;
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

  private boolean isRedAlliance() {
    return DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red;
  }

  /** In simulation, turn the model to match the alliance. The real robot is pointed by hand. */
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

  public ChassisSpeeds getFieldVelocity() {
    return replay ? ChassisSpeeds.fromRobotRelativeSpeeds(getRobotVelocity(), getPose().getRotation())
        : swerveDrive.getFieldVelocity();
  }

  public ChassisSpeeds getRobotVelocity() {
    return replay ? driveInputs.robotVelocity : swerveDrive.getRobotVelocity();
  }
}
