// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.Constants;
import frc.robot.field.FieldGame;
import frc.robot.pathing.AvoidObstacles;
import swervelib.SwerveDrive;

/** Maple-sim field geometry, gyro model and simulated vision corrections. */
final class DriveSimulation {
  private final SwerveSubsystem drive;
  private final SwerveDrive swerveDrive;

  DriveSimulation(SwerveSubsystem drive) {
    this.drive = drive;
    this.swerveDrive = drive.getSwerveDrive();
  }

  private static final java.util.List<org.dyn4j.dynamics.Body> stockObstacles = new java.util.ArrayList<>();
  private static final java.util.List<org.dyn4j.dynamics.Body> fieldObstacles = new java.util.ArrayList<>();
  private static boolean stockTaken;

  /**
   * Sim only: the sim's robot is smaller than the real bumpered robot (about 0.64 m, not 0.85),
   * so it drove into the edges of obstacles. Make its collision shape the bumpered size.
   */
  void sizeSimRobot() {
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
  static void addMissingTrenchWall() {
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
    Pose2d before = drive.getPose();
    swerveDrive.addVisionMeasurement(new Pose2d(3, 3, Rotation2d.fromDegrees(65)), Timer.getFPGATimestamp());
    Pose2d after = drive.getPose();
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
      drive.resetEstimator(compose(simPoseOffset, real.get()));
      return;
    }
    drive.resetOdometry(compose(inverse(fakeVisionShift), drive.getPose()));
    fakeVisionShift = Pose2d.kZero;
  }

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

  // Sim: where the code says the robot is, relative to the sim robot (setPoseKeepingSimRobot).
  private Pose2d simPoseOffset = Pose2d.kZero;
  private static final double SIM_FOLLOW_BELOW_METERS_PER_S = 0.2;
  private static final double SIM_FOLLOW_BELOW_DEG_PER_S = 2;

  /**
   * Sim only: whenever the robot is nearly still, put the code's position on the sim
   * robot's real position (plus any pose offset from resetting the gyro or pose, and any
   * fake vision readings, driver X). Pushing or sliding against the hub, tower, walls or trench
   * moves the robot without turning its wheels, so plain odometry drifted 0.5 to 1 m in a
   * minute of driving and auto aim pointed off center. The real robot has no camera to
   * correct that, so on the real robot this does nothing and the drift is real.
   */
  void followSimPose() {
    if (!drive.simFollowsRealPose) {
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
      Pose2d now = drive.getPose();
      if (now.getTranslation().getDistance(target.getTranslation()) < 0.01
          && Math.abs(now.getRotation().minus(target.getRotation()).getDegrees()) < 0.2) {
        return;
      }
      drive.resetEstimator(target);
    });
  }

  /** Whether fake vision readings are moving the position estimate right now. */
  public boolean hasFakeVision() {
    return !fakeVisionShift.equals(Pose2d.kZero);
  }

  void resetOffsets() {
    fakeVisionShift = Pose2d.kZero;
    simPoseOffset = Pose2d.kZero;
  }

  void setOffset(Pose2d pose, Pose2d real) {
    fakeVisionShift = Pose2d.kZero;
    simPoseOffset = compose(pose, inverse(real));
  }
}
