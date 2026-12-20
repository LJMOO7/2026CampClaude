package frc.robot.pathing;

import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.ConstraintsZone;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.RotationTarget;
import com.pathplanner.lib.path.Waypoint;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.List;

/** A route already expressed in field coordinates, with no PathPlanner events. */
final class GeneratedPath extends PathPlannerPath {
  private PathPlannerTrajectory preparedTrajectory;

  GeneratedPath(List<Waypoint> waypoints, List<RotationTarget> turns, List<ConstraintsZone> zones,
      PathConstraints limits, GoalEndState goal) {
    super(waypoints, turns, List.of(), zones, List.of(), limits, null, goal, false);
    preventFlipping = true;
  }

  /** Run on the planner thread before handing this path to the follower. */
  void prepare(ChassisSpeeds speeds, Rotation2d heading, RobotConfig config) {
    preparedTrajectory = super.generateTrajectory(speeds, heading, config);
  }

  @Override
  public PathPlannerTrajectory generateTrajectory(ChassisSpeeds speeds, Rotation2d heading, RobotConfig config) {
    return preparedTrajectory != null ? preparedTrajectory : super.generateTrajectory(speeds, heading, config);
  }
}
