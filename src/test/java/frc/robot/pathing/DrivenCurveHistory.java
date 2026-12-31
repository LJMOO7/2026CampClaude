package frc.robot.pathing;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;

/** The training report needs the total count and only the last three driven curves. */
public final class DrivenCurveHistory implements AutoCloseable {
  static final int LIMIT = 3;
  private final ArrayDeque<List<double[]>> recent = new ArrayDeque<>(LIMIT);
  private int total;

  public DrivenCurveHistory() {
    BezierRoute.observeDrivenCurves(this::record);
  }

  public int total() {
    return total;
  }

  public List<List<double[]>> snapshot() {
    return List.copyOf(recent);
  }

  @Override
  public void close() {
    BezierRoute.observeDrivenCurves(null);
    recent.clear();
  }

  private void record(RoutePath path) {
    var shape = new ArrayList<double[]>();
    for (var waypoint : path.getWaypoints()) {
      var p = waypoint.anchor();
      var in = waypoint.prevControl() == null ? p : waypoint.prevControl();
      var out = waypoint.nextControl() == null ? p : waypoint.nextControl();
      shape.add(new double[] {p.getX(), p.getY(), in.getX(), in.getY(), out.getX(), out.getY()});
    }
    total++;
    if (recent.size() == LIMIT) recent.removeFirst();
    recent.addLast(shape);
  }
}
