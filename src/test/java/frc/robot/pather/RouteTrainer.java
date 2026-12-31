package frc.robot.pather;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.RobotContainer;
import frc.robot.pathing.AvoidObstacles;
import frc.robot.pathing.BezierRoute;
import frc.robot.pathing.DrivenCurveHistory;
import frc.robot.pathing.TripPlanner;
import frc.robot.simulation.Traffic;
import frc.robot.subsystems.drive.SwerveSubsystem;
import java.io.PrintWriter;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Random;

/**
 * Training data: many random multi-target trips driven by the real robot code (controls, scheduler,
 * RouteDrive, path follower and maple-sim drivetrain) at its normal speeds. {@link RouteTrainingTest} starts
 * one program per robot (a "shard"), numbered by training.shard, so several run at once. Every trip is written
 * as one JSON line with the plan, the driven path and what was wrong with it, for training/analyze.py in
 * LJMOO7/robot-sim-tools to criticise.
 */
final class RouteTrainer {
  private static XboxControllerSim pad;
  private static DoubleArrayPublisher requests;
  private static SwerveSubsystem drive;
  private static final CommandScheduler scheduler = CommandScheduler.getInstance();
  private static final double FIELD_X = 16.541, FIELD_Y = 8.052;
  private static final double TICK = 0.02;

  private RouteTrainer() {}

  public static void main(String[] args) throws Exception {
    int code = 0;
    try {
      setup();
      trips();
    } catch (Throwable t) {
      t.printStackTrace();
      code = 1;
    }
    System.out.flush();
    System.err.flush();
    // The trips are already written. Skip native cleanup, which can crash after a good run.
    Runtime.getRuntime().halt(code);
  }

  // --- Several robots on one field: the shards run the same trip number at the same time, one tick in step, and
  // see each other through small files. Robots slow and stop for each other (Traffic) so they never touch.
  private static final int DONE_ALL = 9999;
  private static int me;
  private static boolean lockstepBroken;
  private static double minSep, nearestNow;
  private static int contacts, yielded, partners;

  private static Path liveFile(int s) {
    int wave = Integer.getInteger("training.wave", 1);
    return Path.of("training", "batch", String.format("wave-%03d", wave), "live", "shard-" + s + ".txt");
  }

  private static void publish(int trip, int tick, Translation2d at, boolean done) {
    try {
      Path f = liveFile(me);
      Files.createDirectories(f.getParent());
      Path tmp = f.resolveSibling(f.getFileName() + ".tmp");
      Files.writeString(tmp, System.getProperty("training.run", "0") + " " + trip + " " + tick + " " + at.getX() + " "
          + at.getY() + " " + done);
      Files.move(tmp, f, java.nio.file.StandardCopyOption.REPLACE_EXISTING, java.nio.file.StandardCopyOption.ATOMIC_MOVE);
    } catch (java.io.IOException e) {
      lockstepBroken = true;
    }
  }

  /** Another shard's last report: {trip, tick, x, y, done}, or null if it has not reported in this run. */
  private static double[] peek(int s) {
    try {
      String[] w = Files.readString(liveFile(s)).trim().split(" ");
      if (!w[0].equals(System.getProperty("training.run", "0"))) return null;
      return new double[] {Integer.parseInt(w[1]), Integer.parseInt(w[2]), Double.parseDouble(w[3]), Double.parseDouble(w[4]),
          w[5].equals("true") ? 1 : 0};
    } catch (Exception e) {
      return null;
    }
  }

  /** Waits until every other robot on this trip has reached this tick (or finished), then shows them to Traffic. */
  private static void meet(int trip, int tick, long patienceMs) {
    int shards = Integer.getInteger("training.shards", 3);
    if (lockstepBroken) { Traffic.others = List.of(); return; }
    var near = new ArrayList<Traffic.Other>();
    double closest = 1e9;
    int count = 0;
    for (int s = 0; s < shards; s++) {
      if (s == me) continue;
      long until = System.currentTimeMillis() + patienceMs;
      double[] r = peek(s);
      while (true) {
        if (r != null && (r[0] > trip || r[0] == trip && (r[4] == 1 || r[1] >= tick))) break;
        if (System.currentTimeMillis() > until) { lockstepBroken = true; Traffic.others = List.of(); return; }
        try { Thread.sleep(1); } catch (InterruptedException e) { Thread.currentThread().interrupt(); }
        r = peek(s);
      }
      if (r[0] == trip && r[4] == 0) {
        near.add(new Traffic.Other(new Translation2d(r[2], r[3]), s < me));
        count++;
      }
    }
    Traffic.others = near;
    partners = Math.max(partners, count);
    Pose2d me = drive.getPose();
    for (var o : near) closest = Math.min(closest, o.at().getDistance(me.getTranslation()));
    nearestNow = closest;
    minSep = Math.min(minSep, closest);
    if (closest < Traffic.TOUCH) contacts++;
  }

  private static void setup() throws Exception {
    DriverPather.startupQuietSeconds = 0;
    if (!HAL.initialize(500, 0)) throw new IllegalStateException("The simulated robot hardware did not start");
    SimHooks.pauseTiming();
    SimHooks.restartTiming();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(AllianceStationID.Red1);
    DriverStationSim.notifyNewData();
    var robot = new RobotContainer();
    requests = NetworkTableInstance.getDefault().getDoubleArrayTopic("/SmartDashboard/Pather/Request")
        .publish(PubSubOption.keepDuplicates(true));
    pad = new XboxControllerSim(0);
    drive = robot.drivebase();
  }

  private static void step(int ticks) {
    for (int i = 0; i < ticks; i++) {
      // Virtual time runs faster than the planner's thread, so while it plans the simulated clock waits for it
      // (a real robot's clock doesn't run ahead of its planner).
      for (int w = 0; w < 4000 && (status().equals("Planning") || RouteDrive.PLANNING.get() > 0); w++) {
        try { Thread.sleep(5); } catch (InterruptedException e) { Thread.currentThread().interrupt(); }
        scheduler.run();
      }
      SimHooks.stepTiming(TICK);
      DriverStationSim.notifyNewData();
      DriverStation.refreshData();
      scheduler.run();
    }
  }

  private static String status() { return SmartDashboard.getString("Pather/Status", ""); }
  private static boolean active() { return SmartDashboard.getBoolean("Pather/Active", false); }
  private static void request(double... p) { requests.set(p); step(2); }
  private static void hold(boolean down) { pad.setRightBumperButton(down); step(2); }

  private static void reset(boolean red) {
    scheduler.cancelAll();
    pad.setRightBumperButton(false);
    pad.setLeftY(0);
    pad.setRightX(0);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setAllianceStationId(red ? AllianceStationID.Red1 : AllianceStationID.Blue1);
    DriverStationSim.setEnabled(false);
    step(3);
    request();
    DriverStationSim.setEnabled(true);
    step(3);
  }

  private static boolean free(Translation2d p) { return AvoidObstacles.gap(p) > 0.15; }

  /** 2 to 4 targets alternating field halves, like the web page's made-up trips. */
  static List<Translation2d> scenario(Random rnd) {
    int count = 2 + rnd.nextInt(3);
    for (int tries = 0; tries < 500; tries++) {
      boolean right = rnd.nextBoolean();
      var pts = new ArrayList<Translation2d>();
      for (int k = 0; k <= count; k++, right = !right) {
        Translation2d p = null;
        for (int t = 0; t < 30 && (p == null || !free(p)); t++) {
          p = new Translation2d((right ? FIELD_X / 2 + 1 : 0.7) + rnd.nextDouble() * (FIELD_X / 2 - 1.7),
              0.7 + rnd.nextDouble() * (FIELD_Y - 1.4));
        }
        if (!free(p)) break;
        pts.add(p);
      }
      if (pts.size() == count + 1) return pts;
    }
    return List.of(new Translation2d(1.5, 1), new Translation2d(FIELD_X - 1.5, FIELD_Y - 1));
  }

  /** The seed of this shard's trip i: the first one whose start is well away from the other robots' starts. */
  private static long tripSeed(long seed, int shards, int i) {
    int total = Math.min(20, Integer.getInteger("training.trips", 20));
    var starts = new ArrayList<Translation2d>();
    long mine = 0;
    for (int s = 0; s <= me; s++) {
      if (i >= (total - s + shards - 1) / shards) continue;
      long pick = seed * 1_000_003L + s * 10_007L + i;
      for (int v = 0; v < 60; v++) {
        long candidate = pick + v * 104_729L;
        var rnd = new Random(candidate);
        rnd.nextBoolean();
        Translation2d start = scenario(rnd).get(0);
        boolean apart = true;
        for (var o : starts) apart &= o.getDistance(start) > (shards > 4 ? 1.8 : 3.0);
        if (apart || v == 59) { pick = candidate; break; }
      }
      var rnd = new Random(pick);
      rnd.nextBoolean();
      starts.add(scenario(rnd).get(0));
      mine = pick;
    }
    return mine;
  }

  private static void trips() throws Exception {
    // A wave is at most 20 trips in all, shared out between the shards.
    me = Integer.getInteger("training.shard", 0);
    int wave = Integer.getInteger("training.wave", 1), shards = Integer.getInteger("training.shards", 3);
    int total = Math.min(20, Integer.getInteger("training.trips", 20));
    int trips = (total - me + shards - 1) / shards;
    long seed = Long.getLong("training.seed", 1);
    Path dir = Path.of("training", "batch", String.format("wave-%03d", wave));
    Files.createDirectories(dir);
    try (var out = new PrintWriter(Files.newBufferedWriter(dir.resolve("shard-" + me + ".jsonl")))) {
      for (int i = 0; i < trips; i++) {
        var rnd = new Random(tripSeed(seed, shards, i));
        String line;
        try (var curves = new DrivenCurveHistory()) {
          line = trip(rnd, wave, me * 100000 + i, i, curves);
        } catch (Throwable t) {
          line = "{\"wave\":" + wave + ",\"id\":" + (me * 100000 + i) + ",\"error\":\"" + String.valueOf(t).replace("\"", "'") + "\"}";
        }
        publish(i, DONE_ALL, drive.getPose().getTranslation(), true);
        Traffic.others = List.of();
        out.println(line);
        out.flush();
      }
      publish(DONE_ALL, 0, new Translation2d(), true);
      Traffic.others = List.of();
    }
  }

  private static String f(double v) { return String.format(Locale.ROOT, "%.2f", v); }

  private static String path(List<double[]> pts, int every) {
    var sb = new StringBuilder("[");
    for (int i = 0; i < pts.size(); i += every) {
      if (sb.length() > 1) sb.append(',');
      sb.append('[').append(f(pts.get(i)[0])).append(',').append(f(pts.get(i)[1])).append(']');
    }
    return sb.append(']').toString();
  }

  private static String trip(Random rnd, int wave, int id, int index, DrivenCurveHistory curves) {
    boolean red = rnd.nextBoolean();
    reset(red);
    var pts = scenario(rnd);
    Translation2d start = pts.get(0);
    minSep = 1e9;
    contacts = 0;
    yielded = 0;
    partners = 0;
    nearestNow = 1e9;
    Traffic.others = List.of();
    BezierRoute.fallbacks.set(0);
    publish(index, -1, start, false);
    var targets = new ArrayList<>(pts.subList(1, pts.size()));
    Pose2d from = new Pose2d(start, Rotation2d.fromDegrees(rnd.nextInt(360)));
    drive.resetOdometry(from);
    drive.zeroSimVelocity();
    step(15);
    from = drive.getPose();

    // What the planner makes of the whole trip, before it is driven.
    long t0 = System.nanoTime();
    List<Pose2d> planned = null;
    String planError = "";
    try {
      planned = TripPlanner.planWhole(drive::getFieldVelocity, from, List.copyOf(targets), drive.startConstraints());
    } catch (RuntimeException e) {
      planError = String.valueOf(e);
    }
    double planMs = (System.nanoTime() - t0) / 1e6;

    publish(index, 0, from.getTranslation(), false);
    meet(index, 0, 600_000); // 20 JVMs starting on one machine: be patient
    var driven = new ArrayList<double[]>(); // x, y, speed, time
    request(targets.get(0).getX(), targets.get(0).getY());
    hold(true);
    for (int k = 1; k < targets.size(); k++) request(targets.get(k).getX(), targets.get(k).getY());
    int taps = 0, ticks = 0, stalled = 0;
    String last = "";
    var statuses = new ArrayList<String>();
    int maxTicks = 3000;
    boolean sentCurve = false;
    double time = 0;
    while (ticks < maxTicks) {
      step(1);
      ticks++;
      time += TICK;
      Pose2d now = drive.getPose();
      if (!sentCurve && curves.total() > 0) {
        sentCurve = true;
        var first = curves.snapshot().get(0);
        appendLive("{\"k\":\"curve\",\"id\":\"" + wave + ":" + id + "\",\"c\":" + curveJson(first) + "}");
      }
      publish(index, ticks, now.getTranslation(), false);
      meet(index, ticks, 60_000);
      var v = drive.getFieldVelocity();
      double speed = Math.hypot(v.vxMetersPerSecond, v.vyMetersPerSecond);
      driven.add(new double[] {now.getX(), now.getY(), speed, time});
      String s = status();
      if (!s.equals(last)) {
        last = s;
        String head = s.split(" ")[0].split("·")[0];
        if (statuses.isEmpty() || !statuses.get(statuses.size() - 1).equals(head)) statuses.add(head);
      }
      if (ticks > 12 && speed < 0.05 && active()) stalled++;
      if (nearestNow < 2.6 && speed < 0.3 && active()) yielded++;
      if (ticks > 12 && !active() && !s.equals("Planning")) {
        // Stopped before the last target: tap RB again for the next point, like a driver would.
        if (drive.getPose().getTranslation().getDistance(targets.get(targets.size() - 1)) > 0.5 && taps < targets.size() + 2
            && s.startsWith("Stopped")) {
          taps++;
          hold(false);
          hold(true);
          continue;
        }
        break;
      }
    }
    publish(index, DONE_ALL - 1, drive.getPose().getTranslation(), true); // parked: the others no longer drive around it
    Traffic.others = List.of();
    hold(false);
    step(30);
    Pose2d end = drive.getPose();
    driven.add(new double[] {end.getX(), end.getY(), 0, time + 0.6});

    // --- criticism ---
    double len = 0, straight = 0, maxSpeed = 0, sumSpeed = 0, minGap = 1e9;
    int hits = 0;
    boolean inHit = false;
    Translation2d prev = start;
    for (var t : targets) { straight += prev.getDistance(t); prev = t; }
    for (int i = 0; i < driven.size(); i++) {
      var p = driven.get(i);
      if (i > 0) len += Math.hypot(p[0] - driven.get(i - 1)[0], p[1] - driven.get(i - 1)[1]);
      maxSpeed = Math.max(maxSpeed, p[2]);
      sumSpeed += p[2];
      double gap = AvoidObstacles.gap(new Translation2d(p[0], p[1]));
      minGap = Math.min(minGap, gap);
      boolean bad = gap < -0.02;
      if (bad && !inHit) hits++;
      inHit = bad;
    }
    var missed = new ArrayList<Double>();
    var closest = new ArrayList<Double>();
    int cursor = 0;
    for (var t : targets) { // visited in order: look for each target after the previous one
      double best = 1e9;
      int at = cursor;
      for (int i = cursor; i < driven.size(); i++) {
        double d = Math.hypot(driven.get(i)[0] - t.getX(), driven.get(i)[1] - t.getY());
        if (d < best) { best = d; at = i; }
      }
      cursor = at;
      closest.add(best);
      if (best > 0.35) missed.add(best);
    }
    double finalErr = end.getTranslation().getDistance(targets.get(targets.size() - 1));
    double overshoot = 0; // furthest past the last target along the way in
    var goal = targets.get(targets.size() - 1);
    if (driven.size() > 3) {
      var pre = driven.get(Math.max(0, driven.size() - 60));
      Translation2d dir = goal.minus(new Translation2d(pre[0], pre[1]));
      if (dir.getNorm() > 0.1) {
        dir = dir.div(dir.getNorm());
        for (int i = Math.max(0, driven.size() - 120); i < driven.size(); i++) {
          Translation2d d = new Translation2d(driven.get(i)[0], driven.get(i)[1]).minus(goal);
          overshoot = Math.max(overshoot, d.getX() * dir.getX() + d.getY() * dir.getY());
        }
      }
    }
    int loops = 0;
    for (int i = 0; i + 40 < driven.size(); i += 5) {
      for (int j = i + 40; j + 5 < driven.size(); j += 5) {
        if (cross(driven.get(i), driven.get(i + 5), driven.get(j), driven.get(j + 5))) { loops++; i = j; break; }
      }
    }
    double startDelay = time;
    for (var p : driven) { if (p[2] > 0.3) { startDelay = p[3]; break; } }
    double dev = 0, devSum = 0;
    int devN = 0;
    if (planned != null) {
      for (var p : driven) {
        double best = 1e9;
        for (var q : planned) best = Math.min(best, Math.hypot(p[0] - q.getX(), p[1] - q.getY()));
        dev = Math.max(dev, best);
        devSum += best;
        devN++;
      }
    }
    var plannedPts = new ArrayList<double[]>();
    double plannedLen = 0;
    if (planned != null) {
      for (int i = 0; i < planned.size(); i++) {
        plannedPts.add(new double[] {planned.get(i).getX(), planned.get(i).getY()});
        if (i > 0) plannedLen += planned.get(i).getTranslation().getDistance(planned.get(i - 1).getTranslation());
      }
    }
    boolean arrived = finalErr < 0.35 && status().equals("Arrived") || finalErr < 0.2;
    double top = Math.max(1e-6, drive.startConstraints().maxVelocityMPS());
    var sb = new StringBuilder("{");
    sb.append("\"wave\":").append(wave).append(",\"id\":").append(id).append(",\"slot\":").append(index).append(",\"red\":").append(red);
    sb.append(",\"synced\":").append(!lockstepBroken).append(",\"robots\":").append(partners + 1).append(",\"minSep\":").append(f(minSep > 1e8 ? 99 : minSep));
    sb.append(",\"contacts\":").append(contacts).append(",\"yielded\":").append(yielded);
    sb.append(",\"params\":{\"handle\":").append(f(BezierRoute.HANDLE)).append(",\"maxLeg\":").append(f(BezierRoute.MAX_LEG)).append('}');
    sb.append(",\"targets\":[");
    for (int i = 0; i < targets.size(); i++) sb.append(i > 0 ? "," : "").append('[').append(f(targets.get(i).getX())).append(',').append(f(targets.get(i).getY())).append(']');
    sb.append("],\"start\":[").append(f(start.getX())).append(',').append(f(start.getY())).append("]");
    sb.append(",\"plannedOk\":").append(planned != null).append(",\"planMs\":").append(f(planMs));
    if (!planError.isEmpty()) sb.append(",\"planError\":\"").append(planError.replace("\"", "'")).append('"');
    sb.append(",\"arrived\":").append(arrived).append(",\"timedOut\":").append(ticks >= maxTicks);
    sb.append(",\"seconds\":").append(f(time)).append(",\"length\":").append(f(len)).append(",\"straight\":").append(f(straight));
    sb.append(",\"plannedLength\":").append(f(plannedLen)).append(",\"ratio\":").append(f(len / Math.max(0.1, straight)));
    sb.append(",\"avgSpeed\":").append(f(sumSpeed / Math.max(1, driven.size()))).append(",\"maxSpeed\":").append(f(maxSpeed));
    sb.append(",\"topSpeed\":").append(f(top)).append(",\"minGap\":").append(f(minGap)).append(",\"hits\":").append(hits);
    sb.append(",\"missed\":").append(missed.size()).append(",\"finalError\":").append(f(finalErr)).append(",\"overshoot\":").append(f(overshoot));
    sb.append(",\"startDelay\":").append(f(startDelay)).append(",\"loops\":").append(loops).append(",\"stalledTicks\":").append(stalled).append(",\"taps\":").append(taps);
    sb.append(",\"maxDev\":").append(f(dev)).append(",\"meanDev\":").append(f(devN > 0 ? devSum / devN : 0));
    sb.append(",\"closest\":[");
    for (int i = 0; i < closest.size(); i++) sb.append(i > 0 ? "," : "").append(f(closest.get(i)));
    sb.append("],\"statuses\":\"").append(String.join(">", statuses).replace("\"", "'")).append('"');
    sb.append(",\"final\":\"").append(status().replace("\"", "'")).append('"');
    var fits = curves.snapshot();
    sb.append(",\"fits\":").append(curves.total()).append(",\"fallbacks\":").append(BezierRoute.fallbacks.get());
    String lastCurve = fits.isEmpty() ? "[]" : curveJson(fits.get(fits.size() - 1));
    appendLive("{\"k\":\"path\",\"id\":\"" + wave + ":" + id + "\",\"d\":" + path(driven, 20) + ",\"c\":" + lastCurve + "}");
    sb.append(",\"curves\":[");
    for (int c = 0; c < fits.size(); c++) {
      if (c > 0) sb.append(',');
      sb.append(curveJson(fits.get(c)));
    }
    sb.append(']');
    sb.append(",\"planned\":").append(path(plannedPts, Math.max(1, plannedPts.size() / 60)));
    sb.append(",\"driven\":").append(path(driven, 10)).append('}');
    return sb.toString();
  }

  private static String curveJson(List<double[]> w) {
    var sb = new StringBuilder("[");
    for (int i = 0; i < w.size(); i++) {
      sb.append(i > 0 ? "," : "").append('[');
      for (int k = 0; k < 6; k++) sb.append(k > 0 ? "," : "").append(f(w.get(i)[k]));
      sb.append(']');
    }
    return sb.append(']').toString();
  }

  /** Each finished trip's path, so the path page can show paths as they are made (one line each, appended). */
  private static void appendLive(String line) {
    try {
      Files.writeString(Path.of("training", "batch", "paths.jsonl"), line + "\n",
          java.nio.file.StandardOpenOption.CREATE, java.nio.file.StandardOpenOption.APPEND);
    } catch (java.io.IOException e) {
      // the page just misses one path
    }
  }

  private static boolean cross(double[] a, double[] b, double[] c, double[] d) {
    double d1 = o(c, d, a), d2 = o(c, d, b), d3 = o(a, b, c), d4 = o(a, b, d);
    return d1 * d2 < 0 && d3 * d4 < 0;
  }

  private static double o(double[] p, double[] q, double[] r) {
    return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
  }
}
