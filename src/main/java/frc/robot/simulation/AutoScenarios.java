package frc.robot.simulation;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.Constants;
import frc.robot.pathing.AvoidObstacles;
import java.util.ArrayList;
import java.util.List;

/**
 * Sim only: the situations that can upset the drive to an auto's start (a spot to put the robot
 * on, and how to judge what it did), so they can be run one after another and watched.
 */
public final class AutoScenarios {
  /** A place to put the robot, and why it is a hard one. */
  /** The routes planned for the scenario running now (a new one each time it replans). */
  /** Sim only: the latest drive-to-start route ends at a stop on the start. */
  public static boolean planStops;

  public static final List<List<double[]>> PLANS = new ArrayList<>();

  public record Spot(String name, double x, double y, double headingDeg) {}

  /** A place for the auto to start, and the way it leaves (so the drive to it can be tried on other autos). */
  public record Goal(String name, double x, double y, double travelDeg) {
    public Pose2d pose() {
      return new Pose2d(x, y, Rotation2d.fromDegrees(travelDeg));
    }
  }

  /** Sim/test only: the auto the scenarios use now instead of the chosen one (null = the chosen one). */
  public static String autoOverride;

  /** Autos named like this are made-up starts along the starting line; passes try them in turn. */
  /** True: after pass 1, each pass runs one of the made-up starts (autos named TEST_AUTO_PREFIX...). */
  public static final boolean ROTATE_AUTOS = true;

  public static final String TEST_AUTO_PREFIX = "Start Line";

  /** The goal the scenarios drive to now; null means the chosen auto's own start. Sim only. */
  public static Goal goal;

  /** Other autos' starts to calibrate against, in the order the passes take them (pass 1 is the real auto). */
  public static List<Goal> goals() {
    return java.util.Arrays.asList(
        null,
        new Goal("Blue bottom trench, going east", 4.43, 0.65, 0),
        new Goal("Red start, going west", 12.11, 0.63, 180),
        new Goal("Open field above the hub, going east", 8.3, 6.4, 0),
        new Goal("Beside the tower, going north", 2.2, 4.6, 90),
        new Goal("Red top trench, going west", 12.11, 7.42, 180),
        new Goal("Mid-field, going west", 8.3, 5.5, 180));
  }

  /** False: every pass drives to the chosen auto's own start. True: later passes try other starts (goals()). */
  public static final boolean ROTATE_GOALS = false;

  public static Goal goalForPass(int pass) {
    if (!ROTATE_GOALS) {
      return null;
    }
    var all = goals();
    if (pass <= all.size()) {
      return all.get(pass - 1);
    }
    return randomGoal(pass);
  }

  /** A made-up auto start for a later pass: in a trench lane (either end of the field, either direction) or the open field. */
  public static Goal randomGoal(int pass) {
    var random = new java.util.Random(5000L + pass);
    for (int tries = 0; tries < 200; tries++) {
      double x;
      double y;
      double heading;
      String where;
      int kind = random.nextInt(3);
      if (kind == 0) { // a blue lane
        x = 3.3 + random.nextDouble() * 2.2;
        y = random.nextBoolean() ? 7.44 : 0.65;
        heading = random.nextBoolean() ? 0 : 180;
        where = "Blue lane";
      } else if (kind == 1) { // a red lane
        x = 11.0 + random.nextDouble() * 2.2;
        y = random.nextBoolean() ? 7.42 : 0.63;
        heading = random.nextBoolean() ? 0 : 180;
        where = "Red lane";
      } else {
        x = 6.0 + random.nextDouble() * 4.5;
        y = 2.0 + random.nextDouble() * 4.5;
        heading = random.nextInt(8) * 45;
        where = "Open field";
      }
      if (kind == 2 && AvoidObstacles.gap(new Translation2d(x, y)) < 0.8) {
        continue;
      }
      return new Goal(String.format("%s %d (%.1f, %.1f) going %.0f", where, pass, x, y, heading),
          Math.round(x * 10) / 10.0, Math.round(y * 10) / 10.0, heading);
    }
    return goals().get(1);
  }

  /** Seconds each scenario gets to reach the start. */
  public static final double MAX_SECONDS = 12;
  /** A turn of more than this within 0.4 s, at speed, is a sharp swerve. */
  public static final double MAX_TURN_DEGREES = 110;
  /** Changing velocity faster than this is a sudden movement (m/s^2). */
  public static final double MAX_ACCEL = 15;
  /** Arriving farther than this off the start's line, or at more than this angle to it, is an overshoot. */
  public static final double MAX_OFF_LINE_METERS = 0.3;
  public static final double MAX_OFF_ANGLE_DEGREES = 30;
  /** How close to the start counts as arriving. */
  public static final double ARRIVE_METERS = 0.35;

  private AutoScenarios() {}

  /** Sim/test only: SCEN_AUTO=Start Line y2.20 runs every pass with that auto. */
  public static String forcedAuto() {
    String v = System.getenv("SCEN_AUTO");
    return v == null || v.isBlank() ? null : v;
  }

  /** Sim/test only: SCEN_ONLY=3 runs just the third fixed spot (to look at one closely). */
  public static int only() {
    try {
      return Integer.parseInt(System.getenv().getOrDefault("SCEN_ONLY", "0"));
    } catch (NumberFormatException e) {
      return 0;
    }
  }

  public static int randomCount() {
    return only() > 0 ? 0 : RANDOM_SPOTS;
  }

  /** True if the driver station says red; used for everything that depends on which side we are. */
  public static boolean redAlliance() {
    return edu.wpi.first.wpilibj.DriverStation.getAlliance()
        .orElse(edu.wpi.first.wpilibj.DriverStation.Alliance.Blue) == edu.wpi.first.wpilibj.DriverStation.Alliance.Red;
  }

  private static final double FIELD_X = 16.541;
  private static final double FIELD_Y = 8.052;

  /** The same spot seen from the other end of the field (half a turn), with Blue and Red swapped in its name. */
  static Spot flipped(Spot s) {
    String name = s.name().replace("Blue", "\u0000").replace("Red", "Blue").replace("blue", "\u0001").replace("red", "blue")
        .replace("\u0000", "Red").replace("\u0001", "red");
    return new Spot(name, FIELD_X - s.x(), FIELD_Y - s.y(), (s.headingDeg() + 180) % 360);
  }

  /**
   * The fixed spots, laid out from the point of view of our own alliance (the list is written
   * for blue): on red every spot is turned half a turn, so "our tower", "our trench lane" and
   * "the far corner" always mean the same thing, whichever alliance the driver station is on.
   */
  public static List<Spot> spots() {
    var all = new ArrayList<Spot>(allSpots());
    if (redAlliance()) {
      all.replaceAll(AutoScenarios::flipped);
    }
    return only() > 0 && only() <= all.size() ? List.of(all.get(only() - 1)) : all;
  }

  private static List<Spot> allSpots() {
    return List.of(
        new Spot("Far right, open field", 14.5, 2.0, 0),
        new Spot("Far right, top corner", 15.5, 7.5, 270),
        new Spot("Far right, bottom corner", 15.5, 0.6, 90),
        new Spot("Middle of the field", 8.3, 4.0, 180),
        new Spot("Middle, against top wall", 8.3, 7.4, 90),
        new Spot("Middle, against bottom wall", 8.3, 0.7, 0),
        new Spot("Beside the red hub", 11.9, 5.4, 45),
        new Spot("Beside the blue hub", 4.6, 5.3, 135),
        new Spot("Under the blue hub", 4.6, 2.9, 315),
        new Spot("In the red trench lane", 11.9, 7.4, 180),
        new Spot("In the blue trench lane, east of start", 6.5, 7.4, 0),
        new Spot("In the blue trench lane, west of start", 3.4, 7.4, 90),
        new Spot("Past the start, wrong end of the lane", 5.4, 7.4, 180),
        new Spot("Blue tower, between upright and wall", 0.73, 4.0, 0),
        new Spot("Blue tower, upright's top end", 0.8, 4.7, 90),
        new Spot("Blue tower, upright's bottom end", 0.8, 3.4, 270),
        new Spot("Blue tower, in front of it", 1.6, 4.0, 180),
        new Spot("Red tower, between upright and wall", 15.9, 4.3, 180),
        new Spot("Blue corner behind the start", 0.6, 7.5, 0),
        new Spot("Bottom left corner", 0.6, 0.6, 225),
        new Spot("Just under the start", 4.4, 6.0, 90),
        new Spot("On the start, facing away", 4.43, 7.44, 90),
        new Spot("A little off the start", 4.9, 7.2, 0),
        new Spot("Far, facing the wall", 12.5, 1.5, 270));
  }

  /** How many extra spots each pass makes up (new ones every pass), on top of the fixed ones. */
  public static final int RANDOM_SPOTS = 30;

  /** A made-up spot, the same for the same pass number: somewhere free, at any heading. */
  public static List<Spot> randomSpots(int pass) {
    var random = new java.util.Random(1000L + pass);
    var out = new ArrayList<Spot>();
    int guard = 0;
    while (out.size() < randomCount() && guard++ < 1000) {
      double x = 0.6 + random.nextDouble() * (16.541 - 1.2);
      double y = 0.6 + random.nextDouble() * (8.052 - 1.2);
      if (AvoidObstacles.gap(new Translation2d(x, y)) < 0.25) {
        continue;
      }
      double heading = Math.round(random.nextDouble() * 360 / 15) * 15 % 360;
      out.add(new Spot(String.format("Random %d.%d (%.1f, %.1f)", pass, out.size() + 1, x, y),
          Math.round(x * 10) / 10.0, Math.round(y * 10) / 10.0, heading));
    }
    return out;
  }

  public static Pose2d pose(Spot s) {
    return new Pose2d(s.x, s.y, Rotation2d.fromDegrees(s.headingDeg));
  }

  /** What one scenario's run looked like. */
  public static final class Run {
    public Translation2d goal = Translation2d.kZero;
    public Translation2d travel = new Translation2d(1, 0);
    public double seconds;
    public double startGap;
    public double minGap = 99;
    public boolean arrived;
    public double passSpeed;
    public double passAlong;
    public boolean startedOnIt;
    public double stillSeconds;
    /** Times it slowed to under 40% of its speed a second before, away from the start (hesitating). */
    public int dips;
    private boolean inDip;
    private final double[] speedHistory = new double[50];
    private int speedAt;
    /** Sharpest change of direction within 0.4 s while moving, degrees. */
    public double maxTurnDegrees;
    /** Biggest change of velocity per second while moving, m/s^2. */
    public double maxAccel;
    /** {seconds, x, y, vx, vy, heading radians, speed the path follower asked for, how far avoidance changed it} every other cycle, for the report page. */
    public final List<double[]> trace = new ArrayList<>();
    public double headingDeg;
    public Translation2d accelAt = Translation2d.kZero;
    public Translation2d turnAt = Translation2d.kZero;
    public double accelTime;
    public double turnTime;
    private Translation2d lastVel = Translation2d.kZero;
    private final Translation2d[] history = new Translation2d[20];
    private int historyAt;

    public double maxStillSeconds;
    /** How far off the start's line, and how far off its direction, the robot was on arriving. */
    public double arriveLateral;
    /** From where the robot began to the start, and whether it came to a stop there on purpose (a short drive). */
    public double driveMeters;
    public Translation2d from = Translation2d.kZero;
    public double arriveAngleDeg;
    public boolean shortStop;
    public String goalName = "the auto's start";

    public void reset(Translation2d goal, Translation2d travel, double startGap) {
      this.goal = goal;
      this.travel = travel;
      this.driveMeters = 99;
      this.startGap = startGap;
      seconds = 0;
      minGap = 99;
      arrived = false;
      startedOnIt = false;
      passSpeed = 0;
      passAlong = 0;
      arriveLateral = 0;
      arriveAngleDeg = 0;
      shortStop = false;
      stillSeconds = 0;
      maxStillSeconds = 0;
      maxTurnDegrees = 0;
      maxAccel = 0;
      accelAt = Translation2d.kZero;
      turnAt = Translation2d.kZero;
      lastVel = Translation2d.kZero;
      trace.clear();
      PLANS.clear();
      planStops = false;
      dips = 0;
      inDip = false;
      java.util.Arrays.fill(speedHistory, 0);
      java.util.Arrays.fill(history, null);
      historyAt = 0;
    }

    /** Call every cycle with the robot's position and field velocity. */
    public void sample(double dt, Translation2d pos, Translation2d vel) {
      sample(dt, pos, vel, 0);
    }

    public void sample(double dt, Translation2d pos, Translation2d vel, double headingRadians) {
      sample(dt, pos, vel, headingRadians, 0, 0);
    }

    public void sample(double dt, Translation2d pos, Translation2d vel, double headingRadians,
        double commanded, double avoidChange) {
      if (arrived) {
        return;
      }
      seconds += dt;
      double speed = vel.getNorm();
      if (((int) Math.round(seconds / dt)) % 2 == 0) {
        trace.add(new double[] {Math.round(seconds * 100) / 100.0, Math.round(pos.getX() * 100) / 100.0,
            Math.round(pos.getY() * 100) / 100.0, Math.round(vel.getX() * 100) / 100.0,
            Math.round(vel.getY() * 100) / 100.0,
            Math.round(headingRadians * 100) / 100.0, Math.round(commanded * 10) / 10.0,
            Math.round(avoidChange * 100) / 100.0});
      }
      if (seconds > 0.8) {
        minGap = Math.min(minGap, AvoidObstacles.gap(pos));
        if (speed < 0.15) {
          stillSeconds += dt;
        } else {
          stillSeconds = 0;
        }
        maxStillSeconds = Math.max(maxStillSeconds, stillSeconds);
      }
      double along = vel.getX() * travel.getX() + vel.getY() * travel.getY();
      // Passing the start the wrong way doesn't count: the auto can't go on from there.
      if (seconds > 0.5 && speed > 1.0 && lastVel.getNorm() > 1.0) {
        // Only the sideways part counts: speeding up or braking along a straight line is fine.
        var change = vel.minus(lastVel);
        var dir = lastVel.div(lastVel.getNorm());
        double a = Math.abs(change.getX() * -dir.getY() + change.getY() * dir.getX()) / dt;
        if (a > maxAccel) {
          maxAccel = a;
          accelAt = pos;
          accelTime = seconds;
        }
      }
      Translation2d old = history[historyAt];
      if (old != null && old.getNorm() > 1.2 && speed > 1.2) {
        double turn = Math.abs(vel.getAngle().minus(old.getAngle()).getDegrees());
        if (turn > maxTurnDegrees) {
          maxTurnDegrees = turn;
          turnAt = pos;
          turnTime = seconds;
        }
      }
      history[historyAt] = vel;
      historyAt = (historyAt + 1) % history.length;
      double peak = 0;
      for (double h : speedHistory) {
        peak = Math.max(peak, h);
      }
      speedHistory[speedAt] = speed;
      speedAt = (speedAt + 1) % speedHistory.length;
      if (seconds > 1.5 && pos.getDistance(goal) > 3.0 && peak > 2.5) {
        if (!inDip && speed < 0.4 * peak) {
          dips++;
          inDip = true;
        } else if (inDip && speed > 0.7 * peak) {
          inDip = false;
        }
      }
      lastVel = vel;
      if (pos.getDistance(goal) < ARRIVE_METERS && along > -0.3) {
        arrived = true;
        passSpeed = speed;
        passAlong = along;
        startedOnIt = seconds < 1.0;
        // (a route planned to stop on the start is still braking at the 0.35 m mark)
        shortStop = speed < 1.0 || (planStops && speed < 2.6); // stopped on the start on purpose (a short drive, or straight in from behind)
        Translation2d rel = pos.minus(goal);
        arriveLateral = Math.abs(-rel.getX() * travel.getY() + rel.getY() * travel.getX());
        arriveAngleDeg = speed > 0.3 ? Math.abs(vel.getAngle().minus(travel.getAngle()).getDegrees()) : 0;
      }
    }

    public String verdict() {
      if (!arrived) {
        return "NO ARRIVAL";
      }
      if (startedOnIt) {
        return "OK"; // it was already there
      }
      if (shortStop) {
        return minGap < Math.min(-0.05, startGap - 0.02) ? "TOUCHED" : "OK"; // a short drive that stops on the start
      }
      if (passAlong <= 0) {
        return "WRONG WAY";
      }
      if (arriveLateral > MAX_OFF_LINE_METERS || arriveAngleDeg > MAX_OFF_ANGLE_DEGREES) {
        return "OVERSHOT"; // crossed the start off its line or at an angle, so the auto must swerve back
      }
      if (minGap < Math.min(-0.05, startGap - 0.02)) {
        return "TOUCHED";
      }
      if (maxStillSeconds > 0.6) {
        return "STALLED";
      }
      if (dips > 0) {
        return "STUTTER";
      }
      if (maxTurnDegrees > MAX_TURN_DEGREES || maxAccel > MAX_ACCEL) {
        return "SHARP";
      }
      if (passSpeed < 1.5) {
        return "SLOW";
      }
      return "OK";
    }

    public String summary(Spot s) {
      return String.format(
          "%s -> %s: %s (%.1f m/s, %.1fs, closest %.2f m, turn %.0f deg at (%.1f,%.1f) t=%.1f, accel %.0f at (%.1f,%.1f) t=%.1f, off line %.2f m, off angle %.0f deg)",
          s.name, goalName, verdict(), passSpeed, seconds, minGap, maxTurnDegrees, turnAt.getX(), turnAt.getY(), turnTime,
          maxAccel, accelAt.getX(), accelAt.getY(), accelTime, arriveLateral, arriveAngleDeg);
    }
  }

  public static String all(List<String> lines) {
    return String.join("\n", new ArrayList<>(lines));
  }

  /** One scenario for the report page. */
  public static java.util.Map<String, Object> entry(Spot s, Run r, boolean finished) {
    var m = new java.util.LinkedHashMap<String, Object>();
    m.put("name", s.name);
    m.put("x", s.x);
    m.put("y", s.y);
    m.put("headingDeg", s.headingDeg);
    m.put("finished", finished);
    m.put("verdict", finished ? r.verdict() : "RUNNING");
    m.put("passSpeed", Math.round(r.passSpeed * 10) / 10.0);
    m.put("seconds", Math.round(r.seconds * 10) / 10.0);
    m.put("closest", r.minGap > 50 ? null : Math.round(r.minGap * 100) / 100.0);
    m.put("turnDeg", Math.round(r.maxTurnDegrees));
    m.put("turnAt", new double[] {r.turnAt.getX(), r.turnAt.getY()});
    m.put("accel", Math.round(r.maxAccel));
    m.put("accelAt", new double[] {r.accelAt.getX(), r.accelAt.getY()});
    m.put("goal", new double[] {r.goal.getX(), r.goal.getY()});
    m.put("trace", new ArrayList<>(r.trace));
    m.put("plans", new ArrayList<>(PLANS));
    m.put("goalName", r.goalName);
    m.put("offLine", Math.round(r.arriveLateral * 100) / 100.0);
    m.put("offAngle", Math.round(r.arriveAngleDeg));
    m.put("dips", r.dips);
    m.put("replans", Math.max(0, PLANS.size() - 1));
    return m;
  }

  /** Writes the page's data (the field, the scenarios so far, the one running). */
  public static void writeReport(java.nio.file.Path file, String status, List<java.util.Map<String, Object>> done,
      java.util.Map<String, Object> current, int total) {
    try {
      var root = new java.util.LinkedHashMap<String, Object>();
      root.put("status", status);
      root.put("alliance", redAlliance() ? "red" : "blue");
      root.put("total", total);
      root.put("fieldX", 16.541);
      root.put("fieldY", 8.052);
      root.put("robotRadius", Constants.Avoid.ROBOT_RADIUS_METERS);
      root.put("limits", java.util.Map.of("turnDeg", MAX_TURN_DEGREES, "accel", MAX_ACCEL));
      var boxes = new ArrayList<double[]>();
      for (var b : AvoidObstacles.BOXES) {
        boxes.add(new double[] {b.cx(), b.cy(), b.hx(), b.hy()});
      }
      root.put("boxes", boxes);
      root.put("done", done);
      root.put("current", current);
      java.nio.file.Files.createDirectories(file.getParent());
      var tmp = file.resolveSibling(file.getFileName() + ".tmp");
      new com.fasterxml.jackson.databind.ObjectMapper().writeValue(tmp.toFile(), root);
      java.nio.file.Files.move(tmp, file, java.nio.file.StandardCopyOption.REPLACE_EXISTING,
          java.nio.file.StandardCopyOption.ATOMIC_MOVE);
    } catch (java.io.IOException | RuntimeException e) {
      // the report is a convenience; never let it upset the robot code
    }
  }

  /** Whether to run another pass: the Elastic toggle, or the report page's button. */
  public static boolean keepRunning(java.nio.file.Path controlFile, boolean toggle) {
    if (toggle) {
      return true;
    }
    try {
      var node = new com.fasterxml.jackson.databind.ObjectMapper().readTree(controlFile.toFile());
      return node.path("keepRunning").asBoolean(false);
    } catch (java.io.IOException | RuntimeException e) {
      return false;
    }
  }

  /**
   * Saves a finished pass where it can be read: results/latest.txt (a table with where the
   * sharp moves were), results/pass-NNN.txt, and a line per scenario in results/history.csv.
   */
  public static void saveResults(java.nio.file.Path dir, int pass, List<java.util.Map<String, Object>> done) {
    try {
      java.nio.file.Files.createDirectories(dir);
      var text = new StringBuilder();
      long bad = done.stream().filter(e -> !"OK".equals(e.get("verdict"))).count();
      text.append(String.format("Pass %d: %d ok, %d not ok of %d%n", pass, done.size() - bad, bad, done.size()));
      text.append(String.format("Limits: turn %.0f deg within 0.4 s, accel %.0f m/s^2. Gap = metres from the robot's%n",
          MAX_TURN_DEGREES, MAX_ACCEL));
      text.append("0.46 m collision circle to the nearest obstacle (negative = touched).\n\n");
      for (var e : done) {
        var turnAt = (double[]) e.get("turnAt");
        var accelAt = (double[]) e.get("accelAt");
        var start = String.format("(%.1f,%.1f) facing %s", e.get("x"), e.get("y"), e.get("headingDeg"));
        text.append(String.format("%-90s %-10s pass %.1f m/s in %.1fs, closest %s m, turn %s deg at (%.1f,%.1f), accel %s at (%.1f,%.1f)  [start %s]%n",
            e.get("name") + " -> " + e.get("goalName"), e.get("verdict"), e.get("passSpeed"), e.get("seconds"), e.get("closest"),
            e.get("turnDeg"), turnAt[0], turnAt[1], e.get("accel"), accelAt[0], accelAt[1], start));
      }
      java.nio.file.Files.writeString(dir.resolve("latest.txt"), text.toString());
      java.nio.file.Files.writeString(dir.resolve(String.format("pass-%03d.txt", pass)), text.toString());
      var csv = dir.resolve("history.csv");
      boolean fresh = !java.nio.file.Files.exists(csv);
      var rows = new StringBuilder();
      if (fresh) {
        rows.append("time,pass,scenario,verdict,pass_speed_mps,seconds,closest_m,turn_deg,turn_x,turn_y,accel_mps2,accel_x,accel_y\n");
      }
      for (var e : done) {
        var turnAt = (double[]) e.get("turnAt");
        var accelAt = (double[]) e.get("accelAt");
        rows.append(String.format("%s,%d,\"%s\",%s,%s,%s,%s,%s,%.2f,%.2f,%s,%.2f,%.2f%n", java.time.LocalDateTime.now().withNano(0), pass,
            e.get("name") + " -> " + e.get("goalName"), e.get("verdict"), e.get("passSpeed"), e.get("seconds"), e.get("closest"),
            e.get("turnDeg"), turnAt[0], turnAt[1], e.get("accel"), accelAt[0], accelAt[1]));
      }
      java.nio.file.Files.writeString(csv, rows.toString(), java.nio.file.StandardOpenOption.CREATE,
          java.nio.file.StandardOpenOption.APPEND);
    } catch (java.io.IOException | RuntimeException e) {
      // a convenience; never upset the robot code
    }
  }
}
