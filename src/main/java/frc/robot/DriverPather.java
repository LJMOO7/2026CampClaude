package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;
import java.util.LinkedHashMap;
import java.util.Map;

/**
 * Drive to a point the driver picked on the field map (pather.html, or Pather/Request on any
 * NetworkTables client).
 *
 * <ul>
 *   <li>Picking a point never moves the robot. It works in every mode (disabled, auto, teleop)
 *       and the point stays until another is picked or it is cleared.
 *   <li>The robot drives to the point only while the driver holds RB in teleop, and only after
 *       a fresh press: RB held through an enable, a mode change or a finished trip does
 *       nothing until it is let go and pressed again.
 *   <li>While RB is held this trip owns the drivebase and the sticks are ignored. Letting go of
 *       RB (or a disable) stops it at once and the sticks drive again.
 * </ul>
 */
final class DriverPather {
  private static final String PREFIX = "Pather/";
  private static final double[] EMPTY = {};
  private final SwerveSubsystem drive;
  private final XboxController pad;
  private final Runnable releaseHeading;
  private final DoubleArraySubscriber requests = NetworkTableInstance.getDefault()
      .getDoubleArrayTopic("/SmartDashboard/Pather/Request")
      .subscribe(EMPTY, PubSubOption.keepDuplicates(true), PubSubOption.pollStorage(1));
  /** The field the web page has picked, so the sim's obstacles match what it shows. */
  private final edu.wpi.first.networktables.StringSubscriber fieldChoice = NetworkTableInstance.getDefault()
      .getStringTopic("/SmartDashboard/Pather/Field Choice").subscribe("");
  /** Wrong-path corrections the web page sends (one JSON object each), appended to a file. */
  private final edu.wpi.first.networktables.StringSubscriber reports = NetworkTableInstance.getDefault()
      .getStringTopic("/SmartDashboard/Pather/Report")
      .subscribe("", PubSubOption.keepDuplicates(true), PubSubOption.pollStorage(20));
  /** The page's P key: while true the simulator's clock is paused, which freezes everything in it. */
  private final edu.wpi.first.networktables.BooleanSubscriber freeze = NetworkTableInstance.getDefault()
      .getBooleanTopic("/SmartDashboard/Pather/Freeze").subscribe(false);
  private static final java.util.concurrent.atomic.AtomicBoolean PAGE_KEYS = new java.util.concurrent.atomic.AtomicBoolean();
  private static final java.util.concurrent.atomic.AtomicBoolean FREEZE_WATCHER = new java.util.concurrent.atomic.AtomicBoolean();
  /** Sim only: the keys held on the web page (letters of the keyboard joystick), sent about every 100 ms. */
  private final edu.wpi.first.networktables.StringSubscriber pageKeys = NetworkTableInstance.getDefault()
      .getStringTopic("/SmartDashboard/Pather/Keys").subscribe("", PubSubOption.keepDuplicates(true), PubSubOption.pollStorage(8));
  /** Sim only: the web page's Run simulator asks for a route {id, startX, startY, goalX, goalY} and gets {id, x, y, heading, ...}. */
  private final DoubleArraySubscriber simRequests = NetworkTableInstance.getDefault()
      .getDoubleArrayTopic("/SmartDashboard/Pather/Sim Request")
      .subscribe(EMPTY, PubSubOption.keepDuplicates(true), PubSubOption.pollStorage(4));
  /** Sim only: Run simulator drives the real robot through a made-up trip {id, startX, startY, x1, y1, x2, y2, ...}. */
  private final DoubleArraySubscriber simDrives = NetworkTableInstance.getDefault()
      .getDoubleArrayTopic("/SmartDashboard/Pather/Sim Drive")
      .subscribe(EMPTY, PubSubOption.keepDuplicates(true), PubSubOption.pollStorage(4));
  /** Sim only: Run simulator drives a path you shaped with the bezier handles {id, then per waypoint: x, y, inX, inY, outX, outY}. */
  private final DoubleArraySubscriber simCurves = NetworkTableInstance.getDefault()
      .getDoubleArrayTopic("/SmartDashboard/Pather/Sim Curve")
      .subscribe(EMPTY, PubSubOption.keepDuplicates(true), PubSubOption.pollStorage(4));
  /** Sim only: the page's Run simulator starts and stops the training waves ("start" or "stop"). */
  private final edu.wpi.first.networktables.StringSubscriber batchCommands = NetworkTableInstance.getDefault()
      .getStringTopic("/SmartDashboard/Pather/Batch Cmd").subscribe("", PubSubOption.keepDuplicates(true), PubSubOption.pollStorage(4));
  private Process batch;
  private long batchPublished;
  private int simStartIn;
  private int reportsSaved;
  private static final java.nio.file.Path REPORT_FILE = java.nio.file.Path.of("training", "pather-corrections.jsonl");
  /** Named spots for the Elastic dropdown (field metres, same for both alliances). */
  static final Map<String, Translation2d> SPOTS = new LinkedHashMap<>();
  static {
    SPOTS.put("Field center", new Translation2d(8.27, 4.03));
    SPOTS.put("Blue zone", new Translation2d(2.0, 4.03));
    SPOTS.put("Red zone", new Translation2d(14.5, 4.03));
    if (FieldGame.crescendo()) {
      SPOTS.put("Blue stage, center side", new Translation2d(6.7, 4.1));
      SPOTS.put("Red stage, center side", new Translation2d(9.8, 4.1));
    } else {
      SPOTS.put("Blue hub, center side", new Translation2d(6.4, 4.03));
      SPOTS.put("Red hub, center side", new Translation2d(10.15, 4.03));
    }
    // Numbered from the low-Y (right-hand wall side in the blue-left view) end of the field.
    // Rebuilt only: Crescendo has no trenches or bumps.
    for (var side : FieldGame.crescendo() ? new String[0][] : new String[][] {{"Blue", "4.6255"}, {"Red", "11.915"}}) {
      double x = Double.parseDouble(side[1]);
      SPOTS.put(side[0] + " Trench 1", new Translation2d(x, 0.8));
      SPOTS.put(side[0] + " Bump 1", new Translation2d(x, 2.5));
      SPOTS.put(side[0] + " Bump 2", new Translation2d(x, 5.55));
      SPOTS.put(side[0] + " Trench 2", new Translation2d(x, 7.3));
    }
  }
  private static final Translation2d NO_SPOT = new Translation2d(-1, -1);
  /**
   * Right after the robot code starts, Elastic hands back whatever it remembers from last time (the spot
   * list's last pick, the X/Y boxes' button), which would start a trip nobody asked for. Those are
   * ignored for this many seconds; the map page is not affected. Tests set it to 0.
   */
  static double startupQuietSeconds = 10;
  private final double startedAt = edu.wpi.first.wpilibj.Timer.getFPGATimestamp();
  private final SendableChooser<Translation2d> spotChooser = new SendableChooser<>();
  private Translation2d lastSpot = NO_SPOT;
  private Command trip;
  private Translation2d target;
  /** Points picked while RB was held, driven to one after another once the target is reached. */
  private final java.util.ArrayList<Translation2d> later = new java.util.ArrayList<>();
  private RouteDrive active;
  private int drawnQueue;
  private boolean rbReleased;
  /** A tap of RB starts the trip and it keeps going without RB held; a second tap skips the point being driven to. */
  private boolean latched;
  private static final java.util.concurrent.Executor PREVIEWER =
      java.util.concurrent.Executors.newSingleThreadExecutor(r -> {
        Thread thread = new Thread(r, "Pather preview");
        thread.setDaemon(true);
        return thread;
      });
  private record Preview(long serial, java.util.List<Pose2d> solid, java.util.List<Pose2d> next, boolean smooth) {}
  private long previewSerial;
  private volatile Preview previewReady;
  /** RB is down but nothing is driving (a point was picked after it went down): more picks queue up. */
  private boolean collecting;

  DriverPather(SwerveSubsystem drive, XboxController pad, Runnable releaseHeading) {
    this.drive = drive;
    this.pad = pad;
    this.releaseHeading = releaseHeading;
    drive.onPoseReset(pose -> cancelTrip());
    spotChooser.setDefaultOption("Pick a spot", NO_SPOT);
    SPOTS.forEach(spotChooser::addOption);
    SmartDashboard.putData(PREFIX + "Spot", spotChooser);
    SmartDashboard.putString(PREFIX + "Field", FieldGame.name());
    SmartDashboard.putNumberArray(PREFIX + "Hitboxes Crescendo", hitboxes(AvoidObstacles.boxes("Crescendo")));
    SmartDashboard.putNumberArray(PREFIX + "Hitboxes Reefscape", hitboxes(AvoidObstacles.reefscape(), AvoidObstacles.REEFS));
    SmartDashboard.putNumberArray(PREFIX + "Hitboxes Reefscape Soft",
        hitboxes(java.util.List.of(AvoidObstacles.BLUE_BARGE, AvoidObstacles.RED_BARGE)));
    SmartDashboard.putNumberArray(PREFIX + "Hitboxes Rebuilt", hitboxes(AvoidObstacles.boxes("Rebuilt")));
    SmartDashboard.putNumberArray(PREFIX + "Zones Rebuilt", squareZones());
    SmartDashboard.putNumber(PREFIX + "X", 8.27);
    SmartDashboard.putNumber(PREFIX + "Y", 4.03);
    SmartDashboard.putNumber(PREFIX + "Reports Saved", 0);
    SmartDashboard.putBoolean(PREFIX + "Set X Y", false);
    SmartDashboard.putBoolean(PREFIX + "Clear", false);
    SmartDashboard.putBoolean(PREFIX + "Active", false);
    clear();
    startFreezeWatcher();
    startPageKeys();
  }

  /**
   * Sim only. The robot loop stops when the clock is paused, so a separate thread watches the page's freeze
   * switch. The page clears it when it closes or disconnects (the topic goes away), which resumes the clock.
   */
  private void startFreezeWatcher() {
    if (!RobotBase.isSimulation() || !FREEZE_WATCHER.compareAndSet(false, true)) return;
    var watcher = new Thread(() -> {
      boolean paused = false;
      try {
        while (true) {
          boolean want = freeze.get();
          if (want != paused) {
            paused = want;
            if (want) edu.wpi.first.wpilibj.simulation.SimHooks.pauseTiming();
            else edu.wpi.first.wpilibj.simulation.SimHooks.resumeTiming();
            SmartDashboard.putBoolean(PREFIX + "Frozen", want);
          }
          Thread.sleep(20);
        }
      } catch (InterruptedException e) {
        if (paused) edu.wpi.first.wpilibj.simulation.SimHooks.resumeTiming();
      }
    }, "Pather freeze");
    watcher.setDaemon(true);
    watcher.start();
  }

  /** The yellow squaring zones for the page: {x1, y1, x2, y2, radius} each (radius 0: a plain rectangle). */
  static double[] squareZones() {
    java.util.List<Double> out = new java.util.ArrayList<>();
    double m = Constants.AutoStart.TRENCH_ZONE_MARGIN_METERS;
    for (double[] b : Constants.AutoStart.BUMPS) {
      if (b[1] < Constants.AutoStart.FIELD_MID_Y) { // each bump has a trench lane beside the wall, below and above
        out.addAll(java.util.List.of(b[0] - m, 0.0, b[2] + m, Constants.AutoStart.TRENCH_LANE_MAX_Y, 0.0));
      } else {
        out.addAll(java.util.List.of(b[0] - m, Constants.AutoStart.TRENCH_LANE_MIN_Y_HIGH, b[2] + m, Constants.AutoStart.FIELD_MAX_Y, 0.0));
      }
    }
    for (double[] u : Constants.AutoStart.TOWER_UPRIGHTS) {
      double[] z = AutoStart.towerZone(u);
      out.addAll(java.util.List.of(z[0], z[1], z[2], z[3], 0.0));
    }
    return out.stream().mapToDouble(Double::doubleValue).toArray();
  }

  private void status(String text) {
    SmartDashboard.putString(PREFIX + "Status", text);
  }

  /** Every obstacle the planner avoids, for the web page to draw: {centre x, centre y, half x, half y, degrees}. */
  private static double[] hitboxes(java.util.List<AvoidObstacles.Box> boxes) {
    return hitboxes(boxes, new double[0][]);
  }

  /** The same, plus regular hexagons {x, y, corner radius} (a sixth number says 6 sides, else 4). */
  private static double[] hitboxes(java.util.List<AvoidObstacles.Box> boxes, double[][] hexagons) {
    double[] out = new double[(boxes.size() + hexagons.length) * 6];
    for (int i = 0; i < boxes.size(); i++) {
      var b = boxes.get(i);
      System.arraycopy(new double[] {b.cx(), b.cy(), b.hx(), b.hy(), b.degrees(), 4}, 0, out, i * 6, 6);
    }
    for (int i = 0; i < hexagons.length; i++) {
      System.arraycopy(new double[] {hexagons[i][0], hexagons[i][1], AvoidObstacles.REEF_RADIUS,
          AvoidObstacles.REEF_RADIUS, 90, 6}, 0, out, (boxes.size() + i) * 6, 6);
    }
    return out;
  }

  private void cancelTrip() {
    latched = false;
    if (trip != null && trip.isScheduled()) trip.cancel();
  }

  private void clear() {
    target = null;
    later.clear();
    SmartDashboard.putNumberArray(PREFIX + "Target", EMPTY);
    drive.getSwerveDrive().field.getObject("Pather Target").setPoses();
    drive.getSwerveDrive().field.getObject("Pather Route").setPoses();
    drive.getSwerveDrive().field.getObject("Pather Next").setPoses();
    previewSerial++;
    showQueue();
    status("Pick a point on the field map");
  }

  /** Draw a ring as a trajectory so it is visible with the existing Elastic field settings. */
  /** A point too close to an obstacle moves to the nearest spot the robot fits. */
  private Translation2d snap(Translation2d picked) {
    Translation2d point = AutoStart.nearestReachable(picked, drive.getPose().getRotation());
    return point == null ? picked : point;
  }

  /** The robot's bumper square at its current heading, so it shows how much room the robot takes. */
  private Pose2d[] ring(Translation2d point) {
    double h = Constants.ROBOT_WIDTH_WITH_BUMPERS / 2;
    Rotation2d facing = drive.getPose().getRotation();
    double[][] corners = {{h, h}, {-h, h}, {-h, -h}, {h, -h}, {h, h}};
    Pose2d[] ring = new Pose2d[corners.length];
    for (int i = 0; i < ring.length; i++) {
      ring[i] = new Pose2d(point.plus(new Translation2d(corners[i][0], corners[i][1]).rotateBy(facing)), facing);
    }
    return ring;
  }

  /** The points still to come, for the web page and Elastic's field. */
  private void showQueue() {
    double[] flat = new double[later.size() * 2];
    for (int i = 0; i < later.size(); i++) {
      flat[2 * i] = later.get(i).getX();
      flat[2 * i + 1] = later.get(i).getY();
    }
    SmartDashboard.putNumberArray(PREFIX + "Queue", flat);
    var field = drive.getSwerveDrive().field;
    for (int i = 0; i < Math.max(drawnQueue, later.size()); i++) {
      field.getObject("Pather Queue " + (i + 1)).setPoses(i < later.size() ? ring(later.get(i)) : new Pose2d[0]);
    }
    drawnQueue = later.size();
  }

  /** Marks a point as the one being driven to. */
  private void show(Translation2d point) {
    target = point;
    SmartDashboard.putNumberArray(PREFIX + "Target", new double[] {point.getX(), point.getY()});
    drive.getSwerveDrive().field.getObject("Pather Target").setPoses(ring(point));
    showQueue();
  }

  /** The trip went through its target on the way to the next one. */
  private void passedPoint() {
    if (!later.isEmpty()) show(later.remove(0));
  }

  /**
   * Plans the route(s) for the picked points in the background and draws them before RB is pressed:
   * solid up to the first point, dotted after it.
   */
  private void preview() {
    final long serial = ++previewSerial;
    if (target == null) return;
    var points = new java.util.ArrayList<Translation2d>();
    points.add(target);
    points.addAll(later);
    final Pose2d from = drive.getPose();
    var limits = drive.startConstraints();
    PREVIEWER.execute(() -> {
      try {
        var grid = AutoRoute.fromDeploy();
        var c = new com.pathplanner.lib.path.PathConstraints(
            Math.min(limits.maxVelocityMPS(), Constants.AutoStart.POINT_MAX_SPEED),
            Constants.AutoStart.POINT_MAX_ACCEL, limits.maxAngularVelocityRadPerSec(),
            limits.maxAngularAccelerationRadPerSecSq());
        var path = AutoStart.routeThrough(grid, from, points, c);
        if (path != null) {
          var poses = path.getPathPoses();
          int mid = 0;
          for (int i = 0; points.size() > 1 && i < poses.size(); i++) {
            if (poses.get(i).getTranslation().getDistance(points.get(0))
                < poses.get(mid).getTranslation().getDistance(points.get(0))) mid = i;
          }
          if (points.size() == 1) mid = poses.size() - 1;
          previewReady = new Preview(serial, poses.subList(0, mid + 1), poses.subList(mid, poses.size()), true);
          return;
        }
        // No smooth way through: show each leg on its own (the robot stops at each point).
        var solid = new java.util.ArrayList<Pose2d>();
        var next = new java.util.ArrayList<Pose2d>();
        Translation2d at = from.getTranslation();
        for (int i = 0; i < points.size(); i++) {
          var leg = AutoStart.routeToPoint(grid, new Pose2d(at, from.getRotation()), points.get(i), c);
          if (leg == null) break;
          (i == 0 ? solid : next).addAll(leg.getPathPoses());
          at = points.get(i);
        }
        previewReady = new Preview(serial, solid, next, false);
      } catch (java.io.IOException | RuntimeException e) {
        previewReady = new Preview(serial, java.util.List.of(), java.util.List.of(), true);
      }
    });
  }

  /** Draws a finished preview on the robot thread, unless it is stale or a trip is drawing its own. */
  private void showPreview() {
    var ready = previewReady;
    if (ready == null || ready.serial() != previewSerial) return;
    previewReady = null;
    if (trip != null && trip.isScheduled()) return;
    var field = drive.getSwerveDrive().field;
    field.getObject("Pather Route").setPoses(ready.solid());
    field.getObject("Pather Next").setPoses(ready.next());
  }

  private void select(Translation2d picked) {
    Translation2d point = snap(picked);
    boolean moved = point.getDistance(picked) > 1e-6;
    show(point);
    status(!clearanceOK() ? "Too close to an obstacle"
        : moved ? "Point moved off an obstacle · tap RB in teleop to drive"
        : "Point set · tap RB in teleop to drive");
      preview();
  }

  private boolean clearanceOK() {
    return target != null && AutoStart.pointIsReachable(target, drive.getPose().getRotation());
  }

  private String startBlockReason() {
    if (drive.isXLocked()) return "Unlock drive";
    if (drive.isPoseOnly()) return "Exit pose-only mode";
    if (RobotBase.isReal() && drive.isGyroDisconnected()) return "Gyro disconnected";
    Command current = drive.getCurrentCommand();
    if (current != null && current != drive.getDefaultCommand()) {
      return "Drive is busy: " + current.getName();
    }
    return null;
  }

  private void start() {
    collecting = false;
    String reason = startBlockReason();
    if (reason != null) {
      status(reason);
      return;
    }
    if (!clearanceOK()) {
      // The heading may have changed since the pick, which changes how much room the bumpers need.
      select(target);
      if (!clearanceOK()) return;
    }
    releaseHeading.run();
    Pose2d goal = new Pose2d(target, drive.getPose().getRotation());
    var route = new java.util.ArrayList<Translation2d>();
    route.add(target);
    route.addAll(later);
    active = new RouteDrive(drive, goal, null, this::status).through(route, this::passedPoint);
    trip = active.command()
        .beforeStarting(() -> {
          SmartDashboard.putBoolean(PREFIX + "Active", true);
          status("Planning");
        })
        .finallyDo(() -> SmartDashboard.putBoolean(PREFIX + "Active", false))
        .withName("Drive to field point");
    CommandScheduler.getInstance().schedule(trip);
    latched = true;
  }

  /** Applies a pick: from the field map page, the Elastic spot list or the X/Y boxes. */
  private void applyPick(double[] xy) {
    boolean valid = xy.length == 2 && Double.isFinite(xy[0]) && Double.isFinite(xy[1])
        && xy[0] >= 0 && xy[0] <= Constants.Field.LENGTH && xy[1] >= 0 && xy[1] <= Constants.Field.WIDTH;
    if (valid && trip != null && trip.isScheduled()) {
      // Picked while driving (RB held): keep going and visit this point after the current one.
      Translation2d added = snap(new Translation2d(xy[0], xy[1]));
      later.add(added);
      if (active != null) active.append(added);
      showQueue();
      status("Point added · " + later.size() + " more after this one");
      return;
    }
    boolean rbDown = DriverStation.isTeleopEnabled() && pad.getRightBumperButton();
    if (valid && rbDown && collecting) {
      // RB is held but it isn't driving (the point came after the press): keep adding points. Let go
      // and press again to drive through them all.
      later.add(snap(new Translation2d(xy[0], xy[1])));
      showQueue();
      preview();
      status("Point added · " + (later.size() + 1) + " points · release and press RB to drive");
      return;
    }
    cancelTrip(); // otherwise a new point replaces the old ones; RB must be pressed again
    rbReleased = false;
    collecting = valid && rbDown;
    if (xy.length == 0) {
      clear();
    } else if (valid) {
      later.clear();
      select(new Translation2d(xy[0], xy[1]));
    } else {
      clear();
      status("Invalid point");
    }
  }

  /** Sim only: append each correction the page sends to training/pather-corrections.jsonl. */
  private void readReports() {
    if (!RobotBase.isSimulation()) return;
    for (var report : reports.readQueue()) {
      String json = report.value.strip();
      if (!json.startsWith("{") || json.length() > 200_000) continue;
      try {
        java.nio.file.Files.createDirectories(REPORT_FILE.getParent());
        java.nio.file.Files.writeString(REPORT_FILE, json.replace('\n', ' ') + "\n",
            java.nio.file.StandardOpenOption.CREATE, java.nio.file.StandardOpenOption.APPEND);
        SmartDashboard.putNumber(PREFIX + "Reports Saved", ++reportsSaved);
      } catch (java.io.IOException e) {
        status("Could not save the correction: " + e.getMessage());
      }
    }
  }

  /** Sim only: the page's field choice switches the robot's obstacles and the sim's field. */
  private void readFieldChoice() {
    String choice = fieldChoice.get();
    if (!RobotBase.isSimulation() || choice.isBlank() || choice.equals(FieldGame.name())) return;
    cancelTrip();
    FieldGame.set(choice);
    AvoidObstacles.refresh();
    SwerveSubsystem.applySimField();
    SmartDashboard.putString(PREFIX + "Field", FieldGame.name());
    // The page announces its field a moment after it connects: a point picked in that gap stays.
    if (target != null) {
      select(target);
    } else {
      clear();
    }
  }

  /** Newest pick from the field map page, then the Elastic spot list and X/Y boxes. */
  private void readRequests() {
    var updates = requests.readQueueValues();
    if (updates.length > 0) applyPick(updates[updates.length - 1]);
    boolean quiet = edu.wpi.first.wpilibj.Timer.getFPGATimestamp() - startedAt < startupQuietSeconds;
    Translation2d spot = spotChooser.getSelected();
    if (spot != null && !spot.equals(lastSpot)) {
      lastSpot = spot;
      if (!quiet && !spot.equals(NO_SPOT)) applyPick(new double[] {spot.getX(), spot.getY()});
    }
    if (SmartDashboard.getBoolean(PREFIX + "Set X Y", false)) {
      SmartDashboard.putBoolean(PREFIX + "Set X Y", false);
      if (!quiet) applyPick(new double[] {SmartDashboard.getNumber(PREFIX + "X", Double.NaN),
          SmartDashboard.getNumber(PREFIX + "Y", Double.NaN)});
    }
    if (SmartDashboard.getBoolean(PREFIX + "Clear", false)) {
      SmartDashboard.putBoolean(PREFIX + "Clear", false);
      applyPick(EMPTY);
    }
  }

  // The keys of the documentation's keyboard table (GLFW key numbers), as the Sim Controller Bridge maps them
  // onto an Xbox controller: axis -> {negative keys, positive keys}. Axes: 0 left X, 1 left Y (down is +),
  // 2 left trigger, 3 right trigger, 4 right X.
  private static final int[][][] KEY_AXES = {
    {{65}, {68}},         // A / D   left stick X
    {{87}, {83}},         // W / S   left stick Y
    {{}, {70}},           // F       left trigger
    {{}, {71}},           // G       right trigger
    {{81, 74}, {69, 76}}, // Q J / E L right stick X
  };
  private static final int[] KEY_AXIS_NUMBER = {0, 1, 2, 3, 4};
  /** Z X C V R T are A B X Y left bumper right bumper (buttons 1-6). */
  private static final int[] KEY_BUTTONS = {90, 88, 67, 86, 82, 84};
  private static final int KEY_ENTER = 257;
  /** Arrow keys: up, right, down, left. */
  private static final int[] KEY_ARROWS = {265, 262, 264, 263};

  /**
   * Sim only: while the web page has focus the simulator window gets no keyboard, so the page sends the keys
   * it sees (GLFW key numbers) and they act as the documentation's keyboard table says: W A S D drive, Q E or
   * J L turn, F and G the triggers, Z X C V the A B X Y buttons, R and T the bumpers, the arrow keys the
   * D-pad, and Return enables or disables. The keys always act as the driver (joystick 0).
   *
   * <p>The window rewrites its joysticks every frame, so a quick thread rewrites these over it, but only
   * while the page says it has focus (it sends a heartbeat every 100 ms, with or without keys).
   */
  private void startPageKeys() {
    if (!RobotBase.isSimulation() || !PAGE_KEYS.compareAndSet(false, true)) return;
    var thread = new Thread(() -> {
      long heardAt = 0;
      boolean enterWasDown = false;
      try {
        while (true) {
          Thread.sleep(2);
          long now = System.nanoTime();
          for (var update : pageKeys.readQueueValues()) {
            var keys = new java.util.HashSet<Integer>();
            for (String part : update.split("\\|")[0].split(",")) {
              try { if (!part.isBlank()) keys.add(Integer.parseInt(part.trim())); } catch (NumberFormatException e) { /* skip */ }
            }
            boolean enterDown = keys.contains(KEY_ENTER);
            if (enterDown && !enterWasDown) pageEnabled = !DriverStation.isEnabled(); // Return toggles enabled
            enterWasDown = enterDown;
            pageHeld = keys;
            heardAt = now;
          }
          boolean active = now - heardAt < 400_000_000L;
          if (!active && pageActive) { // the page lost focus: let go of everything, give the others the stick back
            pageHeld = java.util.Set.of();
            pageEnabled = null;
            enterWasDown = false;
          }
          pageActive = active;
        }
      } catch (InterruptedException e) {
        // the program is ending
      }
    }, "Pather page keys");
    thread.setDaemon(true);
    thread.start();
  }

  private static volatile java.util.Set<Integer> pageHeld = java.util.Set.of();
  private static volatile boolean pageActive;
  private static volatile Boolean pageEnabled;
  private static boolean padWasActive;

  /**
   * Sim only. Called by {@code Robot.loopFunc} just before the robot reads the Driver Station, on the robot's
   * own thread, so the Sim Controller Bridge and the simulator window (which rewrite the joysticks all the
   * time) can't overwrite the page's keys between this write and that read.
   */
  public static void applyPageKeys() {
    if (!RobotBase.isSimulation()) return;
    boolean active = pageActive;
    if (!active && !padWasActive) return;
    padWasActive = active;
    int slot = 0; // keyboard drives, as the documentation says when no controller is connected
    var held = pageHeld;
    Boolean enabled = pageEnabled;
    for (int tries = 0; tries < 4; tries++) { // retry if the bridge or window wrote over it
      // Look like a plugged-in Xbox controller every loop, even when something is already on the slot: the
      // simulator window's keyboard joystick says it has 4 buttons, and the Driver Station ignores buttons
      // past that count, so R and T (the bumpers, buttons 5 and 6) did nothing.
      if (active) {
        edu.wpi.first.wpilibj.simulation.DriverStationSim.setJoystickAxisCount(slot, 6);
        edu.wpi.first.wpilibj.simulation.DriverStationSim.setJoystickButtonCount(slot, 10);
        edu.wpi.first.wpilibj.simulation.DriverStationSim.setJoystickPOVCount(slot, 1);
      }
      write(slot, held);
      if (enabled != null) edu.wpi.first.wpilibj.simulation.DriverStationSim.setEnabled(enabled);
      if (stillThere(slot) && (enabled == null || DriverStation.isEnabled() == enabled)) break;
    }
    edu.wpi.first.wpilibj.simulation.DriverStationSim.notifyNewData();
  }

  /** Sim only: shows what the robot read from joystick 0 after the page's keys were applied. */
  public static void publishPad() {
    if (!RobotBase.isSimulation() || !pageActive) return;
    SmartDashboard.putString("Pather/Pad", String.format("slot0 ax[%.0f %.0f %.0f %.0f %.0f] btn%d pov%d en%b",
        DriverStation.getStickAxis(0, 0), DriverStation.getStickAxis(0, 1), DriverStation.getStickAxis(0, 2),
        DriverStation.getStickAxis(0, 3), DriverStation.getStickAxis(0, 4), DriverStation.getStickButtons(0),
        DriverStation.getStickPOV(0, 0), DriverStation.isEnabled()));
  }

  private static boolean anyHeld(java.util.Set<Integer> held, int[] keys) {
    for (int k : keys) if (held.contains(k)) return true;
    return false;
  }

  private static void write(int slot, java.util.Set<Integer> held) {
    float[] axes = new float[6];
    for (int i = 0; i < KEY_AXES.length; i++) {
      axes[KEY_AXIS_NUMBER[i]] = (anyHeld(held, KEY_AXES[i][1]) ? 1 : 0) - (anyHeld(held, KEY_AXES[i][0]) ? 1 : 0);
    }
    int buttons = 0;
    for (int i = 0; i < KEY_BUTTONS.length; i++) if (held.contains(KEY_BUTTONS[i])) buttons |= 1 << i;
    boolean up = held.contains(KEY_ARROWS[0]), right = held.contains(KEY_ARROWS[1]);
    boolean down = held.contains(KEY_ARROWS[2]), left = held.contains(KEY_ARROWS[3]);
    int x = (right ? 1 : 0) - (left ? 1 : 0), y = (up ? 1 : 0) - (down ? 1 : 0);
    short angle = -1;
    if (x != 0 || y != 0) angle = (short) Math.round((Math.toDegrees(Math.atan2(x, y)) + 360) % 360);
    // One call each (not one per axis and button) so the window other writers have is tiny.
    edu.wpi.first.hal.simulation.DriverStationDataJNI.setJoystickAxes((byte) slot, axes);
    edu.wpi.first.hal.simulation.DriverStationDataJNI.setJoystickPOVs((byte) slot, new short[] {angle});
    edu.wpi.first.hal.simulation.DriverStationDataJNI.setJoystickButtonsValue(slot, buttons);
    expectedAxes = axes;
    expectedButtons = buttons;
  }

  private static float[] expectedAxes = new float[6];
  private static int expectedButtons;

  /** True when the Driver Station still holds what write() put there (nothing wrote over it). */
  private static boolean stillThere(int slot) {
    DriverStation.refreshData();
    for (int i = 0; i < 6; i++) if (DriverStation.getStickAxis(slot, i) != expectedAxes[i]) return false;
    if (pageActive && DriverStation.getStickButtonCount(slot) < KEY_BUTTONS.length) return false;
    return DriverStation.getStickButtons(slot) == expectedButtons;
  }

  /** Sim only: plans the made-up trips the page's Run simulator asks for, with the same planner the robot drives with. */
  private void answerSimRequests() {
    if (!RobotBase.isSimulation()) return;
    for (double[] ask : simRequests.readQueueValues()) {
      if (ask.length < 5) continue;
      var from = new Pose2d(ask[1], ask[2], Rotation2d.fromRadians(Math.atan2(ask[4] - ask[2], ask[3] - ask[1])));
      var goals = new java.util.ArrayList<Translation2d>();
      for (int i = 3; i + 1 < ask.length; i += 2) goals.add(new Translation2d(ask[i], ask[i + 1]));
      var limits = drive.startConstraints();
      double id = ask[0];
      PREVIEWER.execute(() -> {
        double[] out = {id};
        try {
          java.util.List<Pose2d> poses = RouteDrive.planWhole(drive, from, goals, limits); // the real trip's planner
          if (poses != null) {
            out = new double[1 + 3 * poses.size()];
            out[0] = id;
            for (int i = 0; i < poses.size(); i++) {
              out[1 + 3 * i] = poses.get(i).getX();
              out[2 + 3 * i] = poses.get(i).getY();
              out[3 + 3 * i] = poses.get(i).getRotation().getDegrees();
            }
          }
        } catch (RuntimeException e) {
          // answer with just the id: the page makes up another trip
        }
        SmartDashboard.putNumberArray(PREFIX + "Sim Route", out);
      });
    }
  }

  /** Polled in every mode, before commands are scheduled each loop. */
  /**
   * Sim only: puts the robot at the start of a made-up trip and, once it has settled there, starts the real
   * trip (the same start() RB uses) through its targets. Needs teleop enabled, like RB does.
   */
  private void answerSimDrives(boolean teleop) {
    if (!RobotBase.isSimulation()) return;
    for (double[] ask : simDrives.readQueueValues()) {
      if (ask.length < 5) continue;
      if (!teleop) {
        SmartDashboard.putString(PREFIX + "Sim Drive Status", ask[0] + ":needs teleop");
        continue;
      }
      cancelTrip();
      Translation2d first = new Translation2d(ask[3], ask[4]);
      Translation2d from = new Translation2d(ask[1], ask[2]);
      drive.resetOdometry(new Pose2d(from, first.minus(from).getAngle()));
      drive.zeroSimVelocity();
      later.clear();
      for (int i = 5; i + 1 < ask.length; i += 2) later.add(new Translation2d(ask[i], ask[i + 1]));
      select(first);
      simStartIn = 4; // a few loops for the pose to settle, then the trip starts as if RB were tapped
      SmartDashboard.putString(PREFIX + "Sim Drive Status", ask[0] + ":started");
    }
    for (double[] ask : simCurves.readQueueValues()) {
      if (ask.length < 13 || (ask.length - 1) % 6 != 0) continue;
      if (!teleop) {
        SmartDashboard.putString(PREFIX + "Sim Drive Status", ask[0] + ":needs teleop");
        continue;
      }
      cancelTrip();
      int n = (ask.length - 1) / 6;
      var waypoints = new java.util.ArrayList<com.pathplanner.lib.path.Waypoint>();
      for (int i = 0; i < n; i++) {
        int k = 1 + i * 6;
        waypoints.add(new com.pathplanner.lib.path.Waypoint(
            i == 0 ? null : new Translation2d(ask[k + 2], ask[k + 3]),
            new Translation2d(ask[k], ask[k + 1]),
            i == n - 1 ? null : new Translation2d(ask[k + 4], ask[k + 5])));
      }
      var limits = new com.pathplanner.lib.path.PathConstraints(Constants.AutoStart.POINT_MAX_SPEED,
          Constants.AutoStart.POINT_MAX_ACCEL, Math.PI * 2, Math.PI * 4);
      var path = new com.pathplanner.lib.path.PathPlannerPath(waypoints, limits, null,
          new com.pathplanner.lib.path.GoalEndState(0, drive.getPose().getRotation()));
      Translation2d start = new Translation2d(ask[1], ask[2]);
      Translation2d first = new Translation2d(ask[5], ask[6]);
      drive.resetOdometry(new Pose2d(start, first.minus(start).getAngle()));
      drive.zeroSimVelocity();
      clear();
      SmartDashboard.putString(PREFIX + "Sim Drive Status", ask[0] + ":started");
      trip = drive.followPath(path)
          .beforeStarting(() -> SmartDashboard.putBoolean(PREFIX + "Active", true))
          .finallyDo(() -> { SmartDashboard.putBoolean(PREFIX + "Active", false); status("Arrived"); })
          .withName("Sim curve");
      CommandScheduler.getInstance().schedule(trip);
      latched = true; // like a tapped RB: the poll keeps it going instead of stopping it when RB isn't held
    }
    if (simStartIn > 0 && --simStartIn == 0) start();
  }

  /**
   * Sim only: runs tools/training/run.sh (up to 20 waves of at most 20 trips, a few JVMs at once) and shows its
   * results on the page. Needs the project folder as the working directory, as the simulator has.
   */
  private void runBatch() {
    if (!RobotBase.isSimulation()) return;
    for (String cmd : batchCommands.readQueueValues()) {
      java.nio.file.Path dir = java.nio.file.Path.of("training", "batch");
      try {
        if (cmd.startsWith("stop")) {
          java.nio.file.Files.createDirectories(dir);
          java.nio.file.Files.writeString(dir.resolve("STOP"), "stop");
        } else if (cmd.startsWith("start") && (batch == null || !batch.isAlive())) {
          java.nio.file.Files.deleteIfExists(dir.resolve("STOP"));
          batch = new ProcessBuilder("nice", "-n", "10", "tools/training/run.sh")
              .redirectErrorStream(true).redirectOutput(java.nio.file.Path.of("training", "batch-run.log").toFile()).start();
        }
      } catch (java.io.IOException e) {
        DriverStation.reportWarning("Training waves: " + e, false);
      }
    }
    publishPaths();
    long now = System.currentTimeMillis();
    if (now - batchPublished < 1000) return;
    batchPublished = now;
    try {
      java.nio.file.Path summary = java.nio.file.Path.of("training", "batch", "summary.json");
      boolean running = batch != null && batch.isAlive();
      String body = java.nio.file.Files.exists(summary) ? java.nio.file.Files.readString(summary) : "null";
      SmartDashboard.putString(PREFIX + "Batch", "{\"running\":" + running + ",\"summary\":" + body + "}");
    } catch (java.io.IOException e) {
      // the file is being rewritten: the next second will do
    }
  }

  private long pathsSeen = -1;

  /** The newest generated paths (a line each in training/batch/paths.jsonl), sent to the page whenever the file grows. */
  private void publishPaths() {
    try {
      java.nio.file.Path file = java.nio.file.Path.of("training", "batch", "paths.jsonl");
      long size = java.nio.file.Files.exists(file) ? java.nio.file.Files.size(file) : 0;
      if (size == pathsSeen) return;
      pathsSeen = size;
      var lines = java.nio.file.Files.readAllLines(file);
      var tail = lines.subList(Math.max(0, lines.size() - 250), lines.size());
      SmartDashboard.putString(PREFIX + "Paths", "[" + String.join(",", tail) + "]");
    } catch (java.io.IOException e) {
      // being written: the next poll will do
    }
  }

  void poll() {
    answerSimRequests();
    runBatch();
    readFieldChoice();
    readReports();
    // In the sim a keyboard-only setup has no controller plugged in, and the trips still have to run.
    boolean teleop = DriverStation.isTeleopEnabled() && DriverStation.isDSAttached() && (pad.isConnected() || RobotBase.isSimulation());
    SmartDashboard.putBoolean(PREFIX + "Enabled", teleop);
    SmartDashboard.putBoolean(PREFIX + "Red",
        DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red);
    readRequests();
    answerSimDrives(teleop);
    showPreview();
    boolean held = teleop && pad.getRightBumperButton();
    if (!held) collecting = false;
    if (!teleop) {
      cancelTrip();
      rbReleased = false; // a button already down at enable must be let go first
      return;
    }
    boolean pressed = held && rbReleased;
    rbReleased = !pad.getRightBumperButton();
    if (trip != null && trip.isScheduled()) {
      // One tap of RB starts the trip and it carries on by itself. Tapping again skips the point being
      // driven to (the trip goes on to the one after it, or stops if it was the last). Moving a stick,
      // a disable or a wheel lock hands the drivebase back at once.
      boolean sticks = Math.abs(pad.getLeftX()) > 0.4 || Math.abs(pad.getLeftY()) > 0.4 || Math.abs(pad.getRightX()) > 0.4;
      if (sticks || drive.isXLocked() || drive.isPoseOnly()
          || (RobotBase.isReal() && drive.isGyroDisconnected()) || (!latched && !held)) {
        cancelTrip();
        status("Stopped · tap RB to go to the next point");
        if (!later.isEmpty()) select(later.remove(0));
        return;
      }
      if (latched && pressed) {
        if (active != null && active.canSkip()) {
          active.skip();
          if (!later.isEmpty()) show(later.remove(0));
          status("Skipped a point · " + later.size() + " more after this one");
        } else {
          cancelTrip();
          status("Stopped · tap RB to go again");
        }
      }
      return;
    }
    latched = false;
    if (active != null) {
      active = null;
      preview(); // the trip stopped: show the plan again
    }
    if (pressed) {
      if (target == null) status("Pick a point on the field map first");
      else start();
    }
  }
}
