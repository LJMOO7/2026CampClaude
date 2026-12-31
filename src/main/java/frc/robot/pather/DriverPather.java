package frc.robot.pather;

import edu.wpi.first.math.filter.Debouncer;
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
import frc.robot.Constants;
import frc.robot.field.FieldGame;
import frc.robot.pathing.AutoStart;
import frc.robot.pathing.AvoidObstacles;
import frc.robot.pathing.TripPlanner;
import frc.robot.subsystems.drive.SwerveSubsystem;
import frc.robot.util.BackgroundThread;
import frc.robot.util.Dashboard;
import java.util.LinkedHashMap;
import java.util.Map;

/**
 * Drive to a point the driver picked on the field map (pather.html, or Pather/Request on any
 * NetworkTables client).
 *
 * <ul>
 *   <li>Picking a point never moves the robot. It works in every mode (disabled, auto, teleop)
 *       and the point stays until another is picked or it is cleared.
 *   <li>Tap RB in teleop to start. A press held across enable must be released first.
 *   <li>Tap again to skip the current point. A stick movement or disable stops the trip.
 * </ul>
 */
public final class DriverPather {
  private static final String PREFIX = "Pather/";
  private static final double[] EMPTY = {};
  private final SwerveSubsystem drive;
  private final XboxController pad;
  private final DoubleArraySubscriber requests = NetworkTableInstance.getDefault()
      .getDoubleArrayTopic("/SmartDashboard/Pather/Request")
      .subscribe(EMPTY, PubSubOption.keepDuplicates(true), PubSubOption.pollStorage(1));
  /** The field the web page has picked, so the sim's obstacles match what it shows. */
  private final edu.wpi.first.networktables.StringSubscriber fieldChoice = NetworkTableInstance.getDefault()
      .getStringTopic("/SmartDashboard/Pather/Field Choice").subscribe("");
  /** The page's P key: while true the simulator's clock is paused, which freezes everything in it. */
  private final edu.wpi.first.networktables.BooleanSubscriber freeze = NetworkTableInstance.getDefault()
      .getBooleanTopic("/SmartDashboard/Pather/Freeze").subscribe(false);
  private static final java.util.concurrent.atomic.AtomicBoolean FREEZE_WATCHER = new java.util.concurrent.atomic.AtomicBoolean();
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
  /** Points picked during a trip, driven to one after another once the target is reached. */
  private final java.util.ArrayList<Translation2d> later = new java.util.ArrayList<>();
  private RouteDrive active;
  private int drawnQueue;
  private boolean rbReleased;
  /**
   * RB counts as let go only once it has been up this long. In the sim the map page and the controller bridge
   * both write the driver's controller, so a held button can drop out for a loop. Read as a second tap, that
   * stopped the trip or skipped a point.
   */
  private static final double RB_RELEASE_SECONDS = 0.05;
  private final Debouncer rbFilter = new Debouncer(RB_RELEASE_SECONDS, Debouncer.DebounceType.kFalling);
  private boolean rbDown;
  // One preview may run and only the latest request waits. Rapid clicks must not queue
  // minutes of obsolete geometry work ahead of the current selection.
  private static final java.util.concurrent.Executor PREVIEWER = new java.util.concurrent.ThreadPoolExecutor(
      1, 1, 0, java.util.concurrent.TimeUnit.SECONDS, new java.util.concurrent.ArrayBlockingQueue<>(1), r -> BackgroundThread.create(r, "Pather preview"),
      new java.util.concurrent.ThreadPoolExecutor.DiscardOldestPolicy());
  private record Preview(long serial, java.util.List<Pose2d> solid, java.util.List<Pose2d> next) {}
  private long previewSerial;
  private volatile Preview previewReady;
  /** RB is down but nothing is driving (a point was picked after it went down): more picks queue up. */
  private boolean collecting;

  public DriverPather(SwerveSubsystem drive, XboxController pad) {
    this.drive = drive;
    this.pad = pad;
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
    SmartDashboard.putBoolean(PREFIX + "Set X Y", false);
    SmartDashboard.putBoolean(PREFIX + "Clear", false);
    SmartDashboard.putBoolean(PREFIX + "Active", false);
    clear();
    startFreezeWatcher();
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
        var poses = TripPlanner.planWhole(drive::getFieldVelocity, from, points, limits);
        if (poses != null && !poses.isEmpty()) {
          int mid = poses.size() - 1;
          if (points.size() > 1) {
            mid = 0;
            for (int i = 1; i < poses.size(); i++) {
              if (poses.get(i).getTranslation().getDistance(points.get(0))
                  < poses.get(mid).getTranslation().getDistance(points.get(0))) mid = i;
            }
          }
          previewReady = new Preview(serial, poses.subList(0, mid + 1), poses.subList(mid, poses.size()));
          return;
        }
      } catch (RuntimeException e) {
        DriverStation.reportWarning("Route preview failed: " + e, false);
      }
      previewReady = new Preview(serial, java.util.List.of(), java.util.List.of());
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
    Pose2d goal = new Pose2d(target, drive.getPose().getRotation());
    var route = new java.util.ArrayList<Translation2d>();
    route.add(target);
    route.addAll(later);
    active = new RouteDrive(drive, goal, this::status).through(route, this::passedPoint);
    trip = active.command()
        .beforeStarting(() -> {
          SmartDashboard.putBoolean(PREFIX + "Active", true);
          status("Planning");
        })
        .finallyDo(() -> SmartDashboard.putBoolean(PREFIX + "Active", false))
        .withName("Drive to field point");
    CommandScheduler.getInstance().schedule(trip);
  }

  /** Applies a pick: from the field map page, the Elastic spot list or the X/Y boxes. */
  private void applyPick(double[] xy) {
    boolean valid = xy.length == 2 && Double.isFinite(xy[0]) && Double.isFinite(xy[1])
        && xy[0] >= 0 && xy[0] <= Constants.Field.LENGTH && xy[1] >= 0 && xy[1] <= Constants.Field.WIDTH;
    if (valid && trip != null && trip.isScheduled()) {
      // Picked while driving: keep going and visit this point after the current one.
      Translation2d added = snap(new Translation2d(xy[0], xy[1]));
      later.add(added);
      if (active != null) active.append(added);
      showQueue();
      status("Point added · " + later.size() + " more after this one");
      return;
    }
    boolean rbHeld = DriverStation.isTeleopEnabled() && rbDown;
    if (valid && rbHeld && collecting) {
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
    collecting = valid && rbHeld;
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

  /** Polled in every mode, before commands are scheduled each loop. */
  public void poll() {
    readFieldChoice();
    // In the sim a keyboard-only setup has no controller plugged in, and the trips still have to run.
    boolean teleop = DriverStation.isTeleopEnabled() && DriverStation.isDSAttached() && (pad.isConnected() || RobotBase.isSimulation());
    Dashboard.putBoolean(PREFIX + "Enabled", teleop);
    Dashboard.putBoolean(PREFIX + "Red",
        DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red);
    rbDown = rbFilter.calculate(pad.getRightBumperButton());
    readRequests();
    showPreview();
    boolean held = teleop && rbDown;
    if (!held) collecting = false;
    if (!teleop) {
      cancelTrip();
      rbReleased = false; // a button already down at enable must be let go first
      return;
    }
    boolean pressed = held && rbReleased;
    rbReleased = !rbDown;
    if (trip != null && trip.isScheduled()) {
      // One tap of RB starts the trip and it carries on by itself. Tapping again skips the point being
      // driven to (the trip goes on to the one after it, or stops if it was the last). Moving a stick,
      // a disable or a wheel lock hands the drivebase back at once.
      boolean sticks = Math.abs(pad.getLeftX()) > 0.4 || Math.abs(pad.getLeftY()) > 0.4 || Math.abs(pad.getRightX()) > 0.4;
      if (sticks || drive.isXLocked() || drive.isPoseOnly()
          || (RobotBase.isReal() && drive.isGyroDisconnected())) {
        cancelTrip();
        status("Stopped · tap RB to go to the next point");
        if (!later.isEmpty()) select(later.remove(0));
        return;
      }
      if (pressed) {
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
