package frc.robot.pather;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.pathing.BezierRoute;
import frc.robot.pathing.RoutePath;
import java.security.MessageDigest;
import java.util.ArrayList;
import java.util.HexFormat;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** The parts of a trip's planning that depend on the robot moving, and the previews. */
class TripPlanningTest {
  private final List<RoutePath> driven = new ArrayList<>();

  @BeforeAll
  static void setup() throws Exception {
    DriverPatherTest.setup();
  }

  @BeforeEach
  void reset() {
    new DriverPatherTest().reset();
    BezierRoute.observeDrivenCurves(driven::add);
  }

  @AfterEach
  void stopObserving() {
    BezierRoute.observeDrivenCurves(null);
  }

  private static Translation2d velocity() {
    var v = DriverPatherTest.robotDrive().getFieldVelocity();
    return new Translation2d(v.vxMetersPerSecond, v.vyMetersPerSecond);
  }

  private static void tapToStart() {
    DriverPatherTest.hold(true);
    DriverPatherTest.hold(false);
    assertTrue(DriverPatherTest.active(), DriverPatherTest.status());
  }

  private static void finish() {
    for (int i = 0; i < 1500 && DriverPatherTest.active(); i++) DriverPatherTest.step(1);
    assertEquals("Arrived", DriverPatherTest.status());
  }

  /** Where a line on the dashboard's field ends, or null when it is empty. */
  private static Translation2d endOf(String line) {
    List<Pose2d> poses = DriverPatherTest.robotDrive().getSwerveDrive().field.getObject(line).getPoses();
    return poses.isEmpty() ? null : poses.get(poses.size() - 1).getTranslation();
  }

  private static String describe(List<RoutePath> routes) {
    var text = new StringBuilder();
    for (var path : routes) {
      for (int i = 0; i < path.numPoints(); i++) text.append(path.getPoint(i).position()).append(';');
      text.append(path.getEnd()).append(path.getTurns()).append(path.getZones()).append('\n');
    }
    return text.toString();
  }

  /**
   * Prints a digest of the routes. To compare with another version on the same computer, set {@code name} to it.
   * The simulator carries on from one test to the next, so adding or renaming a test here can change a digest too.
   */
  private static void compare(String name, String routes) throws Exception {
    var sha = MessageDigest.getInstance("SHA-256");
    String digest = HexFormat.of().formatHex(sha.digest(routes.getBytes(java.nio.charset.StandardCharsets.UTF_8)), 0, 8);
    System.out.println(name + "=" + digest);
    String expected = System.getenv(name);
    if (expected != null) assertEquals(expected, digest, name);
  }

  /** No single curve fits these points, so each is driven to in turn, still moving as it passes one. */
  @Test
  void pointsWithoutOneCurveThroughThemAreDrivenLegByLegWithoutStopping() throws Exception {
    double[][] trips = { // x, y, degrees, then the points
        {5.45, 5.08, 90, 10.77, 1.96, 10.77, 1.01}, {7.62, 1.30, 90, 1.28, 4.73, 11.14, 5.09},
        {13.22, 0.78, 0, 3.38, 1.68, 9.37, 6.44}, {13.02, 3.55, 270, 2.74, 4.32, 14.95, 6.99}};
    var routes = new StringBuilder();
    int rolling = 0;
    for (double[] trip : trips) {
      new DriverPatherTest().reset();
      DriverPatherTest.place(trip[0], trip[1], trip[2]);
      driven.clear();
      DriverPatherTest.hold(true); // points picked while RB is held queue up
      DriverPatherTest.request(trip[3], trip[4]);
      DriverPatherTest.request(trip[5], trip[6]);
      DriverPatherTest.hold(false);
      tapToStart();
      finish();
      rolling += (int) driven.stream().filter(path -> path.getEnd().velocityMPS() > 0.1).count();
      routes.append(describe(driven));
      System.out.println("TRIP " + java.util.Arrays.toString(trip) + " end speeds "
          + driven.stream().map(path -> path.getEnd().velocityMPS()).toList());
    }
    assertTrue(rolling > 0, "at least one leg ends on the move");
    compare("LEGS_DIGEST", routes.toString());
  }

  @Test
  void skippingAPointWhileDrivingPlansFromTheMovingRobot() throws Exception {
    DriverPatherTest.place(6.5, 0.75, 0);
    DriverPatherTest.request(12.5, 0.75);
    tapToStart();
    DriverPatherTest.request(9.5, 5.5);
    for (int i = 0; i < 200 && velocity().getX() < 2; i++) DriverPatherTest.step(1);
    assertTrue(velocity().getX() >= 2, "under way at " + velocity());
    int before = driven.size();
    DriverPatherTest.hold(true); // skip the first point
    DriverPatherTest.hold(false);
    assertTrue(driven.size() > before, "a new route is being driven");
    assertTrue(velocity().getNorm() > 1.5, "it didn't stop to plan: " + velocity());
    finish();
    compare("SKIP_DIGEST", describe(driven));
  }

  /** Picks again while the first pick's route is still being planned, several times since the timing varies. */
  @Test
  void aPreviewOfAnOlderPickIsNeverShown() throws Exception {
    var older = new Translation2d(14, 2.6);
    var newer = new Translation2d(9.5, 6.5);
    for (int round = 0; round < 10; round++) {
      new DriverPatherTest().reset();
      DriverPatherTest.request(older.getX(), older.getY());
      DriverPatherTest.request(newer.getX(), newer.getY());
      Translation2d end = null;
      long started = System.nanoTime();
      while (end == null || end.getDistance(newer) > 0.1) {
        assertTrue(System.nanoTime() - started < 5e9, "no preview for the newer pick, the line ends at " + end);
        DriverPatherTest.step(1);
        end = endOf("Pather Route");
        assertFalse(end != null && end.getDistance(older) < 0.5, "the older pick's route is shown");
      }
    }
  }
}
