package frc.robot;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.field.FieldGame;
import java.io.File;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;
import java.util.TreeSet;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/**
 * The names other programs use: the Elastic layouts and the field pather page (LJMOO7/field-pather). A
 * renamed or missing topic breaks them without any error, so this looks at what a running robot publishes.
 */
class DashboardContractTest {
  /** Published by Robot itself, which this test doesn't start (it would open the log and the web server). */
  private static final Set<String> FROM_ROBOT =
      Set.of("/SmartDashboard/Robot/Status", "/SmartDashboard/Robot/Battery Voltage");
  /** First published when something happens that this test doesn't cause. Not checked. */
  private static final Set<String> AFTER_AN_EVENT = Set.of(
      "/SmartDashboard/Drive/Turn Blocked Count", // a turn is blocked
      "/SmartDashboard/QuestNav/Mount Pitch (deg)", "/SmartDashboard/QuestNav/Mount Roll (deg)", // calibration ends
      "/SmartDashboard/QuestNav/Pose X (m)", "/SmartDashboard/QuestNav/Pose Y (m)", // the headset sends a frame
      "/SmartDashboard/QuestNav/Pose Heading (deg)");
  /** Published by the PhotonVision coprocessor. */
  private static final String PHOTON_CAMERAS = "/CameraPublisher/PhotonVision ";

  private static RobotContainer robot;
  private static XboxControllerSim driver;

  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    SimHooks.restartTiming();
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    SmartDashboard.putString("Auto/Last Selected", "Rebuilt 1 Sweep");
    robot = new RobotContainer();
    driver = new XboxControllerSim(0);
    driver.setPOV(-1);
    new XboxControllerSim(1).setPOV(-1);
    step(10);
  }

  @AfterEach
  void release() {
    driver.setRightBumperButton(false);
    driver.setRightTriggerAxis(0);
    CommandScheduler.getInstance().cancelAll();
    pick();
    step(10);
  }

  private static void step(int loops) {
    for (int i = 0; i < loops; i++) {
      SimHooks.stepTiming(0.02);
      DriverStationSim.notifyNewData();
      DriverStation.refreshData();
      CommandScheduler.getInstance().run();
    }
  }

  private static final edu.wpi.first.networktables.DoubleArrayPublisher REQUEST = NetworkTableInstance.getDefault()
      .getDoubleArrayTopic("/SmartDashboard/Pather/Request").publish(PubSubOption.keepDuplicates(true));

  private static void pick(double... point) {
    REQUEST.set(point);
  }

  /** Every topic a layout shows, with the data type it expects ("" when the layout doesn't say). */
  private static void collect(JsonNode node, Map<String, String> topics) {
    if (node.path("topic").isTextual()) {
      topics.merge(node.get("topic").asText(), node.path("data_type").asText(""), (a, b) -> a.isEmpty() ? b : a);
    }
    node.forEach(child -> collect(child, topics));
  }

  @Test
  void everythingOnTheElasticLayoutsIsPublished() throws Exception {
    CommandScheduler.getInstance().schedule(robot.startAutoCommand()); // publishes the start offset
    step(1);
    var published = new TreeMap<String, String>();
    for (var topic : NetworkTableInstance.getDefault().getTopics()) {
      if (topic.exists()) published.put(topic.getName(), topic.getTypeString());
    }
    var problems = new TreeSet<String>();
    var onALayout = new TreeSet<String>();
    for (String layout : new String[] {"elastic-layout.json", "elastic-layout-laptop2.json"}) {
      var wanted = new TreeMap<String, String>();
      collect(new ObjectMapper().readTree(new File(Filesystem.getDeployDirectory(), layout)), wanted);
      assertTrue(wanted.size() > 50, layout + " was read");
      onALayout.addAll(wanted.keySet());
      wanted.forEach((topic, type) -> {
        if (AFTER_AN_EVENT.contains(topic) || FROM_ROBOT.contains(topic) || topic.startsWith(PHOTON_CAMERAS)) return;
        String actual = published.get(topic);
        if (actual != null) {
          if (!type.isEmpty() && !type.equals(actual)) problems.add(topic + " is " + actual + ", not " + type);
        } else if (published.keySet().stream().noneMatch(name -> name.startsWith(topic + "/"))) {
          problems.add(topic + " (" + layout + ") isn't published");
        }
      });
    }
    assertEquals(Set.of(), problems);
    assertTrue(onALayout.containsAll(AFTER_AN_EVENT) && onALayout.containsAll(FROM_ROBOT), "no stale exceptions");
  }

  @Test
  void theFieldPatherPageIsInTheDeployFolder() throws Exception {
    File deploy = Filesystem.getDeployDirectory();
    for (String name : new String[] {"pather.html", "pather.js"}) {
      assertTrue(new File(deploy, name).length() > 0, name);
    }
    var fields = new ObjectMapper().readTree(new File(deploy, "pather-fields/fields.json"));
    assertFalse(fields.isEmpty());
    for (JsonNode field : fields) {
      String image = field.path("image").asText();
      assertTrue(new File(deploy, "pather-fields/" + image).length() > 0, image);
    }
  }

  @Test
  void theFieldPatherPageFindsItsTopics() {
    var types = Map.ofEntries(
        Map.entry("Active", "boolean"), Map.entry("Enabled", "boolean"), Map.entry("Red", "boolean"),
        Map.entry("Field", "string"), Map.entry("Status", "string"),
        Map.entry("Queue", "double[]"), Map.entry("Target", "double[]"), Map.entry("Zones Rebuilt", "double[]"),
        Map.entry("Hitboxes Rebuilt", "double[]"), Map.entry("Hitboxes Crescendo", "double[]"),
        Map.entry("Hitboxes Reefscape", "double[]"), Map.entry("Hitboxes Reefscape Soft", "double[]"));
    types.forEach((name, type) -> {
      var topic = NetworkTableInstance.getDefault().getTopic("/SmartDashboard/Pather/" + name);
      assertTrue(topic.exists(), name);
      assertEquals(type, topic.getTypeString(), name);
    });
    for (String field : new String[] {"Rebuilt", "Crescendo", "Reefscape", "Reefscape Soft"}) {
      double[] boxes = SmartDashboard.getNumberArray("Pather/Hitboxes " + field, new double[0]);
      assertTrue(boxes.length > 0 && boxes.length % 6 == 0, field + ": six numbers for each hitbox");
    }
    double[] zones = SmartDashboard.getNumberArray("Pather/Zones Rebuilt", new double[0]);
    assertTrue(zones.length > 0 && zones.length % 5 == 0, "five numbers for each zone");

    assertFalse(SmartDashboard.getBoolean("Pather/Red", true));
    DriverStationSim.setAllianceStationId(AllianceStationID.Red1);
    step(2);
    assertTrue(SmartDashboard.getBoolean("Pather/Red", false));
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    step(2);
  }

  @Test
  void theFieldPickedOnThePageReplacesTheObstaclesAndKeepsThePoint() {
    String before = FieldGame.name();
    var choice = NetworkTableInstance.getDefault().getStringTopic("/SmartDashboard/Pather/Field Choice").publish();
    try {
      var hub = Constants.Field.BLUE_HUB;
      pick(hub.getX(), hub.getY());
      step(2);
      double[] besideHub = SmartDashboard.getNumberArray("Pather/Target", new double[0]);
      assertEquals(2, besideHub.length);
      assertTrue(Math.hypot(besideHub[0] - hub.getX(), besideHub[1] - hub.getY()) > 0.5, "moved off Rebuilt's hub");

      choice.set("Crescendo");
      step(2);
      assertEquals("Crescendo", SmartDashboard.getString("Pather/Field", ""));
      assertArrayEquals(besideHub, SmartDashboard.getNumberArray("Pather/Target", new double[0]), 0.5,
          "a point picked before the field was announced stays");

      pick(8.27, 1.0);
      step(2);
      assertArrayEquals(new double[] {8.27, 1.0},
          SmartDashboard.getNumberArray("Pather/Target", new double[0]), 1e-9);
      pick(3.4, 4.1); // on a stage leg, which only Crescendo has
      step(2);
      double[] besideLeg = SmartDashboard.getNumberArray("Pather/Target", new double[0]);
      assertTrue(Math.hypot(besideLeg[0] - 3.4, besideLeg[1] - 4.1) > 0.3, "moved off the stage leg");
    } finally {
      choice.set(before);
      step(2);
      choice.close();
    }
    assertEquals(before, SmartDashboard.getString("Pather/Field", ""));
  }

  /**
   * The pather is read before the driver's turn requests, so a trip and auto aim pressed in the same loop
   * start the trip only. In the other order the robot would start aiming first.
   */
  @Test
  void aTripPressedTogetherWithAutoAimWins() {
    var drive = robot.drivebase();
    drive.resetOdometry(new Pose2d(2.0, 2.0, Rotation2d.kZero)); // in the blue zone
    drive.zeroSimVelocity();
    step(15);
    driver.setRightTriggerAxis(1);
    step(2);
    assertTrue(SmartDashboard.getBoolean("Aim/Aiming", false), "auto aim works from here");
    driver.setRightTriggerAxis(0);
    step(10);
    pick(2.0, 5.5);
    step(3);

    driver.setRightTriggerAxis(1);
    driver.setRightBumperButton(true);
    step(1);
    assertTrue(SmartDashboard.getBoolean("Pather/Active", false), SmartDashboard.getString("Pather/Status", ""));
    assertTrue(SmartDashboard.getBoolean("Aim/Trigger Held", false), "the trigger was read in the same loop");
    assertFalse(SmartDashboard.getBoolean("Aim/Aiming", true), "the trip has the drive");
  }
}
