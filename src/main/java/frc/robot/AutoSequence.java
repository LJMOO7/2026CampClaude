package frc.robot;

import com.fasterxml.jackson.databind.ObjectMapper;
import edu.wpi.first.wpilibj.Filesystem;
import frc.robot.lib.BLine.Path;
import frc.robot.subsystems.drive.BLinePaths;
import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * An auto: the steps in deploy/autos/sequences/(name).json, run one after another. A step is one of
 * <pre>
 * {"path": "Rebuilt 1 Sweep"}    drive deploy/autos/paths/Rebuilt 1 Sweep.json (drawn in BLine Web)
 * {"wait_seconds": 3.0}          stand still
 * {"event": "Auto Aim"}          or "Stop Auto Aim"
 * </pre>
 *
 * @param resetsPose the robot is placed on the auto's start, so the pose is set there as it begins
 */
record AutoSequence(String name, boolean resetsPose, List<Step> steps) {
  sealed interface Step permits Drive, Wait, Event {}

  record Drive(String name, Path path) implements Step {}

  record Wait(double seconds) implements Step {}

  record Event(String name) implements Step {}

  private static File folder() {
    return new File(Filesystem.getDeployDirectory(), "autos/sequences");
  }

  /** The names of all autos, in order. */
  static List<String> names() {
    File[] files = folder().listFiles((dir, file) -> file.endsWith(".json"));
    if (files == null) return List.of();
    return Arrays.stream(files).map(file -> file.getName().replaceFirst("\\.json$", "")).sorted().toList();
  }

  /** Reads an auto and its paths. Fails if any part is missing, so half an auto never runs. */
  static AutoSequence load(String name) throws IOException {
    var json = new ObjectMapper().readTree(new File(folder(), name + ".json"));
    var steps = new ArrayList<Step>();
    for (var step : json.path("steps")) {
      if (step.has("path")) {
        String path = step.get("path").asText();
        steps.add(new Drive(path, BLinePaths.load(path).orElseThrow(() -> new IOException("no path " + path))));
      } else if (step.has("wait_seconds")) {
        steps.add(new Wait(step.get("wait_seconds").asDouble()));
      } else if (step.has("event")) {
        String event = step.get("event").asText();
        if (!event.equals("Auto Aim") && !event.equals("Stop Auto Aim")) throw new IOException("unknown event " + event);
        steps.add(new Event(event));
      } else {
        throw new IOException("unknown step " + step);
      }
    }
    return new AutoSequence(name, json.path("reset_pose").asBoolean(false), List.copyOf(steps));
  }

  List<Drive> paths() {
    return steps.stream().filter(Drive.class::isInstance).map(Drive.class::cast).toList();
  }
}
