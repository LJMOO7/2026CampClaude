package frc.robot.pather;

import static org.junit.jupiter.api.Assertions.fail;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * Runs a training wave: one {@link RouteTrainer} program per robot, all at once. A robot's motor controllers can
 * only be created once per program, so the robots cannot share one. Only runs with TRAINING=1 (see build.gradle);
 * TRAIN_SHARDS sets how many robots. Each robot's output goes to build/training/shard-N.log.
 */
class RouteTrainingTest {
  private static final Path LOGS = Path.of("build", "training");

  @Test
  void wave() throws Exception {
    int shards = Integer.getInteger("training.shards", 3);
    Files.createDirectories(LOGS);
    var robots = new ArrayList<Process>();
    var stopRobots = new Thread(() -> robots.forEach(Process::destroyForcibly));
    Runtime.getRuntime().addShutdownHook(stopRobots); // a cancelled build must not leave robots driving
    try {
      for (int shard = 0; shard < shards; shard++) {
        robots.add(new ProcessBuilder(command(shard)).redirectErrorStream(true)
            .redirectOutput(log(shard).toFile()).start());
      }
      for (int shard = 0; shard < shards; shard++) {
        int code = robots.get(shard).waitFor();
        if (code != 0) fail("Robot " + shard + " exited with " + code + ":\n" + lastLines(log(shard)));
      }
    } finally {
      robots.forEach(Process::destroyForcibly);
      Runtime.getRuntime().removeShutdownHook(stopRobots);
    }
  }

  private static List<String> command(int shard) {
    var command = new ArrayList<String>();
    command.add(System.getProperty("java.home") + File.separator + "bin" + File.separator + "java");
    command.add("-Xmx512m");
    for (String name : System.getProperties().stringPropertyNames()) {
      if (name.startsWith("training.") || name.startsWith("bezier.") || name.equals("field.game")
          || name.equals("java.library.path")) {
        command.add("-D" + name + "=" + System.getProperty(name));
      }
    }
    command.add("-Dtraining.shard=" + shard);
    command.addAll(List.of("-cp", System.getProperty("java.class.path"), RouteTrainer.class.getName()));
    return command;
  }

  private static Path log(int shard) {
    return LOGS.resolve("shard-" + shard + ".log");
  }

  private static String lastLines(Path log) throws java.io.IOException {
    // Not Files.readAllLines, which throws if the log has a byte that is not UTF-8 and hides what went wrong.
    var lines = new String(Files.readAllBytes(log), StandardCharsets.UTF_8).lines().toList();
    return String.join("\n", lines.subList(Math.max(0, lines.size() - 40), lines.size()));
  }
}
