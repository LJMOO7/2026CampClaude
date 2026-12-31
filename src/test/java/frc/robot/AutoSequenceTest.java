package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.Filesystem;
import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

class AutoSequenceTest {
  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize(500, 0));
  }

  private static AutoSequence read(String json) throws IOException {
    var file = new File(Filesystem.getDeployDirectory(), "autos/sequences/Temp Sequence.json");
    try {
      Files.writeString(file.toPath(), json);
      return AutoSequence.load("Temp Sequence");
    } finally {
      file.delete();
    }
  }

  @Test
  void readsStepsInOrderAndWhetherThePoseIsReset() throws IOException {
    var auto = read("{\"reset_pose\": true, \"steps\": [{\"path\": \"New Path\"}, {\"event\": \"Auto Aim\"}, {\"wait_seconds\": 1.5}]}");
    assertTrue(auto.resetsPose());
    assertEquals("New Path", ((AutoSequence.Drive) auto.steps().get(0)).name());
    assertEquals(new AutoSequence.Event("Auto Aim"), auto.steps().get(1));
    assertEquals(new AutoSequence.Wait(1.5), auto.steps().get(2));
    assertFalse(read("{\"steps\": []}").resetsPose(), "off unless the file says so");
  }

  @Test
  void refusesAnAutoWithAMissingPathOrAMistypedStep() {
    assertThrows(IOException.class, () -> read("{\"steps\": [{\"path\": \"No Such Path\"}]}"));
    assertThrows(IOException.class, () -> read("{\"steps\": [{\"event\": \"Auto Aimm\"}]}"));
    assertThrows(IOException.class, () -> read("{\"steps\": [{\"wiat\": 3}]}"));
  }
}
