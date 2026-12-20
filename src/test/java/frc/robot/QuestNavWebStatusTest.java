package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.subsystems.questnav.QuestNavWebStatus;
import org.junit.jupiter.api.Test;

class QuestNavWebStatusTest {
  private static final String LOGS = "﻿{\"success\":true,\"logs\":["
      + "{\"Message\":\"[AprilTagManager.cs] PoseLib estimate: Pos(13.6, 3.4, 1.8) tags=1 inliers=4/4 ratio=1.00 dist=1.31m stdDev=0.08\",\"StackTrace\":\"\",\"Type\":\"Log\",\"Timestamp\":1000},"
      + "{\"Message\":\"[AprilTagManager.cs] 1 usable tag(s) detected (ignore-set hides 0)\",\"StackTrace\":\"\",\"Type\":\"Log\",\"Timestamp\":1001},"
      + "{\"Message\":\"[AprilTagManager.cs] 0 usable tag(s) detected (ignore-set hides 0)\",\"StackTrace\":\"\",\"Type\":\"Log\",\"Timestamp\":1500}]}";

  @Test
  void seesTagWhileDetectionsKeepComingAndDropsWhenTheyStop() {
    var status = new QuestNavWebStatus("http://x", 0.8);
    assertFalse(status.seeingTag());
    status.update(QuestNavWebStatus.parseForTest(LOGS), 1_000_000_000L);
    assertTrue(status.seeingTag());
    assertEquals(1.31, status.tagDistanceMeters(), 1e-9);
    status.update(QuestNavWebStatus.parseForTest(LOGS), 1_500_000_000L); // same newest line: no new frame
    assertTrue(status.seeingTag());
    status.update(QuestNavWebStatus.parseForTest(LOGS), 3_000_000_000L);
    assertFalse(status.seeingTag());
    assertEquals(0, status.tagDistanceMeters());
  }

  @Test
  void garbageMeansNotSeeing() {
    var status = new QuestNavWebStatus("http://x", 0.8);
    status.update(QuestNavWebStatus.parseForTest("not json"), 1L);
    assertFalse(status.seeingTag());
  }
}
