package frc.robot.subsystems.questnav;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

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
    assertTrue(Double.isNaN(status.tagPosition().getX()), "no tag yet, no position");
    status.update(QuestNavWebStatus.parseForTest(LOGS), 1_000_000_000L);
    assertTrue(status.seeingTag());
    assertEquals(1.31, status.tagDistanceMeters(), 1e-9);
    assertEquals(13.6, status.tagPosition().getX(), 1e-9);
    assertEquals(3.4, status.tagPosition().getY(), 1e-9);
    status.update(QuestNavWebStatus.parseForTest(LOGS), 1_500_000_000L); // same newest line: no new frame
    assertTrue(status.seeingTag());
    status.update(QuestNavWebStatus.parseForTest(LOGS), 3_000_000_000L);
    assertFalse(status.seeingTag());
    assertEquals(0, status.tagDistanceMeters());
  }

  @Test
  void aTagLineFromBeforeTheCodeStartedIsNotATagNow() {
    var status = new QuestNavWebStatus("http://x", 0.8);
    status.update(QuestNavWebStatus.parseForTest(LOGS), 1_000_000_000L, 61_000); // logged a minute ago
    assertTrue(status.hasPolled());
    assertFalse(status.seeingTag());
    assertEquals(0, status.tagReadings());
    status.update(QuestNavWebStatus.parseForTest(LOGS.replace(":1001}", ":61900}")), 2_000_000_000L, 62_000);
    assertTrue(status.seeingTag());
    assertEquals(1, status.tagReadings());
  }

  @Test
  void aFailedRequestDoesNotMakeTheOldTagLineNewAgain() {
    var status = new QuestNavWebStatus("http://x", 0.8);
    status.update(QuestNavWebStatus.parseForTest(LOGS), 1_000_000_000L);
    status.update(null, 5_000_000_000L);
    assertFalse(status.seeingTag());
    status.update(QuestNavWebStatus.parseForTest(LOGS), 6_000_000_000L);
    assertFalse(status.seeingTag());
    assertEquals(1, status.tagReadings());
  }

  @Test
  void garbageMeansNotSeeing() {
    var status = new QuestNavWebStatus("http://x", 0.8);
    status.update(QuestNavWebStatus.parseForTest("not json"), 1L);
    assertFalse(status.seeingTag());
  }
}
