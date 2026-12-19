// Copyright (c) 2025-2026 Triple Helix Robotics, FRC Team 2363
// https://github.com/TripleHelixProgramming
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;
import org.wpilib.fields.Field;

/**
 * Robot code uses the field-centered frame: origin at the center of the field, +X toward the blue
 * alliance wall. A layout in any other frame compiles and loads, so check the tag positions.
 */
class FieldFrameTest {
  // Tags sit on field elements and walls, whose faces can be slightly outside the nominal field
  private static final double MARGIN_METERS = 0.1;

  private final Field layout = Vision.getAprilTagLayout();

  @Test
  void everyTagIsInsideTheCenteredField() {
    double halfLength = layout.getFieldLength() / 2.0 + MARGIN_METERS;
    double halfWidth = layout.getFieldWidth() / 2.0 + MARGIN_METERS;
    for (var tag : layout.getTags()) {
      var pose = layout.getTagPose(tag.getID()).orElseThrow();
      assertTrue(
          Math.abs(pose.getX()) <= halfLength && Math.abs(pose.getY()) <= halfWidth,
          "Tag " + tag.getID() + " is outside the centered field: " + pose);
    }
  }
}
