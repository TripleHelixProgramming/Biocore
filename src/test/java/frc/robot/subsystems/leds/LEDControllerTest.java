// Copyright (c) 2025-2026 Triple Helix Robotics, FRC Team 2363
// https://github.com/TripleHelixProgramming
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.leds;

import static org.junit.jupiter.api.Assertions.*;

import frc.lib.autoselect.AllianceSelector;
import frc.lib.autoselect.AutoSelector;
import frc.robot.Constants.SmartIOPorts;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.led.LEDPattern;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.AddressableLEDSim;
import org.wpilib.util.Color;

/** Applies patterns and checks the colors that reach the simulated LED strip. */
class LEDControllerTest {
  private static LEDController leds;

  @BeforeAll
  static void setUpLeds() {
    HAL.initialize();
    // Claim the switch channels first, as the robot does, so a shared channel fails the tests
    var allianceSelector = new AllianceSelector(SmartIOPorts.ALLIANCE_COLOR_SELECTOR);
    new AutoSelector(SmartIOPorts.AUTONOMOUS_MODE_SELECTOR, allianceSelector::getAllianceColor);
    leds = LEDController.getInstance();
  }

  @BeforeEach
  void clear() {
    leds.clear();
    leds.periodic();
  }

  @Test
  void poseSeekShowsTheDirectionToTheTarget() {
    // The target is ahead, at the same heading, and in line with the robot
    leds.displayPoseSeek(Pose2d.ZERO, new Pose2d(1.0, 0.0, Rotation2d.ZERO));
    leds.periodic();

    assertStrip(Color.GREEN, 17, 20);
    assertStrip(Color.WHITE, 8, 15);
    assertStrip(Color.WHITE, 3, 6);
    assertStrip(Color.BLACK, 0, 2);
    assertStrip(Color.BLACK, 21, 35);
  }

  @Test
  void countingBlocksLightsOneBlockPerCount() {
    LEDSeries.AUTO_SELECTION.applyPattern(
        LEDCustomPattern.countingBlocks(
            () -> 2,
            () -> Color.BLUE,
            LEDConstants.LEDS_PER_BLOCK,
            LEDConstants.LEDS_BETWEEN_BLOCKS));
    leds.periodic();

    assertStrip(Color.BLUE, 24, 24);
    assertStrip(Color.BLACK, 25, 25);
    assertStrip(Color.BLUE, 26, 26);
    assertStrip(Color.BLACK, 27, 35);
  }

  @Test
  void groupPatternReachesItsPartOfTheStrip() {
    LEDGroup.ALL.applyPattern(LEDPattern.solid(Color.RED));
    leds.periodic();

    assertStrip(Color.RED, 0, 11);
    assertStrip(Color.BLACK, 12, 35);
  }

  /** Checks the colors sent to the strip, which are three bytes per LED. */
  private static void assertStrip(Color color, int first, int last) {
    byte[] data = new AddressableLEDSim(SmartIOPorts.LED_STRIP).getData();
    assertEquals(3 * LEDStrip.MAIN.getLength(), data.length);
    for (int i = first; i <= last; i++) {
      var actual = new Color(data[3 * i] & 0xFF, data[3 * i + 1] & 0xFF, data[3 * i + 2] & 0xFF);
      assertEquals(color, actual, "LED " + i);
    }
  }
}
