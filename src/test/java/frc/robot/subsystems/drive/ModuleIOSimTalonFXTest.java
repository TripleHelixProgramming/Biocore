// Copyright (c) 2025-2026 Triple Helix Robotics, FRC Team 2363
// https://github.com/TripleHelixProgramming
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;

/** Runs the Phoenix simulation in real time, because Phoenix updates on its own thread. */
class ModuleIOSimTalonFXTest {
  private static final long LOOP_PERIOD_MILLIS = 20;
  private static final int MAX_LOOPS = 250;

  @BeforeAll
  static void enable() {
    HAL.initialize();
    setEnabled(true);
  }

  @AfterAll
  static void disable() {
    setEnabled(false);
  }

  @Test
  void moduleReachesItsSetpoints() throws InterruptedException {
    var io = new ModuleIOSimTalonFX(DriveConstants.FRONT_LEFT);
    var inputs = new ModuleIO.ModuleIOInputs();

    // Stop as soon as both motors arrive. The simulated drive motor brakes hard each time it passes
    // its setpoint, so its speed does not stay within the tolerance.
    boolean arrived = false;
    for (int i = 0; i < MAX_LOOPS && !arrived; i++) {
      DriverStationSim.notifyNewData();
      DriverStationBackend.refreshData();
      io.setDriveVelocity(20.0);
      io.setTurnPosition(Rotation2d.fromDegrees(60));
      io.updateInputs(inputs);
      arrived =
          Math.abs(inputs.driveVelocityRadPerSec - 20.0) < 1.0
              && Math.abs(inputs.turnPosition.getDegrees() - 60.0) < 2.0
              && Math.abs(inputs.turnAbsolutePosition.getDegrees() - 60.0) < 2.0;
      Thread.sleep(LOOP_PERIOD_MILLIS);
    }

    assertTrue(
        arrived,
        () ->
            String.format(
                "Drive %.2f rad/s, turn %.1f deg, encoder %.1f deg",
                inputs.driveVelocityRadPerSec,
                inputs.turnPosition.getDegrees(),
                inputs.turnAbsolutePosition.getDegrees()));
    assertTrue(inputs.drivePositionRad > 0.0);
    assertEquals(1, inputs.odometryDrivePositionsRad.length);
  }

  private static void setEnabled(boolean enabled) {
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
  }
}
