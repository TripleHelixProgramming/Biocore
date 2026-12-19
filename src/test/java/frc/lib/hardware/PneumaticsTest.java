// Copyright (c) 2025-2026 Triple Helix Robotics, FRC Team 2363
// https://github.com/TripleHelixProgramming
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.lib.hardware;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.hardware.pneumatic.DoubleSolenoid;
import org.wpilib.hardware.pneumatic.PneumaticsModuleType;
import org.wpilib.simulation.DoubleSolenoidSim;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.REVPHSim;

/** Runs the simulated pneumatics and reads the result back through the logged compressor. */
class PneumaticsTest {
  private static final double LOOP_PERIOD_SECS = 0.02;

  @BeforeAll
  static void initializeHal() {
    HAL.initialize();
  }

  @AfterAll
  static void disable() {
    setEnabled(false);
  }

  @Test
  void compressorRefillsTheTankAfterTheSolenoidUsesAir() {
    try (var compressor =
            new LoggedCompressor(CANPort.CAN_S0, PneumaticsModuleType.REV_PH, "Compressor");
        var solenoid = new DoubleSolenoid(CANPort.CAN_S0, PneumaticsModuleType.REV_PH, 0, 1)) {
      var simulator =
          new PneumaticsSimulator(
              new DoubleSolenoidSim(PneumaticsModuleType.REV_PH, 0, 1), new REVPHSim());
      var inputs = new LoggedCompressor.CompressorInputs();

      // The tank starts full, so the compressor stays off
      setEnabled(true);
      solenoid.set(DoubleSolenoid.Value.REVERSE);
      simulator.update(LOOP_PERIOD_SECS);
      compressor.updateInputs(inputs);
      double fullPsi = simulator.getTankPressurePsi();
      assertFalse(inputs.enabled);
      assertTrue(inputs.pressureSwitch);
      assertEquals(0.0, inputs.currentAmps, 1e-6);

      // Extending the cylinder uses air, and the compressor turns on
      solenoid.set(DoubleSolenoid.Value.FORWARD);
      run(simulator, 1.0);
      compressor.updateInputs(inputs);
      double usedPsi = simulator.getTankPressurePsi();
      assertTrue(usedPsi < fullPsi - 1.0, "Tank pressure stayed at " + usedPsi + " psi");
      assertTrue(simulator.isCompressorRunning());
      assertTrue(inputs.enabled);
      assertFalse(inputs.pressureSwitch);
      assertTrue(inputs.currentAmps > 5.0, "Compressor drew " + inputs.currentAmps + " A");
      assertEquals(simulator.getCompressorCurrentAmps(), inputs.currentAmps, 1e-6);

      // The compressor refills the tank and turns off
      run(simulator, 60.0);
      compressor.updateInputs(inputs);
      assertEquals(fullPsi, simulator.getTankPressurePsi(), 0.5);
      assertFalse(inputs.enabled);
      assertTrue(inputs.pressureSwitch);

      compressor.log();
    }
  }

  private static void run(PneumaticsSimulator simulator, double seconds) {
    for (double t = 0; t < seconds; t += LOOP_PERIOD_SECS) simulator.update(LOOP_PERIOD_SECS);
  }

  private static void setEnabled(boolean enabled) {
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
  }
}
