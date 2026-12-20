// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Modified work Copyright (c) 2025-2026 Triple Helix Robotics, FRC Team 2363
// https://github.com/TripleHelixProgramming
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.CANBus;
import frc.lib.RobotMode;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.bus.CANPort;

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on a roboRIO. Change the value of "simMode" to switch between "sim" (physics sim) and "replay"
 * (log replay from a file).
 */
public final class Constants {
  public static final RobotMode simMode = RobotMode.SIM;
  public static final RobotMode currentMode = RobotBase.isReal() ? RobotMode.REAL : simMode;

  public static final class FeatureFlags {
    /** Enable to print loop timing when total exceeds 20ms. */
    public static final boolean PROFILING_ENABLED = false;

    public static final boolean LEDS_ENABLED = false;
    public static final boolean VISION_ENABLED = true;

    /**
     * Enable to add the module forces from Choreo and PathPlanner trajectories as drive
     * feedforward.
     */
    public static final boolean TRAJECTORY_FORCE_FF = false;
  }

  public final class RobotConstants {
    public static final double NOMINAL_VOLTAGE = 12.0;
  }

  /**
   * Tolerances for pre-match feedback on how far the robot is from its auto start pose, shown on
   * the LEDs and the Driver Station display.
   */
  public static final class PoseSeekConstants {
    /** Heading tolerance in degrees. */
    public static final double HEADING_TOL_DEGREES = 3.0;

    /** Robot-relative forward/backward position tolerance in centimeters. */
    public static final double X_TOL_CM = 5.0;

    /** Robot-relative left/right position tolerance in centimeters. */
    public static final double Y_TOL_CM = 6.0;
  }

  public static final class USBStorageConstants {
    /** Free space on the USB log drive below which the robot warns the drive team. */
    public static final long LOW_FREE_BYTES = 2048L * 1024 * 1024;
  }

  public static final class MotorConstants {
    public static final class NEOConstants {
      public static final int DEFAULT_SUPPLY_CURRENT_LIMIT = 40;
      public static final int DEFAULT_STATOR_CURRENT_LIMIT = 60;
    }

    public static final class NEO550Constants {
      public static final int DEFAULT_SUPPLY_CURRENT_LIMIT = 5;
      public static final int DEFAULT_STATOR_CURRENT_LIMIT = 10;
    }

    public static final class NEOVortexConstants {
      public static final int DEFAULT_SUPPLY_CURRENT_LIMIT = 60;
      public static final int DEFAULT_STATOR_CURRENT_LIMIT = 100;
    }

    public static final class KrakenX60Constants {
      public static final int DEFAULT_SUPPLY_CURRENT_LIMIT = 60;
      public static final int DEFAULT_STATOR_CURRENT_LIMIT = 100;
    }
  }

  /**
   * Smart IO channels. Systemcore has six, 0 to 5, and digital inputs, PWM outputs and LED strips
   * share them, so each number can be used only once here.
   */
  public static final class SmartIOPorts {
    // max length is 8
    public static final int[] AUTONOMOUS_MODE_SELECTOR = {0, 1, 2};

    public static final int ALLIANCE_COLOR_SELECTOR = 3;

    public static final int LED_STRIP = 4;
  }

  public static final class CANBusPorts {

    /**
     * SystemCore CAN bus 0 — low-speed bus for support/sensing devices. Supports the power
     * distribution and gyro.
     */
    public static final class SC0 {
      public static final String NAME = "SC0";
      public static final CANPort BUS_ID = CANPort.CAN_S0;
      public static final CANBus BUS = new CANBus(BUS_ID);

      // Power distribution
      public static final int PD = 1;

      // Drivetrain
      public static final int GYRO = 0;
    }

    /**
     * SystemCore CAN bus 1 — high-speed bus for swerve drivetrain devices. Supports TalonFX motor
     * controllers and CANcoders.
     */
    public static final class SC1 {
      public static final String NAME = "SC1";
      public static final CANPort BUS_ID = CANPort.CAN_S1;
      public static final CANBus BUS = new CANBus(BUS_ID);

      // Drivetrain
      public static final int BACK_LEFT_DRIVE = 10;
      public static final int BACK_RIGHT_DRIVE = 18;
      public static final int FRONT_RIGHT_DRIVE = 20;
      public static final int FRONT_LEFT_DRIVE = 28;

      public static final int BACK_LEFT_TURN = 11;
      public static final int BACK_RIGHT_TURN = 19;
      public static final int FRONT_RIGHT_TURN = 21;
      public static final int FRONT_LEFT_TURN = 29;

      public static final int BACK_RIGHT_TURN_ABS_ENC = 31;
      public static final int FRONT_RIGHT_TURN_ABS_ENC = 33;
      public static final int FRONT_LEFT_TURN_ABS_ENC = 43;
      public static final int BACK_LEFT_TURN_ABS_ENC = 45;
    }
  }
}
