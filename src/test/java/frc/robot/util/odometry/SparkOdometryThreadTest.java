// Copyright (c) 2025-2026 Triple Helix Robotics, FRC Team 2363
// https://github.com/TripleHelixProgramming
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.util.odometry;

import static org.junit.jupiter.api.Assertions.*;

import com.revrobotics.REVLibError;
import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import frc.robot.Constants.CANBusPorts.SC0;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.SimHooks;

/** Runs the Spark helpers against one simulated Spark Max. */
class SparkOdometryThreadTest {
  // Not assigned to any device on the robot
  private static final int SPARK_ID = 60;

  private static SparkMax spark;
  private static SparkMaxSim sparkSim;

  @BeforeAll
  static void setUpSpark() {
    HAL.initialize();
    SimHooks.pauseTiming();
    spark = new SparkMax(SC0.BUS_ID, SPARK_ID, MotorType.kBrushless);
    sparkSim = new SparkMaxSim(spark, DCMotor.getNeo(1));
  }

  @AfterAll
  static void tearDownSpark() {
    SimHooks.resumeTiming();
  }

  @Test
  void backgroundThreadCachesSparkReadings() {
    var inputs =
        SparkOdometryThread.getInstance().registerSpark(spark, spark.getEncoder(), () -> 7.0);
    SparkOdometryThread.getInstance().start();

    for (double position : new double[] {2.0, 5.0}) {
      sparkSim.getRelativeEncoderSim().setPosition(position);
      sparkSim.getRelativeEncoderSim().setVelocity(100.0 * position);
      sparkSim.setAppliedOutput(0.5);
      sparkSim.setBusVoltage(12.0);
      sparkSim.setMotorCurrent(3.0);
      double before = inputs.getTimestamp();
      SimHooks.stepTiming(0.02);

      assertTrue(inputs.isConnected());
      assertTrue(inputs.getTimestamp() > before, "Thread did not run");
      assertEquals(position, inputs.getPosition(), 1e-3);
      assertEquals(100.0 * position, inputs.getVelocity(), 1e-1);
      assertEquals(6.0, inputs.getAppliedVolts(), 0.05);
      assertEquals(3.0, inputs.getOutputCurrent(), 0.05);
      assertEquals(7.0, inputs.getAdditionalValue(0));
    }
  }

  @Test
  void tryUntilOkStopsAtFirstSuccess() {
    var attempts = new AtomicInteger();
    SparkUtil.sparkStickyFault = false;
    SparkUtil.tryUntilOk(
        spark, 5, () -> attempts.incrementAndGet() < 3 ? REVLibError.kTimeout : REVLibError.kOk);
    assertEquals(3, attempts.get());
    assertTrue(SparkUtil.sparkStickyFault);
  }
}
