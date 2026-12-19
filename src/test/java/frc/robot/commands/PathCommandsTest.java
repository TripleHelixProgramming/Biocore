// Copyright (c) 2025-2026 Triple Helix Robotics, FRC Team 2363
// https://github.com/TripleHelixProgramming
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.Meters;

import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.ModuleIOSimWPI;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/** Runs each path command on the simulated drivetrain and checks where the robot stops. */
class PathCommandsTest {
  private static final double LOOP_PERIOD_SECS = 0.02;
  private static final double TIMEOUT_SECS = 10.0;
  private static final Pose2d START = new Pose2d(1.0, 1.0, Rotation2d.fromDegrees(30));

  private static Drive drive;

  @BeforeAll
  static void setUpDrive() {
    HAL.initialize();
    SimHooks.pauseTiming();
    drive =
        new Drive(
            new GyroIO() {},
            new ModuleIOSimWPI(DriveConstants.FRONT_LEFT),
            new ModuleIOSimWPI(DriveConstants.FRONT_RIGHT),
            new ModuleIOSimWPI(DriveConstants.BACK_LEFT),
            new ModuleIOSimWPI(DriveConstants.BACK_RIGHT));
  }

  @BeforeEach
  void returnToStart() {
    setEnabled(false);
    step(1.0); // let the modules coast to a stop
    drive.setPose(START);
    setEnabled(true);
  }

  @AfterAll
  static void tearDown() {
    setEnabled(false);
    CommandScheduler.getInstance().cancelAll();
    SimHooks.resumeTiming();
  }

  @Test
  void goToTargetPoseStopsAtTheTarget() {
    var target = new Pose2d(3.0, 2.0, Rotation2d.fromDegrees(90));
    run(PathCommands.goToTargetPose(drive, target));
    assertStopsAt(target);
  }

  @Test
  void dockToTargetPointStopsFacingAlongTheApproach() {
    run(PathCommands.dockToTargetPoint(drive, new Translation2d(1.0, 3.0), Meters.of(0.5)));
    assertStopsAt(new Pose2d(1.0, 3.0, Rotation2d.fromDegrees(90)));
  }

  @Test
  void dockToTargetPoseLinesUpBehindTheTarget() {
    var target = new Pose2d(3.0, 2.0, Rotation2d.ZERO);
    double lineUpMissMeters =
        run(
            PathCommands.dockToTargetPose(drive, target, Meters.of(1.0)),
            new Translation2d(2.0, 2.0));
    assertStopsAt(target);
    assertTrue(lineUpMissMeters < 0.1, "Missed the line-up point by " + lineUpMissMeters + " m");
  }

  @Test
  void advanceForwardDrivesAlongTheHeading() {
    run(PathCommands.advanceForward(drive, Meters.of(1.0)));
    assertStopsAt(
        new Pose2d(
            START.getTranslation().plus(new Translation2d(1.0, START.getRotation())),
            START.getRotation()));
  }

  private static void run(Command command) {
    run(command, START.getTranslation());
  }

  /**
   * Runs the command until it finishes, and returns how close the robot came to the given point.
   */
  private static double run(Command command, Translation2d point) {
    CommandScheduler.getInstance().schedule(command);
    double closest = Double.POSITIVE_INFINITY;
    double elapsed = 0.0;
    do {
      step(LOOP_PERIOD_SECS);
      closest = Math.min(closest, drive.getPose().getTranslation().getDistance(point));
      elapsed += LOOP_PERIOD_SECS;
    } while (command.isScheduled() && elapsed < TIMEOUT_SECS);
    assertFalse(command.isScheduled(), "Command did not finish");
    return closest;
  }

  private static void assertStopsAt(Pose2d expected) {
    Pose2d end = drive.getPose();
    double errorMeters = end.getTranslation().getDistance(expected.getTranslation());
    double errorDegrees = end.getRotation().minus(expected.getRotation()).getDegrees();
    System.out.printf("Ended %.4f m and %.3f deg from the target%n", errorMeters, errorDegrees);
    assertTrue(errorMeters < 0.05, "Ended " + errorMeters + " m from the target");
    assertTrue(Math.abs(errorDegrees) < 2.0, "Ended " + errorDegrees + " deg from the target");
  }

  private static void setEnabled(boolean enabled) {
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
  }

  private static void step(double seconds) {
    for (double t = 0; t < seconds - 1e-9; t += LOOP_PERIOD_SECS) {
      SimHooks.stepTiming(LOOP_PERIOD_SECS);
      DriverStationSim.notifyNewData();
      DriverStationBackend.refreshData();
      CommandScheduler.getInstance().run();
    }
  }
}
