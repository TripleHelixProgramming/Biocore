// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Modified work Copyright (c) 2025-2026 Triple Helix Robotics, FRC Team 2363
// https://github.com/TripleHelixProgramming
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.commands;

import static frc.robot.subsystems.drive.DriveConstants.*;
import static org.wpilib.units.Units.*;

import frc.robot.subsystems.drive.Drive;
import java.text.DecimalFormat;
import java.text.NumberFormat;
import java.util.LinkedList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.system.Timer;

public class DriveCommands {
  private static final double DEADBAND = 0.035;
  private static final double ANGLE_KP = 5.0;
  private static final double ANGLE_KD = 0.4;
  private static final double ANGLE_MAX_VELOCITY = 8.0;
  private static final double ANGLE_MAX_ACCELERATION = 20.0;
  private static final double FF_START_DELAY = 2.0; // Secs
  private static final double FF_RAMP_RATE = 0.1; // Volts/Sec
  private static final double WHEEL_RADIUS_MAX_VELOCITY = 0.25; // Rad/Sec
  private static final double WHEEL_RADIUS_RAMP_RATE = 0.05; // Rad/Sec^2

  /**
   * The direction the driver considers "forward" for field-relative controls, measured from the
   * direction their alliance faces. This is a pure UI concept — it affects only how joystick inputs
   * are interpreted, not the robot's pose estimate.
   */
  private static Rotation2d driverForwardOffset = Rotation2d.ZERO;

  /** Returns the field heading that the driver faces from their alliance wall. */
  private static Rotation2d getAllianceForward(boolean fieldRotated) {
    return fieldRotated ? Rotation2d.PI : Rotation2d.ZERO;
  }

  /**
   * Redefines the driver's "forward" to the robot's current heading.
   *
   * @param drive The drivetrain subsystem
   * @param fieldRotated Whether the field is rotated from the driver's perspective
   */
  public static void resetDriverForward(Drive drive, boolean fieldRotated) {
    driverForwardOffset = drive.getPose().getRotation().minus(getAllianceForward(fieldRotated));
  }

  /** Returns the heading to use for field-relative joystick conversion. */
  private static Rotation2d getDriverRelativeHeading(Drive drive, boolean fieldRotated) {
    Rotation2d driverForward = getAllianceForward(fieldRotated).plus(driverForwardOffset);
    return drive.getPose().getRotation().minus(driverForward);
  }

  private DriveCommands() {}

  private static Translation2d getLinearVelocityFromJoysticks(double x, double y) {
    // Apply deadband
    double linearMagnitude = MathUtil.applyDeadband(Math.hypot(x, y), DEADBAND);
    Rotation2d linearDirection = new Rotation2d(Math.atan2(y, x));

    // Square magnitude for more precise control
    linearMagnitude = linearMagnitude * linearMagnitude;

    // Return new linear velocity
    return new Pose2d(new Translation2d(), linearDirection)
        .transformBy(new Transform2d(linearMagnitude, 0.0, Rotation2d.ZERO))
        .getTranslation();
  }

  public static Command getStopCommand(Drive drive) {
    return Commands.runOnce(drive::stop, drive).withName("Stop Drive");
  }

  public static final Command getChassisAimingCommand(
      Drive drive, DoubleSupplier desaturationSupplier) {
    return DriveCommands.joystickDrive(
        drive, () -> 0, () -> 0, desaturationSupplier, () -> true, () -> false);
  }

  /**
   * Field relative drive command using two joysticks (controlling linear and angular velocities).
   */
  public static Command joystickDrive(
      Drive drive,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      DoubleSupplier omegaSupplier,
      BooleanSupplier fieldRelativeSupplier,
      BooleanSupplier fieldRotatedSupplier) {
    return Commands.run(
            () -> {
              // Get linear velocity
              Translation2d linearVelocity =
                  getLinearVelocityFromJoysticks(xSupplier.getAsDouble(), ySupplier.getAsDouble());

              // Apply rotation deadband
              double omega = MathUtil.applyDeadband(omegaSupplier.getAsDouble(), DEADBAND);

              // Square rotation value for more precise control
              omega = Math.copySign(omega * omega, omega);

              ChassisVelocities velocities =
                  new ChassisVelocities(
                      linearVelocity.getX() * drive.getMaxLinearVelocityMetersPerSec(),
                      linearVelocity.getY() * drive.getMaxLinearVelocityMetersPerSec(),
                      omega * drive.getMaxAngularVelocityRadPerSec());

              // Convert to field relative velocities
              if (fieldRelativeSupplier.getAsBoolean()) {
                velocities =
                    velocities.toRobotRelative(
                        getDriverRelativeHeading(drive, fieldRotatedSupplier.getAsBoolean()));
              }

              drive.runVelocity(velocities);
            },
            drive)
        .withName("Joystick Drive");
  }

  /**
   * Field relative drive command using two joysticks (controlling linear and angular velocities).
   */
  public static Command fieldRelativeJoystickDrive(
      Drive drive,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      DoubleSupplier omegaSupplier,
      BooleanSupplier fieldRotatedSupplier) {
    return Commands.run(
            () -> {
              // Get linear velocity
              Translation2d linearVelocity =
                  getLinearVelocityFromJoysticks(xSupplier.getAsDouble(), ySupplier.getAsDouble());

              // Apply rotation deadband
              double omega = MathUtil.applyDeadband(omegaSupplier.getAsDouble(), DEADBAND);

              // Square rotation value for more precise control
              omega = Math.copySign(omega * omega, omega);

              // Convert to field relative velocities & send command
              ChassisVelocities velocities =
                  new ChassisVelocities(
                      linearVelocity.getX() * drive.getMaxLinearVelocityMetersPerSec(),
                      linearVelocity.getY() * drive.getMaxLinearVelocityMetersPerSec(),
                      omega * drive.getMaxAngularVelocityRadPerSec());
              drive.runVelocity(
                  velocities.toRobotRelative(
                      getDriverRelativeHeading(drive, fieldRotatedSupplier.getAsBoolean())));
            },
            drive)
        .withName("Field Relative Joystick Drive");
  }

  /**
   * Robot relative drive command using two joysticks (controlling linear and angular velocities).
   */
  public static Command robotRelativeJoystickDrive(
      Drive drive,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      DoubleSupplier omegaSupplier) {
    return Commands.run(
            () -> {
              // Get linear velocity
              Translation2d linearVelocity =
                  getLinearVelocityFromJoysticks(xSupplier.getAsDouble(), ySupplier.getAsDouble());

              // Apply rotation deadband
              double omega = MathUtil.applyDeadband(omegaSupplier.getAsDouble(), DEADBAND);

              // Square rotation value for more precise control
              omega = Math.copySign(omega * omega, omega);

              ChassisVelocities velocities =
                  new ChassisVelocities(
                      linearVelocity.getX() * drive.getMaxLinearVelocityMetersPerSec(),
                      linearVelocity.getY() * drive.getMaxLinearVelocityMetersPerSec(),
                      omega * drive.getMaxAngularVelocityRadPerSec());
              drive.runVelocity(velocities);
            },
            drive)
        .withName("Robot Relative Joystick Drive");
  }

  /**
   * Field relative drive command using joystick for linear control and PID for angular control.
   * Possible use cases include snapping to an angle, aiming at a vision target, or controlling
   * absolute rotation with a joystick.
   */
  public static Command joystickDriveAtFixedOrientation(
      Drive drive,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      Supplier<Rotation2d> rotationSupplier,
      BooleanSupplier fieldRotatedSupplier) {

    // Create PID controller
    ProfiledPIDController angleController =
        new ProfiledPIDController(
            ANGLE_KP,
            0.0,
            ANGLE_KD,
            new TrapezoidProfile.Constraints(ANGLE_MAX_VELOCITY, ANGLE_MAX_ACCELERATION));
    angleController.enableContinuousInput(-Math.PI, Math.PI);

    // Construct command
    return Commands.run(
            () -> {
              // Get linear velocity
              Translation2d linearVelocity =
                  getLinearVelocityFromJoysticks(xSupplier.getAsDouble(), ySupplier.getAsDouble());

              // Calculate angular velocity
              double omega =
                  angleController.calculate(
                      drive.getPose().getRotation().getRadians(),
                      rotationSupplier.get().getRadians());

              // Convert to field relative velocities & send command
              ChassisVelocities velocities =
                  new ChassisVelocities(
                      linearVelocity.getX() * drive.getMaxLinearVelocityMetersPerSec(),
                      linearVelocity.getY() * drive.getMaxLinearVelocityMetersPerSec(),
                      omega);
              drive.runVelocity(
                  velocities.toRobotRelative(
                      getDriverRelativeHeading(drive, fieldRotatedSupplier.getAsBoolean())));
            },
            drive)
        .withName("Fixed Orientation Joystick Drive")

        // Reset PID controller when command starts
        .beforeStarting(() -> angleController.reset(drive.getPose().getRotation().getRadians()));
  }

  /** Field relative drive command that orients the robot in the direction of travel */
  public static Command joystickDrivePointedForward(
      Drive drive,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      BooleanSupplier fieldRotatedSupplier) {

    // Create PID controller
    ProfiledPIDController angleController =
        new ProfiledPIDController(
            ANGLE_KP,
            0.0,
            ANGLE_KD,
            new TrapezoidProfile.Constraints(ANGLE_MAX_VELOCITY, ANGLE_MAX_ACCELERATION));
    angleController.enableContinuousInput(-Math.PI, Math.PI);

    // Construct command
    return Commands.run(
            () -> {
              // Get linear velocity
              Translation2d linearVelocity =
                  getLinearVelocityFromJoysticks(xSupplier.getAsDouble(), ySupplier.getAsDouble());

              // Calculate angular velocity
              Rotation2d driverHeading =
                  getDriverRelativeHeading(drive, fieldRotatedSupplier.getAsBoolean());
              double omega =
                  angleController.calculate(
                      driverHeading.getRadians(),
                      linearVelocity.getAngle().orElse(Rotation2d.ZERO).getRadians());

              // Convert to field relative velocities & send command
              ChassisVelocities velocities =
                  new ChassisVelocities(
                      linearVelocity.getX() * drive.getMaxLinearVelocityMetersPerSec(),
                      linearVelocity.getY() * drive.getMaxLinearVelocityMetersPerSec(),
                      omega);
              drive.runVelocity(velocities.toRobotRelative(driverHeading));
            },
            drive)
        .withName("Forward Orientated Joystick Drive")

        // Reset PID controller when command starts
        .beforeStarting(
            () ->
                angleController.reset(
                    getDriverRelativeHeading(drive, fieldRotatedSupplier.getAsBoolean())
                        .getRadians()));
  }

  /**
   * Field relative drive command using joystick for linear control and PID for angular control.
   * Possible use cases include snapping to an angle, aiming at a vision target, or controlling
   * absolute rotation with a joystick.
   */
  public static Command pointAtTarget(
      Drive drive, Supplier<Rotation2d> yawErrorSupplier, BooleanSupplier fieldRotatedSupplier) {

    // Create PID controller
    ProfiledPIDController angleController =
        new ProfiledPIDController(
            ANGLE_KP,
            0.0,
            ANGLE_KD,
            new TrapezoidProfile.Constraints(ANGLE_MAX_VELOCITY, ANGLE_MAX_ACCELERATION));
    angleController.enableContinuousInput(-Math.PI, Math.PI);

    // Construct command
    return Commands.run(
            () -> {

              // Calculate angular velocity
              double omega = angleController.calculate(yawErrorSupplier.get().getRadians(), 0);

              // Convert to field relative velocities & send command
              ChassisVelocities velocities = new ChassisVelocities(0, 0, omega);
              drive.runVelocity(
                  velocities.toRobotRelative(
                      getDriverRelativeHeading(drive, fieldRotatedSupplier.getAsBoolean())));
            },
            drive)
        .withName("Point At Target")

        // Reset PID controller when command starts
        .beforeStarting(() -> angleController.reset(yawErrorSupplier.get().getRadians()));
  }

  /**
   * Measures the velocity feedforward constants for the drive motors.
   *
   * <p>This command should only be used in voltage control mode.
   */
  public static Command feedforwardCharacterization(Drive drive) {
    List<Double> velocitySamples = new LinkedList<>();
    List<Double> voltageSamples = new LinkedList<>();
    Timer timer = new Timer();

    return Commands.sequence(
        // Reset data
        Commands.runOnce(
            () -> {
              velocitySamples.clear();
              voltageSamples.clear();
            }),

        // Allow modules to orient
        Commands.run(
                () -> {
                  drive.runCharacterization(0.0);
                },
                drive)
            .withTimeout(FF_START_DELAY),

        // Start timer
        Commands.runOnce(timer::restart),

        // Accelerate and gather data
        Commands.run(
                () -> {
                  double voltage = timer.get() * FF_RAMP_RATE;
                  drive.runCharacterization(voltage);
                  velocitySamples.add(drive.getFFCharacterizationVelocity());
                  voltageSamples.add(voltage);
                },
                drive)

            // When cancelled, calculate and print results
            .finallyDo(
                () -> {
                  int n = velocitySamples.size();
                  double sumX = 0.0;
                  double sumY = 0.0;
                  double sumXY = 0.0;
                  double sumX2 = 0.0;
                  for (int i = 0; i < n; i++) {
                    sumX += velocitySamples.get(i);
                    sumY += voltageSamples.get(i);
                    sumXY += velocitySamples.get(i) * voltageSamples.get(i);
                    sumX2 += velocitySamples.get(i) * velocitySamples.get(i);
                  }

                  // Guard against division by zero: denominator is zero when all velocity
                  // samples are identical (no variation), which makes linear regression undefined
                  double denominator = n * sumX2 - sumX * sumX;
                  if (Math.abs(denominator) < 1e-6) {
                    System.out.println("********** Drive FF Characterization Results **********");
                    System.out.println("\tERROR: Insufficient velocity variation in samples.");
                    System.out.println("\tEnsure the robot accelerates during characterization.");
                    return;
                  }

                  double kS = (sumY * sumX2 - sumX * sumXY) / denominator;
                  double kV = (n * sumXY - sumX * sumY) / denominator;

                  NumberFormat formatter = new DecimalFormat("#0.00000");
                  System.out.println("********** Drive FF Characterization Results **********");
                  System.out.println("\tkS: " + formatter.format(kS));
                  System.out.println("\tkV: " + formatter.format(kV));
                }));
  }

  /** Measures the robot's wheel radius by spinning in a circle. */
  public static Command wheelRadiusCharacterization(Drive drive) {
    SlewRateLimiter limiter = new SlewRateLimiter(WHEEL_RADIUS_RAMP_RATE);
    WheelRadiusCharacterizationState state = new WheelRadiusCharacterizationState();

    return Commands.parallel(
        // Drive control sequence
        Commands.sequence(
            // Reset acceleration limiter
            Commands.runOnce(
                () -> {
                  limiter.reset(0.0);
                }),

            // Turn in place, accelerating up to full speed
            Commands.run(
                () -> {
                  double speed = limiter.calculate(WHEEL_RADIUS_MAX_VELOCITY);
                  drive.runVelocity(new ChassisVelocities(0.0, 0.0, speed));
                },
                drive)),

        // Measurement sequence
        Commands.sequence(
            // Wait for modules to fully orient before starting measurement
            Commands.waitTime(Seconds.of(1.0)),

            // Record starting measurement
            Commands.runOnce(
                () -> {
                  state.positions = drive.getWheelRadiusCharacterizationPositions();
                  state.lastAngle = drive.getRawGyroRotation();
                  state.gyroDelta = 0.0;
                }),

            // Update gyro delta
            Commands.run(
                    () -> {
                      var rotation = drive.getRawGyroRotation();
                      state.gyroDelta += Math.abs(rotation.minus(state.lastAngle).getRadians());
                      state.lastAngle = rotation;
                    })

                // When cancelled, calculate and print results
                .finallyDo(
                    () -> {
                      double[] positions = drive.getWheelRadiusCharacterizationPositions();
                      double wheelDelta = 0.0;
                      for (int i = 0; i < 4; i++) {
                        wheelDelta += Math.abs(positions[i] - state.positions[i]) / 4.0;
                      }

                      // Guard against division by zero: wheelDelta is zero if wheels didn't
                      // rotate, gyroDelta is zero if robot didn't turn. Either case produces
                      // invalid results (NaN or Infinity).
                      NumberFormat formatter = new DecimalFormat("#0.000");
                      System.out.println(
                          "********** Wheel Radius Characterization Results **********");

                      if (wheelDelta < 1e-6) {
                        System.out.println("\tERROR: Wheels did not rotate sufficiently.");
                        System.out.println(
                            "\tEnsure the robot spins in place during characterization.");
                        return;
                      }
                      if (state.gyroDelta < 1e-6) {
                        System.out.println("\tERROR: Robot did not rotate sufficiently.");
                        System.out.println(
                            "\tCheck gyro connection and ensure robot spins freely.");
                        return;
                      }

                      double WHEEL_RADIUS =
                          (state.gyroDelta * DRIVE_BASE_RADIUS.in(Meters)) / wheelDelta;

                      System.out.println(
                          "\tWheel Delta: " + formatter.format(wheelDelta) + " radians");
                      System.out.println(
                          "\tGyro Delta: " + formatter.format(state.gyroDelta) + " radians");
                      System.out.println(
                          "\tWheel Radius: "
                              + formatter.format(WHEEL_RADIUS)
                              + " meters, "
                              + formatter.format(UnitConversions.metersToInches(WHEEL_RADIUS))
                              + " inches");
                    })));
  }

  private static class WheelRadiusCharacterizationState {
    double[] positions = new double[4];
    Rotation2d lastAngle = Rotation2d.ZERO;
    double gyroDelta = 0.0;
  }
}
