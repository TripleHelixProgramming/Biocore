// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Modified work Copyright (c) 2025-2026 Triple Helix Robotics, FRC Team 2363
// https://github.com/TripleHelixProgramming
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.drive;

import static frc.robot.subsystems.drive.DriveConstants.*;
import static org.wpilib.units.Units.*;

import choreo.trajectory.SwerveSample;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.PathPlannerLogging;
import frc.lib.RobotMode;
import frc.robot.Constants;
import frc.robot.Constants.FeatureFlags;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.Trigger;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.networktables.BooleanPublisher;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.util.Alert;

public class Drive extends SubsystemBase {
  static final double ODOMETRY_FREQUENCY =
      DRIVETRAIN_CONSTANTS.Network.isNetworkFD() ? 250.0 : 100.0;

  protected static final Lock ODOMETRY_LOCK = new ReentrantLock();
  private final GyroIO gyroIO;
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private final Module[] modules = new Module[4]; // FL, FR, BL, BR
  private final SysIdRoutine sysId;
  private final Alert gyroDisconnectedAlert =
      new Alert(
          "Drive/gyroDisconnected",
          "Disconnected gyro, using kinematics as fallback.",
          Alert.Level.HIGH);

  private final BooleanPublisher alignEncodersPub;

  private SwerveDriveKinematics kinematics = new SwerveDriveKinematics(MODULE_TRANSLATIONS);
  private Rotation2d rawGyroRotation = Rotation2d.ZERO;
  private SwerveModulePosition[] lastModulePositions = // For delta tracking
      new SwerveModulePosition[] {
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition()
      };
  private SwerveDrivePoseEstimator visionPose =
      new SwerveDrivePoseEstimator(kinematics, rawGyroRotation, lastModulePositions, new Pose2d());
  private boolean firstVisionEstimate = true;
  private boolean poseInitialized = false;

  private static final ChassisVelocities ZERO_VELOCITIES = new ChassisVelocities();
  private static final Translation2d[] NO_MODULE_FORCES = {
    Translation2d.ZERO, Translation2d.ZERO, Translation2d.ZERO, Translation2d.ZERO
  };
  // For each module (FL, FR, BL, BR), its index in Choreo's module order (FL, BL, BR, FR)
  private static final int[] CHOREO_MODULE_INDEX = {0, 3, 1, 2};
  private final SwerveModuleVelocity[] emptyModuleStates = new SwerveModuleVelocity[] {};
  // Pre-allocated for getModuleStates()/getModulePositions() to avoid array allocation each call
  private final SwerveModuleVelocity[] measuredStates = new SwerveModuleVelocity[4];
  private final SwerveModulePosition[] measuredPositions = new SwerveModulePosition[4];
  private SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
  // Pre-allocated to avoid allocations in odometry loop - fields are mutated in place
  private final SwerveModulePosition[] moduleDeltas =
      new SwerveModulePosition[] {
        new SwerveModulePosition(), new SwerveModulePosition(),
        new SwerveModulePosition(), new SwerveModulePosition()
      };

  // PathPlanner trajectory logging (stored each loop for AKit compatibility)
  private Pose2d[] lastTrajectory = new Pose2d[0];

  private double totalDistanceTraveledMeters = 0.0;

  // PID controllers for following Choreo trajectories
  private final PIDController xController = new PIDController(TRAJECTORY_TRANSLATION_KP, 0.0, 0.0);
  private final PIDController yController = new PIDController(TRAJECTORY_TRANSLATION_KP, 0.0, 0.0);
  private final PIDController headingController =
      new PIDController(TRAJECTORY_ROTATION_KP, 0.0, 0.0);

  public Drive(
      GyroIO gyroIO,
      ModuleIO flModuleIO,
      ModuleIO frModuleIO,
      ModuleIO blModuleIO,
      ModuleIO brModuleIO) {
    this.gyroIO = gyroIO;
    modules[0] = new Module(flModuleIO, "FrontLeft");
    modules[1] = new Module(frModuleIO, "FrontRight");
    modules[2] = new Module(blModuleIO, "BackLeft");
    modules[3] = new Module(brModuleIO, "BackRight");

    // Usage reporting for swerve template
    // TODO: update instance string to match the official 2027 AKit template when released.
    HAL.reportUsage("RobotDrive", "SwerveAdvantageKit");

    // Start odometry thread
    PhoenixOdometryThread.getInstance().start();

    // Configure AutoBuilder for PathPlanner. Red and blue paths are drawn separately, so
    // PathPlanner never flips them by alliance.
    AutoBuilder.configure(
        this::getPose,
        this::setPose,
        this::getRobotRelativeChassisVelocities,
        (velocities, feedforwards) ->
            runVelocity(
                velocities,
                FeatureFlags.TRAJECTORY_FORCE_FF ? moduleForces(feedforwards) : NO_MODULE_FORCES),
        new PPHolonomicDriveController(
            new PIDConstants(TRAJECTORY_TRANSLATION_KP, 0.0, 0.0),
            new PIDConstants(TRAJECTORY_ROTATION_KP, 0.0, 0.0)),
        PP_CONFIG,
        () -> false,
        this);
    Pathfinding.setPathfinder(new LocalADStarAK());
    PathPlannerLogging.setLogActivePathCallback(
        (activePath) -> {
          if (!activePath.isEmpty()) lastTrajectory = activePath.toArray(new Pose2d[0]);
        });

    // Configure SysId
    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null,
                null,
                null,
                (state) -> Logger.recordOutput("Drive/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism(
                (voltage) -> runCharacterization(voltage.in(Volts)), null, this));

    headingController.enableContinuousInput(-Math.PI, Math.PI);

    var alignEncodersTopic =
        NetworkTableInstance.getDefault().getTable("Triggers").getBooleanTopic("Align Encoders");
    var alignEncodersSub = alignEncodersTopic.subscribe(false);
    alignEncodersPub = alignEncodersTopic.publish();
    alignEncodersPub.set(false);
    new Trigger(alignEncodersSub::get)
        .onTrue(Commands.runOnce(this::zeroAbsoluteEncoders, this).ignoringDisable(true));
  }

  @Override
  public void periodic() {
    long startNanos = FeatureFlags.PROFILING_ENABLED ? System.nanoTime() : 0;

    ODOMETRY_LOCK.lock(); // Prevents odometry updates while reading data
    long t1 = FeatureFlags.PROFILING_ENABLED ? System.nanoTime() : 0;
    gyroIO.updateInputs(gyroInputs);
    long t2 = FeatureFlags.PROFILING_ENABLED ? System.nanoTime() : 0;
    Logger.processInputs("Drive/Gyro", gyroInputs);
    long t3 = FeatureFlags.PROFILING_ENABLED ? System.nanoTime() : 0;
    for (var module : modules) {
      module.periodic();
    }
    long t4 = FeatureFlags.PROFILING_ENABLED ? System.nanoTime() : 0;
    ODOMETRY_LOCK.unlock();

    // Stop moving when disabled
    if (RobotState.isDisabled()) {
      for (var module : modules) {
        module.stop();
      }
    }

    // Log empty setpoint states when disabled
    if (RobotState.isDisabled()) {
      Logger.recordOutput("SwerveStates/Setpoints", emptyModuleStates);
      Logger.recordOutput("SwerveStates/SetpointsOptimized", emptyModuleStates);
    }
    long t5 = FeatureFlags.PROFILING_ENABLED ? System.nanoTime() : 0;

    // Update odometry
    double[] sampleTimestamps =
        modules[0].getOdometryTimestamps(); // All signals are sampled together
    int sampleCount = sampleTimestamps.length;
    Logger.recordOutput("Drive/sampleCount", sampleCount);
    for (int i = 0; i < sampleCount; i++) {
      // Read wheel positions and deltas from each module
      for (int moduleIndex = 0; moduleIndex < 4; moduleIndex++) {
        modulePositions[moduleIndex] = modules[moduleIndex].getOdometryPositions()[i];
        // Mutate pre-allocated delta objects to avoid allocations
        moduleDeltas[moduleIndex].distance =
            modulePositions[moduleIndex].distance - lastModulePositions[moduleIndex].distance;
        moduleDeltas[moduleIndex].angle = modulePositions[moduleIndex].angle;
        lastModulePositions[moduleIndex] = modulePositions[moduleIndex];
      }

      Twist2d centerTwist = kinematics.toTwist2d(moduleDeltas);
      totalDistanceTraveledMeters += Math.hypot(centerTwist.dx, centerTwist.dy);

      // Update gyro angle
      if (gyroInputs.connected) {
        // Use the real gyro angle
        rawGyroRotation = gyroInputs.odometryYawPositions[i];
      } else {
        // Use the angle delta from the kinematics and module deltas
        rawGyroRotation = rawGyroRotation.plus(new Rotation2d(centerTwist.dtheta));
      }

      // Apply update
      visionPose.updateWithTime(sampleTimestamps[i], rawGyroRotation, modulePositions);
    }
    long t6 = FeatureFlags.PROFILING_ENABLED ? System.nanoTime() : 0;

    // Update gyro alert
    boolean gyroDisconnected = !gyroInputs.connected && Constants.currentMode != RobotMode.SIM;
    gyroDisconnectedAlert.set(gyroDisconnected);
    Logger.recordOutput("Faults/Drive/GyroDisconnected", gyroDisconnected);

    // Log PathPlanner trajectory (stored by callback, recorded here for AKit compatibility)
    Logger.recordOutput("Odometry/Trajectory", lastTrajectory);

    // Profiling output
    if (FeatureFlags.PROFILING_ENABLED) {
      long totalMs = (t6 - startNanos) / 1_000_000;
      if (totalMs > 5) {
        System.out.println(
            "[Drive] lock="
                + (t1 - startNanos) / 1_000_000
                + "ms gyroUpdate="
                + (t2 - t1) / 1_000_000
                + "ms gyroLog="
                + (t3 - t2) / 1_000_000
                + "ms modules="
                + (t4 - t3) / 1_000_000
                + "ms disabled="
                + (t5 - t4) / 1_000_000
                + "ms odometry="
                + (t6 - t5) / 1_000_000
                + "ms total="
                + totalMs
                + "ms");
      }
    }
  }

  /**
   * Runs the drive at the desired velocity.
   *
   * @param velocities Velocities in meters/sec
   */
  public void runVelocity(ChassisVelocities velocities) {
    runVelocity(velocities, NO_MODULE_FORCES);
  }

  /**
   * Runs the drive at the desired velocity, adding a feedforward for the force each module must
   * apply.
   *
   * @param velocities Velocities in meters/sec
   * @param moduleForcesNewtons Robot-relative force at each module (FL, FR, BL, BR), in newtons
   */
  public void runVelocity(ChassisVelocities velocities, Translation2d[] moduleForcesNewtons) {

    // 1️: Convert continuous velocities to module states
    SwerveModuleVelocity[] states = kinematics.toSwerveModuleVelocities(velocities);

    // Log unoptimized setpoints
    Logger.recordOutput("SwerveChassisVelocities/Setpoints", velocities);
    Logger.recordOutput("SwerveStates/Setpoints", states);

    // 2: Desaturate (apply wheel limits FIRST)
    states =
        SwerveDriveKinematics.desaturateWheelVelocities(
            states, DRIVETRAIN_SPEED_LIMIT.in(MetersPerSecond));

    // 3: Reconstruct the ACTUAL chassis velocities after limiting
    ChassisVelocities limitedVelocities = kinematics.toChassisVelocities(states);

    // 4: Now discretize the LIMITED velocities
    ChassisVelocities discreteVelocities = limitedVelocities.discretize(0.02);

    // 5: Convert discretized velocities back to module states
    SwerveModuleVelocity[] finalStates = kinematics.toSwerveModuleVelocities(discreteVelocities);

    // (Optional but usually unnecessary)
    // desaturate again for safety
    finalStates =
        SwerveDriveKinematics.desaturateWheelVelocities(
            finalStates, DRIVETRAIN_SPEED_LIMIT.in(MetersPerSecond));

    // 6: Send to modules
    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(finalStates[i], moduleForcesNewtons[i]);
    }

    // Log optimized setpoints (runSetpoint mutates each state)
    Logger.recordOutput("SwerveStates/SetpointsOptimized", finalStates);
  }

  public void followTrajectory(SwerveSample sample) {
    // Get the current pose of the robot
    Pose2d pose = getPose();
    Logger.recordOutput("Drive/TrajectorySetpoint", sample.getPose());

    // Generate the next velocities for the robot
    ChassisVelocities velocities =
        new ChassisVelocities(
            sample.vx + xController.calculate(pose.getX(), sample.x),
            sample.vy + yController.calculate(pose.getY(), sample.y),
            sample.omega
                + headingController.calculate(pose.getRotation().getRadians(), sample.heading));

    // Apply the generated velocities
    runVelocity(
        velocities.toRobotRelative(pose.getRotation()),
        FeatureFlags.TRAJECTORY_FORCE_FF
            ? robotRelativeModuleForces(sample, pose.getRotation())
            : NO_MODULE_FORCES);
  }

  /**
   * Returns the force at each module (FL, FR, BL, BR) in a trajectory sample, rotated into the
   * robot frame. Choreo stores the forces in the field frame and orders the modules FL, BL, BR, FR
   * (module_translations in Choreo's src-core/src/spec/project.rs), not FL, FR, BL, BR as the
   * ChoreoLib javadoc says (SleipnirGroup/Choreo#1525).
   */
  static Translation2d[] robotRelativeModuleForces(SwerveSample sample, Rotation2d heading) {
    Translation2d[] forces = new Translation2d[4];
    for (int i = 0; i < 4; i++) {
      int choreoIndex = CHOREO_MODULE_INDEX[i];
      forces[i] =
          new Translation2d(
                  sample.moduleForcesX()[choreoIndex], sample.moduleForcesY()[choreoIndex])
              .rotateBy(heading.unaryMinus());
    }
    return forces;
  }

  /**
   * Returns the force at each module (FL, FR, BL, BR) in a PathPlanner feedforward. PathPlanner
   * computes the forces in the robot frame and orders the modules as RobotConfig's module locations
   * (MODULE_TRANSLATIONS in PP_CONFIG), so they need no rotation or remapping.
   */
  static Translation2d[] moduleForces(DriveFeedforwards feedforwards) {
    Translation2d[] forces = new Translation2d[4];
    for (int i = 0; i < 4; i++) {
      forces[i] =
          new Translation2d(
              feedforwards.robotRelativeForcesXNewtons()[i],
              feedforwards.robotRelativeForcesYNewtons()[i]);
    }
    return forces;
  }

  /** Runs the drive in a straight line with the specified drive output. */
  public void runCharacterization(double output) {
    for (int i = 0; i < 4; i++) {
      modules[i].runCharacterization(output);
    }
  }

  /** Stops the drive. */
  public void stop() {
    runVelocity(ZERO_VELOCITIES);
  }

  /**
   * Stops the drive and turns the modules to an X arrangement to resist movement. The modules will
   * return to their normal orientations the next time a nonzero velocity is requested.
   */
  public void stopWithX() {
    Rotation2d[] headings = new Rotation2d[4];
    for (int i = 0; i < 4; i++) {
      headings[i] = MODULE_TRANSLATIONS[i].getAngle().orElse(Rotation2d.ZERO);
    }
    kinematics.resetHeadings(headings);
    stop();
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0))
        .withTimeout(1.0)
        .andThen(sysId.quasistatic(direction));
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0)).withTimeout(1.0).andThen(sysId.dynamic(direction));
  }

  /** Returns the module states (turn angles and drive velocities) for all of the modules. */
  @AutoLogOutput(key = "SwerveStates/Measured")
  private SwerveModuleVelocity[] getModuleStates() {
    for (int i = 0; i < 4; i++) {
      measuredStates[i] = modules[i].getState();
    }
    return measuredStates;
  }

  /** Returns the module positions (turn angles and drive positions) for all of the modules. */
  private SwerveModulePosition[] getModulePositions() {
    for (int i = 0; i < 4; i++) {
      measuredPositions[i] = modules[i].getPosition();
    }
    return measuredPositions;
  }

  /**
   * Returns the measured robot-relative chassis velocities, from the latest module velocity inputs.
   */
  @AutoLogOutput(key = "SwerveChassisVelocities/Measured")
  public ChassisVelocities getRobotRelativeChassisVelocities() {
    return kinematics.toChassisVelocities(getModuleStates());
  }

  /** Returns the position of each module in radians. */
  public double[] getWheelRadiusCharacterizationPositions() {
    double[] values = new double[4];
    for (int i = 0; i < 4; i++) {
      values[i] = modules[i].getWheelRadiusCharacterizationPosition();
    }
    return values;
  }

  /** Returns the average velocity of the modules in rad/sec. */
  public double getFFCharacterizationVelocity() {
    double output = 0.0;
    for (int i = 0; i < 4; i++) {
      output += modules[i].getFFCharacterizationVelocity() / 4.0;
    }
    return output;
  }

  /** Returns the current vision pose. */
  @AutoLogOutput(key = "Drive/Pose")
  public Pose2d getPose() {
    return visionPose.getEstimatedPosition();
  }

  /**
   * Returns the field-relative heading for vision yaw validation, or null if the pose has not yet
   * been initialized by vision or an auto routine. Returning null causes the yawConsistency test to
   * be skipped, avoiding false rejections before the heading has field-relative meaning.
   */
  public Rotation2d getFieldRelativeHeading() {
    return poseInitialized ? getPose().getRotation() : null;
  }

  public Rotation2d getRawGyroRotation() {
    return rawGyroRotation;
  }

  /** Resets the pose estimator to the given pose. */
  public void setPose(Pose2d pose) {
    visionPose.resetPosition(rawGyroRotation, getModulePositions(), pose);
    poseInitialized = true;
  }

  /** Adds a new timestamped vision measurement. */
  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    // Initialize pose from the first vision estimate while disabled
    if (firstVisionEstimate && RobotState.isDisabled()) {
      setPose(visionRobotPoseMeters);
      firstVisionEstimate = false;
    }

    visionPose.addVisionMeasurement(
        visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
  }

  /** Returns the maximum linear velocity in meters per sec. */
  public double getMaxLinearVelocityMetersPerSec() {
    return MAX_CHASSIS_VELOCITY.in(MetersPerSecond);
  }

  /** Returns the maximum angular velocity in radians per sec. */
  public double getMaxAngularVelocityRadPerSec() {
    return MAX_CHASSIS_ANGULAR_VELOCITY.in(RadiansPerSecond);
  }

  /** Returns the total supply current draw across all modules for battery simulation. */
  public double getSimCurrentDrawAmps() {
    double total = 0.0;
    for (var module : modules) {
      total += module.getSimCurrentDrawAmps();
    }
    return total;
  }

  public double getTotalDistanceTraveledMeters() {
    return totalDistanceTraveledMeters;
  }

  public void zeroAbsoluteEncoders() {
    for (var module : modules) {
      module.setTurnZero();
    }
    alignEncodersPub.set(false);
  }
}
