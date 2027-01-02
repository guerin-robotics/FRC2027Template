// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.vision;

import static frc.robot.subsystems.vision.VisionConstants.*;

import frc.lib.util.FieldConstants;
import frc.lib.util.LoggedTracer;
import frc.robot.RobotState;
import frc.robot.subsystems.vision.io.VisionIO;
import frc.robot.subsystems.vision.io.VisionIO.PoseObservationType;
import frc.robot.subsystems.vision.io.VisionIOInputsAutoLogged;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.util.Alert;

/**
 * Vision subsystem that processes AprilTag observations from multiple cameras and feeds validated
 * pose estimates into the drivetrain's pose estimator.
 *
 * <p><b>Change log (2026-03-20):</b> Added three new rejection filters
 *
 * <ul>
 *   <li><b>Average tag distance filter</b> — observations where all tags are farther than {@link
 *       VisionConstants#maxDistanceMeters} are rejected because pixel errors grow with distance.
 *   <li><b>Angular velocity filter</b> — all observations are rejected when the robot is spinning
 *       faster than {@link VisionConstants#maxAngularVelocityRadPerSec} because motion blur and
 *       timestamp misalignment degrade accuracy.
 *   <li><b>Pitch/roll filter</b> — estimated poses with pitch or roll larger than {@link
 *       VisionConstants#maxPitchRollRadians} are rejected because a robot on flat carpet should
 *       never be significantly tilted; large tilt means the solve is wrong.
 * </ul>
 *
 * <p><b>Change log (2026-07-05):</b> Added single-tag distance filter — single-tag observations
 * farther than {@link VisionConstants#maxSingleTagDistanceMeters} are rejected. Match-log analysis
 * (State q30/e3, Worlds q2) showed every accepted pose that was 2.5–9.6 m wrong came from a
 * single-tag solve at ≥ 3.8 m, some with near-zero ambiguity, so the ambiguity filter alone cannot
 * catch them. Multi-tag observations keep the looser {@link VisionConstants#maxDistanceMeters}.
 */
public class Vision implements AutoCloseable {
  private final VisionConsumer consumer;
  private final VisionIO[] io;
  private final VisionIOInputsAutoLogged[] inputs;
  private final Alert[] disconnectedAlerts;

  public Vision(VisionConsumer consumer, VisionIO... io) {
    this.consumer = consumer;
    this.io = io;

    // Initialize inputs
    this.inputs = new VisionIOInputsAutoLogged[io.length];
    for (int i = 0; i < inputs.length; i++) {
      inputs[i] = new VisionIOInputsAutoLogged();
    }

    // Initialize disconnected alerts
    this.disconnectedAlerts = new Alert[io.length];
    for (int i = 0; i < inputs.length; i++) {
      disconnectedAlerts[i] =
          new Alert(
              "Vision camera " + Integer.toString(i) + " is disconnected.",
              "Vision camera " + Integer.toString(i) + " is disconnected.",
              Alert.Level.MEDIUM);
    }
  }

  /**
   * Releases the disconnected alerts. 2027 alert ids are unique per process, so a second {@code
   * Vision} cannot be built until the first is closed. The robot builds one and never closes it;
   * tests build many.
   */
  @Override
  public void close() {
    for (Alert alert : disconnectedAlerts) {
      alert.close();
    }
  }

  /**
   * Returns the X angle to the best target, which can be used for simple servoing with vision.
   *
   * @param cameraIndex The index of the camera to use.
   */
  public Rotation2d getTargetX(int cameraIndex) {
    return inputs[cameraIndex].latestTargetObservation.tx();
  }

  /** Number of cameras wired into this subsystem. */
  public int getCameraCount() {
    return io.length;
  }

  /**
   * True when the given camera is connected. Register these with {@code FaultMonitor} so a camera
   * dying mid-event is visible in the pit — in 2026 one died after q13 and nobody noticed.
   *
   * @param cameraIndex The index of the camera to check.
   */
  public boolean isCameraConnected(int cameraIndex) {
    return inputs[cameraIndex].connected;
  }

  /**
   * True when this camera reports its own calibration. A connected but uncalibrated PhotonVision
   * camera contributes nothing and raises no error, so this is worth a registered fault. A
   * Systemcore USB camera still works on Limelight's default calibration, but is less accurate.
   *
   * @param cameraIndex The index of the camera to check.
   */
  public boolean isCameraCalibrated(int cameraIndex) {
    return inputs[cameraIndex].hasCalibration;
  }

  /**
   * Reads camera inputs and fuses accepted poses. Not a V3 {@code Mechanism} and not scheduled:
   * {@code RobotContainer.periodic()} must call this every loop, before the scheduler runs, or
   * {@code Logger.processInputs()} never executes and replay silently breaks.
   */
  public void periodic() {
    for (int i = 0; i < io.length; i++) {
      io[i].updateInputs(inputs[i]);
      Logger.processInputs("Vision/Camera" + Integer.toString(i), inputs[i]);
    }

    // --- Angular velocity pre-filter ---
    // If the robot is spinning fast, vision estimates are unreliable due to
    // motion blur and timestamp misalignment. Reject ALL observations this cycle.
    boolean robotSpinningTooFast =
        Math.abs(RobotState.getInstance().getFieldRelativeVelocity().omega)
            > maxAngularVelocityRadPerSec;

    Pose3d robotPose = new Pose3d(RobotState.getInstance().getEstimatedPose());

    // Initialize logging values — ArrayList is faster than LinkedList for iteration and toArray()
    List<Pose3d> allTagPoses = new ArrayList<>();
    List<Pose3d> allRobotPoses = new ArrayList<>();
    List<Pose3d> allRobotPosesAccepted = new ArrayList<>();
    List<Pose3d> allRobotPosesRejected = new ArrayList<>();

    // Loop over cameras
    for (int cameraIndex = 0; cameraIndex < io.length; cameraIndex++) {
      // Update disconnected alert
      disconnectedAlerts[cameraIndex].set(!inputs[cameraIndex].connected);

      // Initialize logging values — ArrayList is faster than LinkedList for iteration and toArray()
      List<Pose3d> tagPoses = new ArrayList<>(inputs[cameraIndex].tagIds.length);
      List<Pose3d> robotPoses = new ArrayList<>(inputs[cameraIndex].poseObservations.length);
      List<Pose3d> robotPosesAccepted =
          new ArrayList<>(inputs[cameraIndex].poseObservations.length);
      List<Pose3d> robotPosesRejected = new ArrayList<>();
      List<String> rejectionReasons = new ArrayList<>();

      // Add tag poses
      for (int tagId : inputs[cameraIndex].tagIds) {
        var tagPose = aprilTagLayout.getTagPose(tagId);
        if (tagPose.isPresent()) {
          tagPoses.add(tagPose.get());
        }
      }

      // Latest per-camera debug values for logging (last observation processed wins)
      String lastRejectionReason = "";
      double lastAmbiguity = 0.0;
      double lastAverageTagDistance = 0.0;
      int lastTagCount = 0;
      double lastLinearStdDev = 0.0;
      double lastAngularStdDev = 0.0;

      // Loop over pose observations
      for (var observation : inputs[cameraIndex].poseObservations) {

        // Extract pitch and roll from the estimated pose rotation
        double pitch = Math.abs(observation.pose().getRotation().getY());
        double roll = Math.abs(observation.pose().getRotation().getX());

        // Determine rejection reason ("" = accepted). Checked in priority order.
        String rejectionReason = "";
        if (robotSpinningTooFast) {
          rejectionReason = "AngularVelocityTooHigh"; // Vision unreliable while spinning
        } else if (observation.tagCount() == 0) {
          rejectionReason = "NoTags"; // Must have at least one tag
        } else if (observation.timestamp() <= 0.0) {
          rejectionReason = "InvalidTimestamp"; // Timestamp must be positive
        } else if (observation.tagCount() == 1 && observation.ambiguity() > maxAmbiguity) {
          rejectionReason = "HighAmbiguity"; // Single-tag solve picked between two solutions
        } else if (observation.pose().getZ() < -floorError) {
          rejectionReason = "BelowFloor"; // Robot cannot be below the floor
        } else if (observation.pose().getZ() > maxZError) {
          rejectionReason = "ZTooHigh"; // Must have realistic Z coordinate
        } else if (observation.averageTagDistance() > maxDistanceMeters) {
          rejectionReason = "TagsTooFar"; // Pose error grows with distance
        } else if (observation.tagCount() == 1
            && observation.averageTagDistance() > maxSingleTagDistanceMeters) {
          rejectionReason = "SingleTagTooFar"; // Far single-tag solves can flip PnP solutions
        } else if (pitch > maxPitchRollRadians || roll > maxPitchRollRadians) {
          rejectionReason = "PitchRollTooLarge"; // Robot is on flat ground — solve is wrong
        } else if (Math.abs(observation.pose().getX()) > FieldConstants.halfLength
            || Math.abs(observation.pose().getY()) > FieldConstants.halfWidth) {
          rejectionReason = "OutsideField"; // Must be within the field boundaries
        }
        boolean rejectPose = !rejectionReason.isEmpty();

        lastRejectionReason = rejectionReason;
        lastAmbiguity = observation.ambiguity();
        lastAverageTagDistance = observation.averageTagDistance();
        lastTagCount = observation.tagCount();

        // Add pose to log
        robotPoses.add(observation.pose());
        if (rejectPose) {
          robotPosesRejected.add(observation.pose());
          rejectionReasons.add(rejectionReason);
          continue;
        }
        robotPosesAccepted.add(observation.pose());

        // Calculate standard deviations
        double stdDevFactor =
            Math.pow(observation.averageTagDistance(), 2.0) / observation.tagCount();
        double linearStdDev = linearStdDevBaseline * stdDevFactor;
        double angularStdDev = angularStdDevBaseline * stdDevFactor;
        if (observation.type() == PoseObservationType.MEGATAG_2) {
          linearStdDev *= linearStdDevMegatag2Factor;
          angularStdDev *= angularStdDevMegatag2Factor;
        }
        if (observation.tagCount() == 1) {
          linearStdDev *= singleTagStdDevMultiplier;
          angularStdDev *= singleTagStdDevMultiplier;
        }
        if (cameraIndex < cameraStdDevFactors.length) {
          linearStdDev *= cameraStdDevFactors[cameraIndex];
          angularStdDev *= cameraStdDevFactors[cameraIndex];
        }
        lastLinearStdDev = linearStdDev;
        lastAngularStdDev = angularStdDev;

        // Send vision observation
        consumer.accept(
            observation.pose().toPose2d(),
            observation.timestamp(),
            VecBuilder.fill(linearStdDev, linearStdDev, angularStdDev));
      }

      // Log camera metadata
      String cameraKey = "Vision/Camera" + Integer.toString(cameraIndex);
      if (cameraIndex < robotToCameras.length) {
        Logger.recordOutput(
            cameraKey + "/CameraPose", robotPose.transformBy(robotToCameras[cameraIndex]));
      }
      Logger.recordOutput(cameraKey + "/TagPoses", tagPoses.toArray(new Pose3d[0]));
      Logger.recordOutput(cameraKey + "/RobotPoses", robotPoses.toArray(new Pose3d[0]));
      Logger.recordOutput(
          cameraKey + "/RobotPosesAccepted", robotPosesAccepted.toArray(new Pose3d[0]));
      Logger.recordOutput(
          cameraKey + "/RobotPosesRejected", robotPosesRejected.toArray(new Pose3d[0]));
      Logger.recordOutput(cameraKey + "/TagIds", inputs[cameraIndex].tagIds);
      Logger.recordOutput(cameraKey + "/TagCount", lastTagCount);
      Logger.recordOutput(cameraKey + "/IsMultiTag", lastTagCount > 1);
      Logger.recordOutput(cameraKey + "/RejectionReason", lastRejectionReason);
      Logger.recordOutput(cameraKey + "/Ambiguity", lastAmbiguity);
      Logger.recordOutput(cameraKey + "/AverageTagDistance", lastAverageTagDistance);
      Logger.recordOutput(cameraKey + "/LinearStdDev", lastLinearStdDev);
      Logger.recordOutput(cameraKey + "/AngularStdDev", lastAngularStdDev);
      Logger.recordOutput(cameraKey + "/LatencySeconds", inputs[cameraIndex].latencySeconds);
      Logger.recordOutput(cameraKey + "/HasCalibration", inputs[cameraIndex].hasCalibration);
      allTagPoses.addAll(tagPoses);
      allRobotPoses.addAll(robotPoses);
      allRobotPosesAccepted.addAll(robotPosesAccepted);
      allRobotPosesRejected.addAll(robotPosesRejected);
    }

    // Log summary data
    Logger.recordOutput("Vision/Summary/TagPoses", allTagPoses.toArray(new Pose3d[0]));
    Logger.recordOutput("Vision/Summary/RobotPoses", allRobotPoses.toArray(new Pose3d[0]));
    Logger.recordOutput(
        "Vision/Summary/RobotPosesAccepted", allRobotPosesAccepted.toArray(new Pose3d[0]));
    Logger.recordOutput(
        "Vision/Summary/RobotPosesRejected", allRobotPosesRejected.toArray(new Pose3d[0]));
    Logger.recordOutput("Vision/Summary/AcceptedObservationCount", allRobotPosesAccepted.size());
    Logger.recordOutput("Vision/Summary/RejectedObservationCount", allRobotPosesRejected.size());

    LoggedTracer.record("Vision");
  }

  @FunctionalInterface
  public static interface VisionConsumer {
    public void accept(
        Pose2d visionRobotPoseMeters,
        double timestampSeconds,
        Matrix<N3, N1> visionMeasurementStdDevs);
  }
}
