// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.vision;

import static org.wpilib.math.util.Units.inchesToMeters;

import frc.lib.util.FieldConstants;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Transform3d;

public class VisionConstants {
  // AprilTag layout — single source of truth lives in FieldConstants.
  public static Field aprilTagLayout = FieldConstants.aprilTagLayout;

  // ---- Cameras ----
  //
  // One entry per camera. This list is the only place the camera count lives: RobotContainer
  // builds one VisionIO per entry in every mode (REAL, SIM, REPLAY), so replay always gets one IO
  // per logged camera. Keep cameraStdDevFactors below the same length.
  //
  // TODO(2027): rename these to match the names configured on each coprocessor, and delete any
  // cameras the 2027 robot does not have.
  //
  // robotToCamera is the transform from robot center (X forward, Y left, Z up) to the camera,
  // plus rotation (roll, pitch, yaw). Note that in WPILib a camera tilted UPWARD has a NEGATIVE
  // pitch.
  //
  // TODO(2027): MEASURE THE TRANSFORMS ON THE REAL ROBOT. They are identity placeholders. Vision
  // pose estimates are garbage until these are correct - a 1 inch error in camera position is a
  // 1 inch error in every pose estimate that camera produces, and a 1° yaw error grows with tag
  // distance.

  /** One camera: its coprocessor name and where it sits on the robot. */
  public record Camera(String name, Transform3d robotToCamera) {}

  public static final List<Camera> CAMERAS =
      List.of(
          new Camera("camera0", new Transform3d()),
          new Camera("camera1", new Transform3d()),
          new Camera("camera2", new Transform3d()),
          new Camera("camera3", new Transform3d()));

  // ---- Filtering thresholds ----
  //
  // These were tuned against real 2026 match logs and are the main thing this file
  // carries forward. They are geometry-independent, so they are good starting values
  // for 2027. Re-validate them against 2027 logs before trusting them at competition.

  // Single-tag ambiguity above this is rejected (multi-tag is always trusted).
  // Log analysis of 2026 State q30/e3 showed accepted single-tag solves with
  // ambiguity 0.33–0.37 that were 3.3–3.4 m wrong (wrong PnP solution).
  public static double maxAmbiguity = 0.35;

  // Estimated pose Z (height) must be below this to be realistic
  public static double maxZError = 2;

  // Not below the floor
  public static double floorError = inchesToMeters(6);

  // Tags farther than this are unreliable — reject the observation entirely.
  // At long range, small pixel errors become large pose errors.
  public static double maxDistanceMeters = 8.0;

  // Stricter distance limit for SINGLE-tag observations only. Every
  // catastrophic accepted pose in the 2026 State/Worlds logs (2.5–9.6 m wrong,
  // including some with ambiguity ≈ 0) was a single-tag solve at ≥ 3.8 m.
  // Multi-tag solves at 4–6 m were never catastrophically wrong, so they
  // keep the looser maxDistanceMeters limit above.
  public static double maxSingleTagDistanceMeters = 4.0;

  // If the robot is spinning faster than this (rad/s), vision is unreliable
  // because motion blur and timestamp misalignment degrade the estimate.
  public static double maxAngularVelocityRadPerSec = 6.0;

  // Maximum pitch or roll (radians) allowed in an estimated pose.
  // A real robot on flat carpet should never be tilted more than ~10°.
  // Large pitch/roll in the estimate means the solve is wrong.
  public static double maxPitchRollRadians = Math.toRadians(25.0);

  // ---- Standard deviation baselines ----
  // For 1 meter distance and 1 tag. Automatically scaled by distance² / tagCount.
  public static double linearStdDevBaseline = 0.01; // Meters
  public static double angularStdDevBaseline = 0.03; // Radians

  // Extra multiplier applied to single-tag observations (tagCount == 1).
  // Single-tag PnP is inherently less constrained than multi-tag, so we
  // trust it less. This prevents a single ambiguous solve from yanking the
  // pose estimator.
  public static double singleTagStdDevMultiplier = 2.0;

  // Standard deviation multipliers for each camera
  // (Adjust to trust some cameras more than others)
  public static double[] cameraStdDevFactors =
      new double[] {
        1.0, // Camera 0
        1.0, // Camera 1
        1.0, // Camera 2
        1.0 // Camera 3
      };

  // Multipliers to apply for MegaTag 2 observations
  public static double linearStdDevMegatag2Factor = 0.5; // More stable than full 3D solve
  public static double angularStdDevMegatag2Factor =
      Double.POSITIVE_INFINITY; // No rotation data available

  // Logging
  static {
    for (int i = 0; i < CAMERAS.size(); i++) {
      Logger.recordOutput("Vision/Camera" + i + "/name", CAMERAS.get(i).name());
      Logger.recordOutput("Vision/Camera" + i + "/robot_position", CAMERAS.get(i).robotToCamera());
    }
  }
}
