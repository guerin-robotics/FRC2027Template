// Copyright (c) 2025-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.lib.util;

import frc.robot.Constants;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.*;

/** Rotates red-authored Center/Red field coordinates by 180 degrees for blue. */
public class AllianceFlipUtil {

  /** Alliance snapshot for this loop. Null means unknown or HAL disabled. */
  private static Alliance cachedAlliance;

  /**
   * Call once at the top of {@code robotPeriodic()} to snapshot the current alliance. Every
   * subsequent {@link #shouldFlip()} call in the same loop returns the cached value for free.
   */
  public static void refresh() {
    cachedAlliance = Constants.disableHAL ? null : MatchState.getAlliance().orElse(null);
  }

  public static double applyX(double x) {
    return shouldFlip() ? -x : x;
  }

  public static double applyY(double y) {
    return shouldFlip() ? -y : y;
  }

  public static Translation2d apply(Translation2d translation) {
    return new Translation2d(applyX(translation.getX()), applyY(translation.getY()));
  }

  public static Rotation2d apply(Rotation2d rotation) {
    return shouldFlip() ? rotation.rotateBy(Rotation2d.PI) : rotation;
  }

  public static Pose2d apply(Pose2d pose) {
    return shouldFlip()
        ? new Pose2d(apply(pose.getTranslation()), apply(pose.getRotation()))
        : pose;
  }

  public static Translation3d apply(Translation3d translation) {
    return new Translation3d(
        applyX(translation.getX()), applyY(translation.getY()), translation.getZ());
  }

  public static Rotation3d apply(Rotation3d rotation) {
    return shouldFlip() ? rotation.rotateBy(new Rotation3d(0.0, 0.0, Math.PI)) : rotation;
  }

  public static Pose3d apply(Pose3d pose) {
    return shouldFlip()
        ? new Pose3d(apply(pose.getTranslation()), apply(pose.getRotation()))
        : pose;
  }

  /** Returns true for blue. Red and an unknown alliance use the authored coordinates. */
  public static boolean shouldFlip() {
    return cachedAlliance == Alliance.BLUE;
  }

  /** Returns true for red, which is the alliance that flips BLine paths. */
  public static boolean isRedAlliance() {
    return cachedAlliance == Alliance.RED;
  }

  /** Returns whether this loop has a Driver Station alliance. */
  public static boolean hasAlliance() {
    return cachedAlliance != null;
  }
}
