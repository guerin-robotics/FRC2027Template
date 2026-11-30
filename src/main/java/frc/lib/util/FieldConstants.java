// Copyright (c) 2025-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.lib.util;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Units;

/**
 * Field dimensions and AprilTag poses in Center/Red: origin at midfield, +X toward blue, +Y to the
 * left from the red wall, and counterclockwise-positive heading. Author game geometry from the red
 * perspective. Vision uses this same centered layout.
 *
 * <p><b>Start-of-season checklist:</b>
 *
 * <ol>
 *   <li>Update {@code SEASON_FIELD} to the new season's {@link Fields} value. Everything else here
 *       derives from it.
 *   <li>Add game-element geometry (goals, scoring zones, staging marks) as nested static classes
 *       below, following the 2026 pattern: dimensions first, then reference points derived from tag
 *       poses so the numbers stay tied to the official layout.
 * </ol>
 *
 * <p>The 2026 version of this file carried Hub, Tower, Trench, Bump, Depot and Outpost geometry
 * plus vertical/horizontal field lines. All of it was removed for the template — see git history in
 * the Rebuilt2026 repo if you want the shape of those definitions as a reference.
 */
public class FieldConstants {
  private static final Fields SEASON_FIELD = Fields.FRC_2026_REBUILT_WELDED;

  /** Loads a fresh layout in the field's native frame for generating simulated camera results. */
  public static Field loadNativeField() {
    return Field.loadField(SEASON_FIELD);
  }

  /**
   * The official AprilTag layout for the current season.
   *
   * <p>TODO(2027): change this to the 2027 layout as soon as WPILib ships it. Until then this loads
   * the 2026 Rebuilt welded field, so any pose estimate produced by this template is against the
   * 2026 field.
   */
  public static final Field aprilTagLayout = loadNativeField();

  /** Number of tags in the layout. */
  public static final int aprilTagCount = aprilTagLayout.getTags().size();

  /** Printed width of one AprilTag, in meters. */
  public static final double aprilTagWidth = Units.inchesToMeters(6.5);

  /** Field length along the X axis (red wall to blue wall), in meters. */
  public static final double fieldLength = aprilTagLayout.getFieldLength();

  /** Field width along the Y axis, in meters. */
  public static final double fieldWidth = aprilTagLayout.getFieldWidth();

  public static final double halfLength = fieldLength / 2.0;
  public static final double halfWidth = fieldWidth / 2.0;

  static {
    // TODO(2027 field): Check the shipped Field's origin first. Delete this shift once it is
    // already Center/Red, since applying it to centered tag poses would double-transform them.
    aprilTagLayout.setOrigin(
        new Pose3d(
            new Translation3d(halfLength, halfWidth, 0.0), new Rotation3d(0.0, 0.0, Math.PI)));
  }

  /** Useful reference lines. Extend with game-specific lines as the field is revealed. */
  public static class LinesVertical {
    /** Midfield, along the X axis. */
    public static final double center = 0.0;
  }

  /** Useful reference lines. Extend with game-specific lines as the field is revealed. */
  public static class LinesHorizontal {
    /** Midfield, along the Y axis. */
    public static final double center = 0.0;
  }
}
