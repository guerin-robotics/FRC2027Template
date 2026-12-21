package frc.robot.autos;

import static org.wpilib.math.util.UnitConversions.metersToInches;

import bline.path.Path;
import frc.robot.Constants;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;

/**
 * "Auto Preview" field widget: draws the selected auto's BLine paths exactly as they will run
 * (alliance flip, then Left/Right mirror), checks the robot is standing on the start pose, and
 * while the auto runs shows the active leg and the closest point on it. Logs and start checks use
 * Center/Red. The Field2d widget uses Elastic's Blue Wall coordinates.
 *
 * <p>The preview reloads whenever the selected auto, the alliance <b>or</b> the Left/Right side
 * changes. The alliance usually arrives late, from the FMS, after the drive team has already picked
 * the auto, so keying on the auto alone would show the wrong side of the field.
 *
 * <p>Only BLine routines registered with {@code BLineAutos.add(...)} have paths to draw. Others
 * show an empty preview.
 *
 * <p>Pass this to {@code BLineAutos.createBuilder}: BLine's logging consumers feed the live markers
 * through {@link #showActivePath} and {@link #showClosestPoint}.
 */
public final class AutoPreview {

  private final Field2d field = new Field2d();
  private final Function<String, Path> loadPath;

  /** The widget itself, for tests to inspect what was drawn. */
  public Field2d getField() {
    return field;
  }

  /** What the drawn preview was built from. Any difference means redraw. */
  private List<String> loadedNames = null;

  private boolean loadedFlip;
  private boolean loadedMirror;

  /** Authored start of the first leg, if any. */
  private Pose2d startPose = null;

  /** Only a waypoint at the start specifies the robot's reset heading. */
  private boolean startHeadingConstrained;

  public AutoPreview() {
    this(Path::new);
  }

  AutoPreview(Function<String, Path> loadPath) {
    this.loadPath = loadPath;
    publish();
  }

  /** Field2d is a TelemetryLoggable: it reaches the dashboard only when logged. */
  private void publish() {
    Telemetry.log("Auto Preview", field);
  }

  /** The leg FollowPath is running, converted to Center/Red by the logging consumer. */
  public void showActivePath(Translation2d[] translations) {
    field.getObject("activePath").setPoses(toPoses(translations));
    publish();
  }

  /** The closest point on the active segment to the robot, in Center/Red. */
  public void showClosestPoint(Pose2d pose) {
    field.getObject("closestPoint").setPose(BLineAutos.convertFieldFrame(pose));
    publish();
  }

  /**
   * Call every loop while disabled. Redraws if the selection changed, then logs how far the robot
   * is from the start pose.
   *
   * @param pathNames the selected routine's path files in order (empty if none)
   * @param flip whether the path will be flipped for red
   * @param mirror whether the path will be mirrored for the right side
   */
  public void update(List<String> pathNames, boolean flip, boolean mirror, Pose2d robotPose) {
    field.getObject("activePath").setPoses();
    field.getObject("closestPoint").setPoses();

    // Field compare, not a built string: this runs every disabled loop and must not allocate.
    if (!pathNames.equals(loadedNames) || flip != loadedFlip || mirror != loadedMirror) {
      loadedNames = pathNames;
      loadedFlip = flip;
      loadedMirror = mirror;
      load(pathNames, flip, mirror);
    }

    field.setRobotPose(BLineAutos.convertFieldFrame(robotPose));
    checkStartPose(robotPose);
    publish();
  }

  /** Call every loop during auto so the robot follows the path on the widget. */
  public void showRobot(Pose2d robotPose) {
    field.setRobotPose(BLineAutos.convertFieldFrame(robotPose));
    publish();
  }

  private void load(List<String> pathNames, boolean flip, boolean mirror) {
    field.getObject("path").setPoses();
    Logger.recordOutput("Auto/PreviewPath", new Pose2d[0]);
    startPose = null;
    startHeadingConstrained = false;
    if (pathNames.isEmpty()) {
      Logger.recordOutput("Auto/PreviewStatus", "No BLine path for the selected auto");
      return;
    }
    try {
      List<Pose2d> poses = new ArrayList<>();
      List<Pose2d> fieldPoses = new ArrayList<>();
      for (int i = 0; i < pathNames.size(); i++) {
        // Fresh copies, transformed in the same order FollowPath uses (flip, then mirror), so
        // the ones the follower runs are never touched.
        Path path = loadPath.apply(pathNames.get(i)).setFlipped(flip).setMirrored(mirror);
        for (Translation2d translation : path.getTranslations()) {
          poses.add(new Pose2d(BLineAutos.convertFieldFrame(translation), Rotation2d.ZERO));
          fieldPoses.add(new Pose2d(translation, Rotation2d.ZERO));
        }
        if (i == 0) {
          startPose = path.getAuthoredStartPose().map(BLineAutos::convertFieldFrame).orElse(null);
          startHeadingConstrained =
              startPose != null && path.getPathElements().getFirst() instanceof Path.Waypoint;
        }
      }
      field.getObject("path").setPoses(fieldPoses);
      Logger.recordOutput("Auto/PreviewPath", poses.toArray(Pose2d[]::new));
      if (startPose != null) {
        Logger.recordOutput("Auto/StartPose", startPose);
      }
      Logger.recordOutput("Auto/PreviewStatus", "Loaded " + pathNames.size() + " paths");
    } catch (RuntimeException e) {
      startPose = null;
      Logger.recordOutput("Auto/PreviewStatus", "Error loading " + pathNames + ": " + e);
    }
  }

  private void checkStartPose(Pose2d robotPose) {
    Logger.recordOutput("Auto/StartCheck/HasAuthoredStart", startPose != null);
    if (startPose == null) {
      Logger.recordOutput("Auto/StartCheck/DistanceInches", Double.NaN);
      Logger.recordOutput("Auto/StartCheck/RotationDiffDegrees", Double.NaN);
      Logger.recordOutput("Auto/StartCheck/PositionOK", false);
      Logger.recordOutput("Auto/StartCheck/RotationOK", false);
      return;
    }
    double distanceInches =
        metersToInches(robotPose.getTranslation().getDistance(startPose.getTranslation()));
    double rotationDegrees =
        startHeadingConstrained
            ? Math.abs(robotPose.getRotation().minus(startPose.getRotation()).getDegrees())
            : Double.NaN;
    Logger.recordOutput("Auto/StartCheck/DistanceInches", distanceInches);
    Logger.recordOutput("Auto/StartCheck/RotationDiffDegrees", rotationDegrees);
    Logger.recordOutput(
        "Auto/StartCheck/PositionOK",
        distanceInches <= Constants.Thresholds.START_POSE_POSITION_TOLERANCE_INCHES);
    Logger.recordOutput(
        "Auto/StartCheck/RotationOK",
        !startHeadingConstrained
            || rotationDegrees <= Constants.Thresholds.START_POSE_HEADING_TOLERANCE_DEGREES);
  }

  private static List<Pose2d> toPoses(Translation2d[] translations) {
    List<Pose2d> poses = new ArrayList<>();
    for (Translation2d t : translations) {
      poses.add(new Pose2d(BLineAutos.convertFieldFrame(t), Rotation2d.ZERO));
    }
    return poses;
  }
}
