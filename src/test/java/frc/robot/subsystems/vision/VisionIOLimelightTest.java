package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.util.FieldConstants;
import frc.robot.subsystems.vision.io.VisionIO.PoseObservation;
import frc.robot.subsystems.vision.io.VisionIO.PoseObservationType;
import frc.robot.subsystems.vision.io.VisionIO.VisionIOInputs;
import frc.robot.subsystems.vision.io.VisionIOLimelight;
import java.io.ByteArrayOutputStream;
import java.io.DataOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.networktables.NetworkTableInstance;

/** Feeds real Limelight messages through NetworkTables into {@link VisionIOLimelight}. */
class VisionIOLimelightTest {
  /** One metre from the blue corner on both axes, facing the red wall. */
  private static final List<Double> NEAR_BLUE_CORNER = List.of(1.0, 1.0, 0.0, 0.0, 0.0, 0.0);

  @Test
  void convertsBlueOriginPosesAndHeadingToCenterRed() throws IOException {
    var table = NetworkTableInstance.getDefault().getTable("limelight-frame-test");
    try (var heading =
        table.getDoubleArrayTopic("robot_orientation_set").subscribe(new double[0])) {
      var inputs = read("limelight-frame-test", 0.1, 2.0);

      assertTrue(inputs.connected);
      assertEquals(2, inputs.poseObservations.length);
      assertEquals(PoseObservationType.MEGATAG_1, inputs.poseObservations[0].type());
      assertEquals(0.1, inputs.poseObservations[0].ambiguity(), 1e-9);
      assertEquals(PoseObservationType.MEGATAG_2, inputs.poseObservations[1].type());
      assertEquals(0.0, inputs.poseObservations[1].ambiguity(), 1e-9);
      for (PoseObservation observation : inputs.poseObservations) {
        // The blue wall is at +X in Center/Red, and facing red is a heading of 180 degrees.
        assertEquals(FieldConstants.halfLength - 1.0, observation.pose().getX(), 1e-6);
        assertEquals(FieldConstants.halfWidth - 1.0, observation.pose().getY(), 1e-6);
        assertEquals(-1.0, observation.pose().getRotation().toRotation2d().getCos(), 1e-6);
      }
      // The robot reports 180 degrees in Center/Red, which is 0 in Limelight's blue-origin frame.
      assertEquals(1.0, Math.cos(Math.toRadians(heading.get()[0])), 1e-6);
    }
  }

  @Test
  void dropsFramesWhoseMetadataWouldPassTheFilters() throws IOException {
    // NaN ambiguity compares false against any limit, and zero distance means unlimited trust.
    assertEquals(0, read("limelight-nan-test", Double.NaN, 2.0).poseObservations.length);
    assertEquals(0, read("limelight-zero-test", 0.1, 0.0).poseObservations.length);
  }

  @Test
  void ordersFramesByCaptureTime() throws IOException {
    // The second frame arrives later but was captured about 190 ms earlier.
    var observations =
        read("limelight-order-test", frame(0.1, 2.0, 10.0), frame(0.1, 3.0, 200.0))
            .poseObservations;
    assertEquals(4, observations.length);
    assertEquals(3.0, observations[0].averageTagDistance(), 1e-9);
    assertEquals(2.0, observations[3].averageTagDistance(), 1e-9);
    // MegaTag 1 stays ahead of MegaTag 2 within a frame.
    assertEquals(PoseObservationType.MEGATAG_1, observations[0].type());
    assertEquals(PoseObservationType.MEGATAG_2, observations[1].type());
  }

  private static VisionIOInputs read(String name, double ambiguity, double distance)
      throws IOException {
    return read(name, frame(ambiguity, distance, 10.0));
  }

  private static byte[] frame(double ambiguity, double distance, double captureLatencyMillis)
      throws IOException {
    return pack(
        Map.of(
            "v", 1.0,
            "tl", 10.0,
            "cl", captureLatencyMillis,
            "botpose_wpiblue", NEAR_BLUE_CORNER,
            "botpose_orb_wpiblue", NEAR_BLUE_CORNER,
            "botpose_avgdist", distance,
            "Fiducial", List.of(Map.of("fID", 1.0, "fielded", 1.0, "ambig", ambiguity))));
  }

  private static VisionIOInputs read(String name, byte[]... frames) {
    assertTrue(HAL.initialize());
    var io = new VisionIOLimelight(name, new Transform3d(), () -> Rotation2d.PI);
    try (var publisher =
        NetworkTableInstance.getDefault()
            .getTable(name)
            .getRawTopic("results_msgpack")
            .publish("msgpack")) {
      for (byte[] frame : frames) {
        publisher.set(frame);
      }
      var inputs = new VisionIOInputs();
      io.updateInputs(inputs);
      return inputs;
    }
  }

  /** Just enough MessagePack for a Limelight frame: small maps, small arrays and doubles. */
  private static byte[] pack(Object value) throws IOException {
    var bytes = new ByteArrayOutputStream();
    var out = new DataOutputStream(bytes);
    if (value instanceof Map<?, ?> map) {
      out.write(0x80 | map.size());
      for (var entry : map.entrySet()) {
        byte[] key = entry.getKey().toString().getBytes(StandardCharsets.UTF_8);
        out.write(0xa0 | key.length);
        out.write(key);
        out.write(pack(entry.getValue()));
      }
    } else if (value instanceof List<?> list) {
      out.write(0x90 | list.size());
      for (var element : list) {
        out.write(pack(element));
      }
    } else {
      out.write(0xcb);
      out.writeDouble((Double) value);
    }
    return bytes.toByteArray();
  }
}
