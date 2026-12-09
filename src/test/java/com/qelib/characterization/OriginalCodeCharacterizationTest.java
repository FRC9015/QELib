package com.qelib.characterization;

import static org.junit.jupiter.api.Assertions.*;

import com.fasterxml.jackson.databind.ObjectMapper;
import com.qelib.ChoreoTrajectoryDTO;
import com.qelib.FollowSpatialTrajectoryCommand;
import com.qelib.SpatialAutoBuilder;
import com.qelib.SpatialSwerveFollower;
import com.qelib.SpatialTrajectory;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.HashMap;
import java.util.Map;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;

/**
 * Characterization of the uploaded, unmodified source. A passing test here can deliberately mean
 * that a known bug was reproduced. These tests are NOT acceptance tests for a repaired library.
 * Keep this class separate from the adaptive controller acceptance tests.
 */
@DisplayName("Original uploaded code: known-behavior characterization, including reproduced defects")
class OriginalCodeCharacterizationTest {
  @AfterEach
  void clearBuilderState() {
    SpatialAutoBuilder.configure(Pose2d::new, unused -> {}, new HashMap<>(), 0, 0, 0);
  }

  private static ChoreoTrajectoryDTO dto(double... xs) {
    ChoreoTrajectoryDTO dto = new ChoreoTrajectoryDTO();
    dto.trajectory = new ChoreoTrajectoryDTO.TrajectoryData();
    dto.trajectory.samples = new ChoreoTrajectoryDTO.Sample[xs.length];
    for (int i = 0; i < xs.length; i++) {
      var sample = new ChoreoTrajectoryDTO.Sample();
      sample.timestamp = i;
      sample.x = xs[i];
      dto.trajectory.samples[i] = sample;
    }
    return dto;
  }

  private static SpatialSwerveFollower follower(double translationKp) {
    return new SpatialSwerveFollower(new PIDController(translationKp, 0, 0),
        new PIDController(translationKp, 0, 0), new PIDController(2, 0, 0), 0.1);
  }

  @Test
  void emptyTrajectoryReturnsZeroThenCompletionCrashes_knownDefect() {
    var empty = new SpatialTrajectory(dto());
    var follower = follower(1);
    assertEquals(0, follower.calculate(new Pose2d(), empty).vxMetersPerSecond, 0);
    assertThrows(IndexOutOfBoundsException.class, () -> follower.isFinished(new Pose2d(), empty));
  }

  @Test
  void matchingTranslationCanFinishWithWrongHeading_knownDefect() {
    var trajectory = new SpatialTrajectory(dto(0, 1));
    var follower = follower(1);
    Pose2d wrongHeading = new Pose2d(1, 0, Rotation2d.fromDegrees(90));
    follower.calculate(wrongHeading, trajectory);
    assertTrue(follower.isFinished(wrongHeading, trajectory),
        "Original completion checks translation but ignores a 90 degree heading error");
  }

  @Test
  void rotationOnlyPathCannotAdvanceNearestTranslationIndex_knownDefect() {
    ChoreoTrajectoryDTO dto = dto(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    for (int i = 0; i < dto.trajectory.samples.length; i++) {
      dto.trajectory.samples[i].heading = i * Math.PI / (dto.trajectory.samples.length - 1);
    }
    var trajectory = new SpatialTrajectory(dto);
    var follower = follower(1);
    var finalPose = new Pose2d(0, 0, Rotation2d.fromRadians(Math.PI));
    for (int i = 0; i < 100; i++) follower.calculate(finalPose, trajectory);
    assertFalse(follower.isFinished(finalPose, trajectory),
        "Identical XY values tie, leaving closestIndex at zero forever");
  }

  @Test
  void lookaheadFeedbackExceedsNominalFeedforwardSpeed_knownDefect() {
    double[] xs = new double[30];
    for (int i = 0; i < xs.length; i++) xs[i] = i * 0.02;
    var dto = dto(xs);
    for (var sample : dto.trajectory.samples) sample.velocityX = 1;
    ChassisSpeeds output = follower(2).calculate(new Pose2d(), new SpatialTrajectory(dto));
    assertEquals(1.32, output.vxMetersPerSecond, 1e-9);
    assertTrue(output.vxMetersPerSecond > 1);
  }

  @Test
  void backwardShoveLeavesReferenceAhead_knownDefect() {
    double[] xs = new double[100];
    for (int i = 0; i < xs.length; i++) xs[i] = i * 0.1;
    var trajectory = new SpatialTrajectory(dto(xs));
    var follower = follower(1);
    follower.calculate(new Pose2d(2, 0, new Rotation2d()), trajectory);
    ChassisSpeeds output = follower.calculate(new Pose2d(0.5, 0, new Rotation2d()), trajectory);
    assertEquals(2.3, output.vxMetersPerSecond, 1e-9,
        "The nearest allowed point remains x=2; lookahead is x=2.8, despite actual x=0.5");
  }

  @Test
  void fieldToRobotConversionHasCorrectSign_existingBehavior() {
    var dto = dto(0, 1);
    for (var sample : dto.trajectory.samples) sample.velocityX = 1;
    var controller = new SpatialSwerveFollower(new PIDController(0, 0, 0),
        new PIDController(0, 0, 0), new PIDController(0, 0, 0), 0.1);
    var speeds = controller.calculate(new Pose2d(0, 0, Rotation2d.fromDegrees(90)),
        new SpatialTrajectory(dto));
    assertEquals(0, speeds.vxMetersPerSecond, 1e-9);
    assertEquals(-1, speeds.vyMetersPerSecond, 1e-9);
  }

  @Test
  void markerBetweenSamplesUsesEarlierPose_knownDefect() {
    var dto = dto(0, 2, 4);
    var event = new ChoreoTrajectoryDTO.Event();
    event.timestamp = 0.5;
    event.name = "intake";
    dto.events = new ChoreoTrajectoryDTO.Event[] {event};
    var trajectory = new SpatialTrajectory(dto);
    assertEquals(0, trajectory.markers.get(0).triggerPose.getX(), 0);
    assertNotEquals(1, trajectory.markers.get(0).triggerPose.getX());
  }

  @Test
  void markerBeforeStartMapsToFinalPose_knownDefect() {
    var dto = dto(0, 2, 4);
    var event = new ChoreoTrajectoryDTO.Event();
    event.timestamp = -0.1;
    event.name = "intake";
    dto.events = new ChoreoTrajectoryDTO.Event[] {event};
    assertEquals(4, new SpatialTrajectory(dto).markers.get(0).triggerPose.getX(), 0);
  }

  @Test
  void nestedEventSchemaSilentlyDefaultsTimestampToZero_knownDefect() throws Exception {
    String json = """
        {"name":"example","version":1,"trajectory":{"samples":[
          {"t":0,"x":0,"y":0,"heading":0,"vx":0,"vy":0,"omega":0},
          {"t":1,"x":2,"y":0,"heading":0,"vx":0,"vy":0,"omega":0}]},
         "events":[{"name":"intake","from":{"targetTimestamp":0.5,"offset":{"val":0}}}]}
        """;
    // This is an adversarial schema fixture, not a claim to represent every Choreo release.
    var parsed = new ObjectMapper().readValue(json, ChoreoTrajectoryDTO.class);
    assertEquals(0, parsed.events[0].timestamp, 0,
        "JsonIgnoreProperties accepts unknown nested event metadata and leaves t at zero");
  }

  @Test
  void trajectoryAcceptsNonFiniteGeometry_knownDefect() {
    var trajectory = new SpatialTrajectory(dto(0, Double.NaN));
    assertTrue(Double.isNaN(trajectory.states.get(1).pose.getX()));
  }

  @Test
  void commandHasNoDrivetrainRequirement_knownDefect() {
    var command = new FollowSpatialTrajectoryCommand(new SpatialTrajectory(dto(0, 1)),
        Pose2d::new, unused -> {}, follower(1), Map.of());
    assertTrue(command.getRequirements().isEmpty());
  }

  @Test
  void markerCanBeMissedBetweenSamples_knownDefect() {
    var trajectory = new SpatialTrajectory(dto(0, 1, 2));
    trajectory.markers.add(new SpatialTrajectory.SpatialMarker(new Pose2d(1, 0, new Rotation2d()), "event"));
    var pose = new AtomicReference<>(new Pose2d(0.75, 0, new Rotation2d()));
    var command = new FollowSpatialTrajectoryCommand(trajectory, pose::get, unused -> {},
        follower(1), Map.of());
    command.initialize();
    command.execute();
    pose.set(new Pose2d(1.25, 0, new Rotation2d()));
    command.execute();
    assertFalse(trajectory.markers.get(0).triggered);
  }

  @Test
  void initializingAnotherCommandClearsSharedMarkerState_knownDefect() {
    var trajectory = new SpatialTrajectory(dto(0, 1, 2));
    trajectory.markers.add(new SpatialTrajectory.SpatialMarker(new Pose2d(), "event"));
    var first = new FollowSpatialTrajectoryCommand(trajectory, Pose2d::new, unused -> {}, follower(1), Map.of());
    var second = new FollowSpatialTrajectoryCommand(trajectory, Pose2d::new, unused -> {}, follower(1), Map.of());
    first.initialize();
    first.execute();
    assertTrue(trajectory.markers.get(0).triggered);
    second.initialize();
    assertFalse(trajectory.markers.get(0).triggered);
  }

  @Test
  void commandEndRequestsZeroSpeeds_existingBehavior() {
    var output = new AtomicReference<>(new ChassisSpeeds(1, 2, 3));
    var command = new FollowSpatialTrajectoryCommand(new SpatialTrajectory(dto(0, 1)),
        Pose2d::new, output::set, follower(1), Map.of());
    command.end(true);
    assertEquals(0, output.get().vxMetersPerSecond, 0);
    assertEquals(0, output.get().vyMetersPerSecond, 0);
    assertEquals(0, output.get().omegaRadiansPerSecond, 0);
  }

  @Test
  void builderRetainsMutableCallerEventMap_knownDefect() {
    var callerMap = new HashMap<String, edu.wpi.first.wpilibj2.command.Command>();
    SpatialAutoBuilder.configure(Pose2d::new, unused -> {}, callerMap, 1, 1, 1);
    assertSame(callerMap, SpatialAutoBuilder.globalEventMap);
  }

  @Test
  void builderAcceptsNullEventMapUntilAddEventCrashes_knownDefect() {
    SpatialAutoBuilder.configure(Pose2d::new, unused -> {}, null, 1, 1, 1);
    assertThrows(NullPointerException.class, () -> SpatialAutoBuilder.addEvent("event", null));
  }
}
