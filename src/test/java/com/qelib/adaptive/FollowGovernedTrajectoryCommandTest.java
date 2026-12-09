package com.qelib.adaptive;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.DoubleSupplier;
import org.junit.jupiter.api.Test;

/** Direct lifecycle tests use an injected clock and do not start HAL or a scheduler. */
class FollowGovernedTrajectoryCommandTest {
  private static final class Fixture {
    final double[] now = {0};
    final boolean[] permitted = {true};
    final AtomicReference<Pose2d> pose = new AtomicReference<>(new Pose2d());
    final AtomicReference<ChassisSpeeds> measured = new AtomicReference<>(new ChassisSpeeds());
    final AtomicReference<ChassisSpeeds> output = new AtomicReference<>(new ChassisSpeeds());
    final Subsystem drivetrain = new Subsystem() {};
    final FollowGovernedTrajectoryCommand command;

    Fixture(double wallDeadlineSeconds) {
      this(wallDeadlineSeconds, TestMotionReferences.restToRest(2, 0, 0, 0, 3));
    }

    Fixture(double wallDeadlineSeconds, MotionReference reference) {
      command = new FollowGovernedTrajectoryCommand(GovernedHolonomicFollowerTest.controller(reference),
          pose::get, measured::get, output::set, () -> now[0], () -> permitted[0],
          wallDeadlineSeconds, drivetrain);
    }

    Fixture(DoubleSupplier rateCap) {
      var reference = TestMotionReferences.restToRest(2, 0, 0, 0, 3);
      command = new FollowGovernedTrajectoryCommand(GovernedHolonomicFollowerTest.controller(reference),
          pose::get, measured::get, output::set, () -> now[0], () -> permitted[0],
          rateCap, 10, drivetrain);
    }

    void step(double dt) {
      now[0] += dt;
      command.execute();
    }
  }

  private static void assertStopped(Fixture fixture) {
    assertEquals(0, fixture.output.get().vxMetersPerSecond, 0);
    assertEquals(0, fixture.output.get().vyMetersPerSecond, 0);
    assertEquals(0, fixture.output.get().omegaRadiansPerSecond, 0);
    assertTrue(fixture.command.isFinished());
  }

  @Test
  void drivetrainRequirementIsMandatoryAndRetained() {
    var fixture = new Fixture(10);
    assertEquals(1, fixture.command.getRequirements().size());
    assertTrue(fixture.command.getRequirements().contains(fixture.drivetrain));
    assertThrows(IllegalArgumentException.class,
        () -> new FollowGovernedTrajectoryCommand(
            GovernedHolonomicFollowerTest.controller(TestMotionReferences.restToRest(2, 0, 0, 0, 3)),
            Pose2d::new, ChassisSpeeds::new, ignored -> {}, () -> 0, () -> true, 10));
  }

  @Test
  void firstExecutionAtInitializationTimeDoesNotFailForZeroDt() {
    var fixture = new Fixture(10);
    assertEquals(FollowGovernedTrajectoryCommand.Outcome.NOT_STARTED, fixture.command.outcome());
    assertFalse(fixture.command.isFinished());
    fixture.command.initialize();
    fixture.command.execute();
    assertEquals(FollowGovernedTrajectoryCommand.Outcome.RUNNING, fixture.command.outcome());
    assertNull(fixture.command.lastOutput());
    fixture.step(0.02);
    assertNotNull(fixture.command.lastOutput());
  }

  @Test
  void deadlineUsesWallTimeEvenWhenReferenceCannotAdvance() {
    var fixture = new Fixture(0.5);
    // A large observed tracking error keeps the virtual reference rate at zero.
    fixture.pose.set(new Pose2d(10, 0, new Rotation2d()));
    fixture.command.initialize();
    for (int i = 0; i < 24; i++) fixture.step(0.02);
    assertEquals(0, fixture.command.lastOutput().virtualTimeSeconds(), 0);
    assertFalse(fixture.command.isFinished());
    fixture.step(0.021);
    assertEquals(FollowGovernedTrajectoryCommand.Outcome.TIMED_OUT, fixture.command.outcome());
    assertStopped(fixture);
  }

  @Test
  void loopOverrunRequestsStopWithReason() {
    var fixture = new Fixture(10);
    fixture.command.initialize();
    fixture.step(0.02);
    fixture.step(0.10);
    assertEquals(FollowGovernedTrajectoryCommand.Outcome.INVALID_INPUT, fixture.command.outcome());
    assertFalse(fixture.command.failureReason().isBlank());
    assertStopped(fixture);
  }

  @Test
  void backwardClockRequestsStop() {
    var fixture = new Fixture(10);
    fixture.command.initialize();
    fixture.step(0.02);
    fixture.step(-0.01);
    assertEquals(FollowGovernedTrajectoryCommand.Outcome.INVALID_INPUT, fixture.command.outcome());
    assertTrue(fixture.command.failureReason().contains("Clock moved backward"));
    assertStopped(fixture);
  }

  @Test
  void invalidInitialStateRequestsStop() {
    var fixture = new Fixture(10);
    fixture.pose.set(new Pose2d(Double.NaN, 0, new Rotation2d()));
    fixture.command.initialize();
    assertEquals(FollowGovernedTrajectoryCommand.Outcome.INVALID_INPUT, fixture.command.outcome());
    assertStopped(fixture);
  }

  @Test
  void invalidMeasuredSpeedDuringExecutionRequestsStop() {
    var fixture = new Fixture(10);
    fixture.command.initialize();
    fixture.step(0.02);
    fixture.measured.set(new ChassisSpeeds(0, Double.POSITIVE_INFINITY, 0));
    fixture.step(0.02);
    assertEquals(FollowGovernedTrajectoryCommand.Outcome.INVALID_INPUT, fixture.command.outcome());
    assertStopped(fixture);
  }

  @Test
  void withdrawingMotionPermitTerminatesRatherThanOnlyFreezingClock() {
    var fixture = new Fixture(10);
    fixture.command.initialize();
    fixture.step(0.02);
    fixture.permitted[0] = false;
    fixture.step(0.02);
    assertEquals(FollowGovernedTrajectoryCommand.Outcome.INHIBITED, fixture.command.outcome());
    assertStopped(fixture);
    fixture.permitted[0] = true;
    fixture.step(0.02);
    assertEquals(FollowGovernedTrajectoryCommand.Outcome.INHIBITED, fixture.command.outcome());
  }

  @Test
  void externalCapHoldsThenReleasesClockWithoutEndingRun() {
    double[] cap = {0.0};
    var fixture = new Fixture(() -> cap[0]);
    fixture.command.initialize();
    fixture.step(0.02);
    assertEquals(0.0, fixture.command.lastOutput().virtualTimeSeconds(), 0.0);
    assertFalse(fixture.command.isFinished());
    cap[0] = 1.0;
    fixture.step(0.02);
    assertTrue(fixture.command.lastOutput().virtualTimeSeconds() > 0.0);
  }

  @Test
  void invalidExternalCapRequestsStop() {
    var fixture = new Fixture(() -> Double.NaN);
    fixture.command.initialize();
    fixture.step(0.02);
    assertEquals(FollowGovernedTrajectoryCommand.Outcome.INVALID_INPUT, fixture.command.outcome());
    assertStopped(fixture);
  }

  @Test
  void cancellationRequestsZeroAndReinitializationStartsNewRun() {
    var fixture = new Fixture(10);
    fixture.command.initialize();
    for (int i = 0; i < 10; i++) fixture.step(0.02);
    double firstPhase = fixture.command.lastOutput().virtualTimeSeconds();
    fixture.command.end(true);
    assertEquals(FollowGovernedTrajectoryCommand.Outcome.INTERRUPTED, fixture.command.outcome());
    assertStopped(fixture);
    fixture.command.initialize();
    assertFalse(fixture.command.isFinished());
    fixture.step(0.02);
    assertEquals(FollowGovernedTrajectoryCommand.Outcome.RUNNING, fixture.command.outcome());
    assertTrue(fixture.command.lastOutput().virtualTimeSeconds() < firstPhase);
    assertEquals("", fixture.command.failureReason());
  }

  @Test
  void normalCompletionHasSucceededOutcomeAndZeroOutput() {
    MotionReference reference = TestMotionReferences.restToRest(0.1, 0, 0, 0, 0.4);
    var fixture = new Fixture(10, reference);
    fixture.command.initialize();
    for (int i = 0; i < 300 && !fixture.command.isFinished(); i++) {
      fixture.step(0.02);
      var out = fixture.command.lastOutput();
      if (out != null) fixture.pose.set(reference.sample(out.virtualTimeSeconds()).pose());
    }
    assertEquals(FollowGovernedTrajectoryCommand.Outcome.SUCCEEDED, fixture.command.outcome());
    fixture.command.end(false);
    assertStopped(fixture);
  }
}
