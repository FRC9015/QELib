package com.qelib.adaptive;

import com.fasterxml.jackson.databind.ObjectMapper;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Reproducible diagnostic trace from the production follower and the test plant. This is a runnable
 * demonstration, not an additional JUnit test or a full-swerve/contact simulation. Run after
 * compiling tests: java -cp 'build/classes:.deps/*' com.qelib.adaptive.SimulationTraceRunner output.json
 */
public final class SimulationTraceRunner {
  private static final double DT = 0.02;

  private SimulationTraceRunner() {}

  public static void main(String[] args) throws Exception {
    if (args.length != 1) {
      throw new IllegalArgumentException("Pass exactly one output JSON path");
    }
    Map<String, Object> document = new LinkedHashMap<>();
    document.put("model", "Independent acceleration-bounded holonomic chassis; ideal observations except the explicit blind-slip case. No swerve modules, motor current, field-contact solver, or obstacle planner.");
    document.put("controllerStepSeconds", DT);
    document.put("plantSubstepSeconds", 0.005);
    document.put("reference", "4 m straight rest-to-rest minimum-jerk motion, nominal duration 5 s");
    document.put("sampleConvention", "Truth and estimate are measured at the start of a controller cycle; reference and command are the output for that cycle. Summary uses final plant truth after the cycle.");
    document.put("scenarios", List.of(run(false), run(true)));
    Path destination = Path.of(args[0]).toAbsolutePath();
    Files.createDirectories(destination.getParent());
    new ObjectMapper().writerWithDefaultPrettyPrinter().writeValue(destination.toFile(), document);
    System.out.println(destination);
  }

  private static Map<String, Object> run(boolean blindSlip) {
    MotionReference reference = TestMotionReferences.restToRest(4, 0, 0, 0, 5);
    var physicalPlant = new BoundedHolonomicPlant(reference.sample(0).pose());
    var encoderEstimatePlant = new BoundedHolonomicPlant(reference.sample(0).pose());
    var follower = GovernedHolonomicFollowerTest.controller(reference);
    follower.reset(reference.sample(0).pose(), new ChassisSpeeds());
    List<Map<String, Object>> samples = new ArrayList<>();
    GovernedHolonomicFollower.Output output = null;
    Pose2d estimate = reference.sample(0).pose();
    double minimumRateDuringBlock = 1;
    int tick;
    for (tick = 0; tick < 1500; tick++) {
      double wallTime = tick * DT;
      boolean blocked = tick >= 60 && (blindSlip || tick < 110);
      physicalPlant.setTranslationBlocked(blocked);
      BoundedHolonomicPlant sensorSource = blindSlip ? encoderEstimatePlant : physicalPlant;
      estimate = sensorSource.truePose();
      output = follower.update(estimate, sensorSource.measuredRobotSpeeds(), DT, 1);
      Map<String, Object> sample = new LinkedHashMap<>();
      sample.put("wallTimeSeconds", wallTime);
      sample.put("trueXMetres", physicalPlant.truePose().getX());
      sample.put("estimatedXMetres", estimate.getX());
      sample.put("referenceXMetres", output.governedReference().pose().getX());
      sample.put("virtualTimeSeconds", output.virtualTimeSeconds());
      sample.put("referenceRate", output.rate());
      sample.put("commandVxMetresPerSecond", output.robotRelativeSpeeds().vxMetersPerSecond);
      sample.put("physicallyBlocked", blocked);
      samples.add(sample);
      if (blocked && output.virtualTimeSeconds() < reference.durationSeconds()) {
        minimumRateDuringBlock = Math.min(minimumRateDuringBlock, output.rate());
      }
      physicalPlant.step(output.robotRelativeSpeeds(), DT);
      encoderEstimatePlant.step(output.robotRelativeSpeeds(), DT);
      if (output.settled()) break;
    }
    Pose2d goal = reference.sample(reference.durationSeconds()).pose();
    Map<String, Object> summary = new LinkedHashMap<>();
    summary.put("settledAccordingToController", output.settled());
    summary.put("elapsedWallSeconds", (Math.min(tick, 1499) + 1) * DT);
    summary.put("finalTrueXMetres", physicalPlant.truePose().getX());
    summary.put("finalEstimatedXMetres", estimate.getX());
    summary.put("finalTrueErrorMetres", physicalPlant.truePose().getTranslation().getDistance(goal.getTranslation()));
    summary.put("finalEstimatedErrorMetres", estimate.getTranslation().getDistance(goal.getTranslation()));
    summary.put("minimumReferenceRateWhileBlockedBeforeTerminal", minimumRateDuringBlock);
    Map<String, Object> scenario = new LinkedHashMap<>();
    scenario.put("name", blindSlip ? "blind_slip_negative_control" : "observed_one_second_blockage");
    scenario.put("description", blindSlip
        ? "Physical translation is blocked from 1.20 s onward; deliberately incorrect wheel-based observations follow an unblocked ghost plant. A reported success with large true error demonstrates the localization limitation."
        : "Physical translation is blocked from 1.20 to 2.20 s. The follower observes ideal actual pose/speed. No external pause signal is supplied; its position error slows reference progression.");
    scenario.put("blockStartSeconds", 1.2);
    scenario.put("blockEndSeconds", blindSlip ? null : 2.2);
    scenario.put("summary", summary);
    scenario.put("samples", samples);
    return scenario;
  }
}
