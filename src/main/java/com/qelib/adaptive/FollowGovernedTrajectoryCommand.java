package com.qelib.adaptive;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Minimal WPILib lifecycle adapter for the evaluated stop-at-end follower.
 * Uses an injected monotonic seconds clock, a real-time deadline and explicit subsystem ownership.
 * A false motion permit terminates this run and REQUESTS zero robot-relative velocity. Physical
 * braking and obstacle supervision belong below/above this adapter, respectively.
 * Does not implement route replacement, motor limits, event command ownership or alliance flipping.
 */
public final class FollowGovernedTrajectoryCommand extends Command {
    public enum Outcome { NOT_STARTED, RUNNING, SUCCEEDED, INTERRUPTED, TIMED_OUT, INHIBITED, INVALID_INPUT }

    private final GovernedHolonomicFollower follower;
    private final Supplier<Pose2d> pose;
    private final Supplier<ChassisSpeeds> measuredRobotSpeeds;
    private final Consumer<ChassisSpeeds> outputRobotSpeeds;
    private final DoubleSupplier clock;
    private final BooleanSupplier motionPermitted;
    private final DoubleSupplier externalRateCap;
    private final double wallDeadlineSeconds;
    private Outcome outcome = Outcome.NOT_STARTED;
    private String failureReason = "";
    private double startTime;
    private double lastTime;
    private GovernedHolonomicFollower.Output lastOutput;

    public FollowGovernedTrajectoryCommand(GovernedHolonomicFollower follower,
            Supplier<Pose2d> pose, Supplier<ChassisSpeeds> measuredRobotSpeeds,
            Consumer<ChassisSpeeds> outputRobotSpeeds, DoubleSupplier clock,
            BooleanSupplier motionPermitted, double wallDeadlineSeconds,
            Subsystem... requirements) {
        this(follower, pose, measuredRobotSpeeds, outputRobotSpeeds, clock,
                motionPermitted, () -> 1.0, wallDeadlineSeconds, requirements);
    }

    /**
     * The optional external cap supplies a target clock rate in [0, 1] on each control update.
     * Feedback remains active during a clock hold. Withdraw motion permission to end the command.
     */
    public FollowGovernedTrajectoryCommand(GovernedHolonomicFollower follower,
            Supplier<Pose2d> pose, Supplier<ChassisSpeeds> measuredRobotSpeeds,
            Consumer<ChassisSpeeds> outputRobotSpeeds, DoubleSupplier clock,
            BooleanSupplier motionPermitted, DoubleSupplier externalRateCap,
            double wallDeadlineSeconds, Subsystem... requirements) {
        this.follower = Objects.requireNonNull(follower, "follower");
        this.pose = Objects.requireNonNull(pose, "pose");
        this.measuredRobotSpeeds = Objects.requireNonNull(measuredRobotSpeeds, "measuredRobotSpeeds");
        this.outputRobotSpeeds = Objects.requireNonNull(outputRobotSpeeds, "outputRobotSpeeds");
        this.clock = Objects.requireNonNull(clock, "clock");
        this.motionPermitted = Objects.requireNonNull(motionPermitted, "motionPermitted");
        this.externalRateCap = Objects.requireNonNull(externalRateCap, "externalRateCap");
        ReferenceGovernor.requirePositive(wallDeadlineSeconds, "wallDeadlineSeconds");
        this.wallDeadlineSeconds = wallDeadlineSeconds;
        if (requirements == null || requirements.length == 0) {
            throw new IllegalArgumentException("A drivetrain subsystem requirement is mandatory");
        }
        for (Subsystem requirement : requirements) Objects.requireNonNull(requirement, "requirement");
        addRequirements(requirements);
    }

    @Override
    public void initialize() {
        outcome = Outcome.RUNNING;
        failureReason = "";
        lastOutput = null;
        try {
            startTime = clock.getAsDouble();
            ReferenceGovernor.requireFinite(startTime, "clock");
            lastTime = startTime;
            follower.reset(pose.get(), measuredRobotSpeeds.get());
        } catch (IllegalArgumentException | IllegalStateException | NullPointerException exception) {
            failInput(exception);
        }
    }

    @Override
    public void execute() {
        if (outcome != Outcome.RUNNING) return;
        if (!motionPermitted.getAsBoolean()) {
            stop(Outcome.INHIBITED);
            return;
        }
        try {
            double now = clock.getAsDouble();
            ReferenceGovernor.requireFinite(now, "clock");
            if (now < lastTime) throw new IllegalArgumentException("Clock moved backward");
            if (now - startTime >= wallDeadlineSeconds) {
                stop(Outcome.TIMED_OUT);
                return;
            }
            double dt = now - lastTime;
            if (dt == 0.0) return; // initialize and execute can happen at the same scheduler time.
            lastTime = now;
            lastOutput = follower.update(
                    pose.get(), measuredRobotSpeeds.get(), dt, externalRateCap.getAsDouble());
        } catch (IllegalArgumentException | IllegalStateException | NullPointerException exception) {
            failInput(exception);
            return;
        }
        outputRobotSpeeds.accept(lastOutput.robotRelativeSpeeds());
        if (lastOutput.settled()) outcome = Outcome.SUCCEEDED;
    }

    @Override
    public boolean isFinished() {
        return outcome != Outcome.NOT_STARTED && outcome != Outcome.RUNNING;
    }

    @Override
    public void end(boolean interrupted) {
        if (interrupted && outcome == Outcome.RUNNING) outcome = Outcome.INTERRUPTED;
        outputRobotSpeeds.accept(new ChassisSpeeds());
    }

    public Outcome outcome() { return outcome; }
    public String failureReason() { return failureReason; }
    public GovernedHolonomicFollower.Output lastOutput() { return lastOutput; }

    private void failInput(RuntimeException exception) {
        failureReason = exception.toString();
        stop(Outcome.INVALID_INPUT);
    }

    private void stop(Outcome result) {
        outcome = result;
        outputRobotSpeeds.accept(new ChassisSpeeds());
    }
}
