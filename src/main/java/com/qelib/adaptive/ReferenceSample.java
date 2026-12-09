package com.qelib.adaptive;

import edu.wpi.first.math.geometry.Pose2d;
import java.util.Objects;

/**
 * A nominal trajectory sample. Translation and its derivatives are FIELD relative.
 * SI units: meters, seconds, radians. alpha is angular acceleration (not clock rate).
 * Module force feedforwards are deliberately absent: they must be recomputed after retiming.
 */
public record ReferenceSample(
        Pose2d pose, double vx, double vy, double omega,
        double ax, double ay, double alpha) {
    public ReferenceSample {
        Objects.requireNonNull(pose, "pose");
        for (double value : new double[] {
                pose.getX(), pose.getY(), pose.getRotation().getRadians(),
                vx, vy, omega, ax, ay, alpha}) {
            if (!Double.isFinite(value)) {
                throw new IllegalArgumentException("Reference samples must be finite");
            }
        }
    }
}
