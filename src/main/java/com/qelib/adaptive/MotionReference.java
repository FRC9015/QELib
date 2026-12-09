package com.qelib.adaptive;

/** Immutable nominal motion. A production Choreo adapter should delegate to its pinned sampler. */
public interface MotionReference {
    /** Finite duration in seconds. */
    double durationSeconds();

    /** Return a sample at nominal time; implementations must document out-of-range behavior. */
    ReferenceSample sample(double timeSeconds);
}
