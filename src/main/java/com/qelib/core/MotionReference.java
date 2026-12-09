package com.qelib.core;

/** Source-independent nominal motion: a generator or importer owns its sampling semantics. */
public interface MotionReference {
  double durationSeconds();
  MotionSample sample(double timeSeconds);
}
