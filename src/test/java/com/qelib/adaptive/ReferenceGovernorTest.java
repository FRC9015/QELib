package com.qelib.adaptive;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

class ReferenceGovernorTest {
  static ReferenceGovernor.Config config() {
    return new ReferenceGovernor.Config(0.15, 0.60, 0.10, 0.50, 2.0, 4.0, 0.05);
  }

  @Test
  void rateAndClockRampFromRestWithTrapezoidIntegration() {
    var governor = new ReferenceGovernor(config());
    governor.reset();
    double previousRate = 0;
    double expectedTime = 0;
    for (int i = 0; i < 100; i++) {
      var result = governor.step(0.02, 0, 0, 1);
      expectedTime += 0.5 * (previousRate + result.rate()) * 0.02;
      assertTrue(result.rate() >= 0 && result.rate() <= 1);
      assertTrue(result.rate() - previousRate <= 2 * 0.02 + 1e-12);
      assertEquals(expectedTime, result.virtualTimeSeconds(), 1e-12);
      assertEquals((result.rate() - previousRate) / 0.02, result.rateDerivative(), 1e-10);
      previousRate = result.rate();
    }
    assertEquals(1, governor.rate(), 1e-12);
  }

  @Test
  void sustainedLargeErrorDeceleratesVirtualClockToZero() {
    var governor = new ReferenceGovernor(config());
    for (int i = 0; i < 50; i++) governor.step(0.02, 0, 0, 1);
    double previousRate = governor.rate();
    for (int i = 0; i < 20; i++) {
      var result = governor.step(0.02, 1, 0, 1);
      assertTrue(result.rate() <= previousRate + 1e-12);
      assertTrue(previousRate - result.rate() <= 4 * 0.02 + 1e-12);
      previousRate = result.rate();
    }
    assertEquals(0, governor.rate(), 1e-12);
    double paused = governor.virtualTimeSeconds();
    for (int i = 0; i < 100; i++) governor.step(0.02, 1, 0, 1);
    assertEquals(paused, governor.virtualTimeSeconds(), 1e-12);
  }

  @Test
  void externalCapCanPauseThenResumeFromRest() {
    var governor = new ReferenceGovernor(config());
    for (int i = 0; i < 50; i++) governor.step(0.02, 0, 0, 0);
    assertEquals(0, governor.virtualTimeSeconds(), 0);
    for (int i = 0; i < 100; i++) governor.step(0.02, 0, 0, 0.4);
    assertEquals(0.4, governor.rate(), 1e-12);
    assertTrue(governor.virtualTimeSeconds() > 0);
  }

  @Test
  void headingErrorAlsoConstrainsProgressEvenWhenTranslationMatches() {
    var governor = new ReferenceGovernor(config());
    for (int i = 0; i < 50; i++) governor.step(0.02, 0, -0.8, 1);
    assertEquals(0, governor.virtualTimeSeconds(), 0);
    assertEquals(0, governor.rate(), 0);
  }

  @Test
  void resetClearsHistory() {
    var governor = new ReferenceGovernor(config());
    for (int i = 0; i < 20; i++) governor.step(0.02, 0, 0, 1);
    governor.reset();
    assertEquals(0, governor.rate(), 0);
    assertEquals(0, governor.virtualTimeSeconds(), 0);
  }

  @Test
  void invalidInputsAreRejectedBeforeChangingState() {
    var governor = new ReferenceGovernor(config());
    governor.step(0.02, 0, 0, 1);
    double originalTime = governor.virtualTimeSeconds();
    assertThrows(IllegalArgumentException.class, () -> governor.step(0, 0, 0, 1));
    assertThrows(IllegalArgumentException.class, () -> governor.step(-0.02, 0, 0, 1));
    assertThrows(IllegalArgumentException.class, () -> governor.step(0.051, 0, 0, 1));
    assertThrows(IllegalArgumentException.class, () -> governor.step(Double.NaN, 0, 0, 1));
    assertThrows(IllegalArgumentException.class, () -> governor.step(0.02, Double.NaN, 0, 1));
    assertThrows(IllegalArgumentException.class, () -> governor.step(0.02, -0.1, 0, 1));
    assertThrows(IllegalArgumentException.class, () -> governor.step(0.02, 0, Double.POSITIVE_INFINITY, 1));
    assertThrows(IllegalArgumentException.class, () -> governor.step(0.02, 0, 0, -0.01));
    assertThrows(IllegalArgumentException.class, () -> governor.step(0.02, 0, 0, 1.01));
    assertEquals(originalTime, governor.virtualTimeSeconds(), 0);
  }
}
