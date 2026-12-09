package com.qelib.adaptive;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.Objects;

/**
 * Per-run, exactly-once marker delivery as an ordered reference phase crosses timestamps.
 * This is for optional phase-relative actions, NOT proof that a physical scoring objective was met.
 * A required action needs its own position/heading/mechanism gate in the mission supervisor.
 * Never feed a replacement trajectory's clock into the old trajectory's ledger.
 */
public final class PhaseEventLedger {
    public record Marker(String id, String eventName, double nominalTimeSeconds) {
        public Marker {
            if (Objects.requireNonNull(id, "id").isBlank()
                    || Objects.requireNonNull(eventName, "eventName").isBlank()) {
                throw new IllegalArgumentException("Marker id and name must be nonblank");
            }
            if (!Double.isFinite(nominalTimeSeconds) || nominalTimeSeconds < 0.0) {
                throw new IllegalArgumentException("Marker time must be finite and nonnegative");
            }
        }
    }

    private final List<Marker> ordered;
    private int next;
    private double lastPhase;

    public PhaseEventLedger(List<Marker> markers) {
        var sorted = new ArrayList<>(List.copyOf(markers));
        var ids = new HashSet<String>();
        for (Marker marker : sorted) {
            if (!ids.add(marker.id())) throw new IllegalArgumentException("Duplicate marker id: " + marker.id());
        }
        sorted.sort(Comparator.comparingDouble(Marker::nominalTimeSeconds));
        ordered = List.copyOf(sorted);
        reset();
    }

    public void reset() {
        next = 0;
        lastPhase = 0.0;
    }

    /** Includes time-zero markers on the first call; time may remain unchanged but cannot reverse. */
    public List<Marker> advanceTo(double nominalTimeSeconds) {
        if (!Double.isFinite(nominalTimeSeconds) || nominalTimeSeconds < lastPhase) {
            throw new IllegalArgumentException("Reference phase must be finite and nondecreasing");
        }
        var ready = new ArrayList<Marker>();
        while (next < ordered.size() && ordered.get(next).nominalTimeSeconds() <= nominalTimeSeconds) {
            ready.add(ordered.get(next++));
        }
        lastPhase = nominalTimeSeconds;
        return List.copyOf(ready);
    }
}
