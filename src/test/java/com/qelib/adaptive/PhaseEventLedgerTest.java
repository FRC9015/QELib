package com.qelib.adaptive;

import static org.junit.jupiter.api.Assertions.*;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

class PhaseEventLedgerTest {
    private static PhaseEventLedger.Marker marker(String id, double time) {
        return new PhaseEventLedger.Marker(id, "intake", time);
    }

    @Test
    void crossingTriggersEvenWhenNoControlTickLandsOnTheTimestamp() {
        var a = marker("a", .01);
        var b = marker("b", .03);
        var ledger = new PhaseEventLedger(List.of(a, b));
        assertTrue(ledger.advanceTo(0).isEmpty());
        assertEquals(List.of(a, b), ledger.advanceTo(.04));
        assertTrue(ledger.advanceTo(.04).isEmpty());
        assertTrue(ledger.advanceTo(10).isEmpty());
    }

    @Test
    void timeZeroAndEqualTimeEventsHaveDeterministicOrder() {
        var zero = marker("start", 0);
        var a = marker("a", 1);
        var b = marker("b", 1);
        var ledger = new PhaseEventLedger(List.of(a, zero, b));
        assertEquals(List.of(zero), ledger.advanceTo(0));
        assertEquals(List.of(a, b), ledger.advanceTo(1));
    }

    @Test
    void twoRunsDoNotShareMutableTriggeredFlags() {
        var marker = marker("only", .2);
        var source = new ArrayList<>(List.of(marker));
        var first = new PhaseEventLedger(source);
        var second = new PhaseEventLedger(source);
        source.clear();
        assertEquals(List.of(marker), first.advanceTo(.3));
        assertEquals(List.of(marker), second.advanceTo(.3));
        first.reset();
        assertEquals(List.of(marker), first.advanceTo(.3));
    }

    @Test
    void rejectsInvalidMarkerDefinitionsAndReferenceRewind() {
        assertThrows(IllegalArgumentException.class, () -> new PhaseEventLedger.Marker("", "x", 0));
        assertThrows(IllegalArgumentException.class, () -> marker("a", -1));
        assertThrows(IllegalArgumentException.class, () -> marker("a", Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> new PhaseEventLedger(List.of(marker("same", 0), marker("same", 1))));
        var ledger = new PhaseEventLedger(List.of(marker("a", 2)));
        ledger.advanceTo(1);
        assertThrows(IllegalArgumentException.class, () -> ledger.advanceTo(.5));
        assertThrows(IllegalArgumentException.class, () -> ledger.advanceTo(Double.POSITIVE_INFINITY));
        assertEquals(1, ledger.advanceTo(2).size());
    }
}
