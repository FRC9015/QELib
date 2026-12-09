package com.qelib.adaptive;

import static org.junit.jupiter.api.Assertions.*;

import java.util.Arrays;
import java.util.Random;
import org.junit.jupiter.api.Test;

class CurrentBudgetAllocatorTest {
    @Test
    void preservesRequestsWhenBudgetIsSufficientAndReturnsFreshArray() {
        double[] requests = {25.0, 10.0, 5.0, 0.0};
        double[] tolerances = {1.0, 5.0, 10.0, 5.0};
        double[] allocated = CurrentBudgetAllocator.allocate(requests, tolerances, 40.0);
        assertArrayEquals(requests, allocated, 0.0);
        assertNotSame(requests, allocated);
        assertArrayEquals(requests,
                CurrentBudgetAllocator.allocate(requests, tolerances, 100.0), 0.0);
    }

    @Test
    void matchesSleipnirReferenceProblem() {
        // Independent analytic KKT solution: mu = (45 - 40) / (1 + 25 + 100).
        double mu = 5.0 / 126.0;
        assertArrayEquals(new double[] {30.0 - mu, 10.0 - 25.0 * mu, 5.0 - 100.0 * mu, 0.0},
                CurrentBudgetAllocator.allocate(
                        new double[] {30.0, 10.0, 5.0, 0.0},
                        new double[] {1.0, 5.0, 10.0, 5.0}, 40.0),
                1e-11);
    }

    @Test
    void clipsLowPriorityRequestAtZero() {
        assertArrayEquals(new double[] {10.0, 0.0},
                CurrentBudgetAllocator.allocate(new double[] {20.0, 1.0}, new double[] {1.0, 10.0}, 10.0),
                1e-12);
    }

    @Test
    void equalTolerancesGiveEqualDeficitsUntilARequestBecomesInactive() {
        assertArrayEquals(new double[] {8.5, 3.5, 0.0},
                CurrentBudgetAllocator.allocate(
                        new double[] {10.0, 5.0, 1.0}, new double[] {2.0, 2.0, 2.0}, 12.0),
                1e-12);
    }

    @Test
    void supportsZeroBudgetZeroRequestsAndEmptyArrays() {
        assertArrayEquals(new double[] {0.0, 0.0}, CurrentBudgetAllocator.allocate(
                new double[] {3.0, 5.0}, new double[] {1.0, 1.0}, 0.0), 0.0);
        assertArrayEquals(new double[] {0.0, 0.0}, CurrentBudgetAllocator.allocate(
                new double[] {0.0, 0.0}, new double[] {1.0, 1.0}, 10.0), 0.0);
        assertEquals(0, CurrentBudgetAllocator.allocate(new double[0], new double[0], 10.0).length);
    }

    @Test
    void aTinyBudgetIsNotLostToSubtractionFromALargeRequest() {
        assertArrayEquals(new double[] {1e-200}, CurrentBudgetAllocator.allocate(
                new double[] {100.0}, new double[] {1.0}, 1e-200), 1e-212);
        assertArrayEquals(new double[] {5e-201, 5e-201}, CurrentBudgetAllocator.allocate(
                new double[] {100.0, 100.0}, new double[] {1.0, 1.0}, 1e-200), 1e-212);
    }

    @Test
    void commonToleranceScalingDoesNotChangePriorityEvenAtTinyOrHugeScales() {
        double[] requests = {30.0, 10.0, 5.0};
        double[] expected = CurrentBudgetAllocator.allocate(requests, new double[] {1.0, 5.0, 10.0}, 40.0);
        assertArrayEquals(expected, CurrentBudgetAllocator.allocate(
                requests, new double[] {1e-250, 5e-250, 1e-249}, 40.0), 1e-11);
        assertArrayEquals(expected, CurrentBudgetAllocator.allocate(
                requests, new double[] {1e250, 5e250, 1e251}, 40.0), 1e-11);
    }

    @Test
    void normalizesRequestsBeforeSummationToAvoidOverflow() {
        double[] result = CurrentBudgetAllocator.allocate(
                new double[] {1e308, 1e308}, new double[] {1.0, 1.0}, 1e308);
        assertArrayEquals(new double[] {5e307, 5e307}, result, 1e295);
        assertTrue(Arrays.stream(result).allMatch(Double::isFinite));
    }

    @Test
    void supportsWideButDefinedPriorityRange() {
        double[] result = CurrentBudgetAllocator.allocate(
                new double[] {10.0, 10.0}, new double[] {1e-6, 1.0}, 5.0);
        assertArrayEquals(new double[] {5.0, 0.0}, result, 1e-11);
    }

    @Test
    void rejectsUndefinedNumericalDomainsRatherThanSilentlyUnderflowing() {
        assertThrows(IllegalArgumentException.class, () -> CurrentBudgetAllocator.allocate(
                new double[] {1.0, 1.0}, new double[] {1e-20, 1.0}, 1.0));
        assertThrows(IllegalArgumentException.class, () -> CurrentBudgetAllocator.allocate(
                new double[] {1e300}, new double[] {1.0}, 1e-300));
        assertThrows(IllegalArgumentException.class, () -> CurrentBudgetAllocator.allocate(
                new double[] {1e300, 1e-300}, new double[] {1.0, 1.0}, 1.0));
    }

    @Test
    void validatesNullsLengthsNonfiniteValuesAndSignsEvenForZeroBudget() {
        assertThrows(NullPointerException.class,
                () -> CurrentBudgetAllocator.allocate(null, new double[0], 0.0));
        assertThrows(NullPointerException.class,
                () -> CurrentBudgetAllocator.allocate(new double[0], null, 0.0));
        assertThrows(IllegalArgumentException.class,
                () -> CurrentBudgetAllocator.allocate(new double[] {1.0}, new double[0], 0.0));
        for (double bad : new double[] {-1.0, Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            assertThrows(IllegalArgumentException.class, () -> CurrentBudgetAllocator.allocate(
                    new double[] {bad}, new double[] {1.0}, 0.0));
            assertThrows(IllegalArgumentException.class, () -> CurrentBudgetAllocator.allocate(
                    new double[] {1.0}, new double[] {1.0}, bad));
            assertThrows(IllegalArgumentException.class, () -> CurrentBudgetAllocator.allocate(
                    new double[] {1.0}, new double[] {bad}, 0.0));
        }
        assertThrows(IllegalArgumentException.class, () -> CurrentBudgetAllocator.allocate(
                new double[] {1.0}, new double[] {0.0}, 0.0));
    }

    @Test
    void doesNotMutateInputs() {
        double[] requests = {10.0, 20.0, 30.0};
        double[] tolerances = {3.0, 2.0, 1.0};
        double[] requestCopy = requests.clone();
        double[] toleranceCopy = tolerances.clone();
        CurrentBudgetAllocator.allocate(requests, tolerances, 25.0);
        assertArrayEquals(requestCopy, requests, 0.0);
        assertArrayEquals(toleranceCopy, tolerances, 0.0);
    }

    @Test
    void deterministicRandomizedCasesSatisfyBudgetBoundsAndKktOptimality() {
        Random random = new Random(0x51454C4942L);
        for (int iteration = 0; iteration < 1000; iteration++) {
            int size = 1 + random.nextInt(12);
            double[] requests = new double[size];
            double[] tolerances = new double[size];
            for (int i = 0; i < size; i++) {
                requests[i] = random.nextDouble() < 0.15 ? 0.0 : random.nextDouble() * 100.0;
                tolerances[i] = 0.25 + random.nextDouble() * 10.0;
            }
            double total = Arrays.stream(requests).sum();
            double budget = random.nextDouble() * (total + 1.0);
            double[] x = CurrentBudgetAllocator.allocate(requests, tolerances, budget);
            assertArrayEquals(x, CurrentBudgetAllocator.allocate(requests, tolerances, budget), 0.0);
            assertEquals(Math.min(total, budget), Arrays.stream(x).sum(), 1e-9,
                    "Budget conservation at iteration " + iteration);
            double multiplier = Double.NaN;
            for (int i = 0; i < size; i++) {
                assertTrue(Double.isFinite(x[i]) && x[i] >= 0.0 && x[i] <= requests[i],
                        "Allocation bounds at iteration " + iteration);
                if (x[i] > 1e-9) {
                    double candidate = (requests[i] - x[i]) / (tolerances[i] * tolerances[i]);
                    if (Double.isNaN(multiplier)) {
                        multiplier = candidate;
                    } else {
                        assertEquals(multiplier, candidate, 1e-8,
                                "Equal marginal cost among active requests");
                    }
                }
            }
            if (!Double.isNaN(multiplier)) {
                assertTrue(multiplier >= -1e-10);
                for (int i = 0; i < size; i++) {
                    if (x[i] <= 1e-9) {
                        assertTrue(requests[i] / (tolerances[i] * tolerances[i]) <= multiplier + 1e-8,
                                "Inactive request satisfies KKT inequality");
                    }
                }
            }
        }
    }

    @Test
    void increasingBudgetNeverReducesAnAllocation() {
        Random random = new Random(872961L);
        for (int iteration = 0; iteration < 100; iteration++) {
            double[] requests = {random.nextDouble() * 30.0, random.nextDouble() * 30.0,
                    random.nextDouble() * 30.0};
            double[] tolerances = {0.5 + random.nextDouble(), 0.5 + random.nextDouble(),
                    0.5 + random.nextDouble()};
            double total = Arrays.stream(requests).sum();
            double[] previous = new double[3];
            for (int step = 0; step <= 20; step++) {
                double[] next = CurrentBudgetAllocator.allocate(requests, tolerances, total * step / 20.0);
                for (int i = 0; i < 3; i++) {
                    assertTrue(next[i] + 1e-10 >= previous[i]);
                }
                previous = next;
            }
        }
    }

    @Test
    void permutingRequestsOnlyPermutesTheAnswer() {
        double[] first = CurrentBudgetAllocator.allocate(
                new double[] {11.0, 23.0, 7.0}, new double[] {3.0, 0.5, 4.0}, 18.0);
        double[] permuted = CurrentBudgetAllocator.allocate(
                new double[] {7.0, 11.0, 23.0}, new double[] {4.0, 3.0, 0.5}, 18.0);
        assertArrayEquals(new double[] {first[2], first[0], first[1]}, permuted, 1e-11);
    }
}
