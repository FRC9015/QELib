package com.qelib.adaptive;

import java.util.Arrays;
import java.util.Comparator;
import java.util.Objects;

/**
 * Allocates a nonnegative shared budget among nonnegative requests.
 *
 * <p>The mathematical objective is {@code sum((allocated[i] - requested[i])^2 /
 * tolerance[i]^2)}, with nonnegative allocations and a sum no greater than the
 * budget, to floating-point precision. A smaller tolerance gives a request more
 * priority. This is a same-unit allocation calculation only: it does not enforce
 * motor current, estimate battery voltage, or convert stator current into supply
 * current. Those tasks require separate hardware and electrical models.
 *
 * <p>Common scaling of the tolerances does not change the solution. To keep the
 * squared priority ratios numerically meaningful, tolerances may differ by at
 * most a factor of 1,000,000. Their absolute magnitudes may be very small or very
 * large. A constrained problem is rejected if normalizing a positive request or
 * budget by the largest request gives a value below 1e-280. This explicit numeric
 * domain avoids silently losing inputs to floating-point underflow.
 */
public final class CurrentBudgetAllocator {
    private static final double MIN_TOLERANCE_RATIO = 1e-6;
    private static final double MIN_NORMALIZED_CURRENT = 1e-280;

    private CurrentBudgetAllocator() {}

    /**
     * Returns a fresh allocation array without modifying either input array.
     *
     * @param requestsAmps finite nonnegative requests, in the same current domain
     * @param toleranceAmps finite positive error tolerances
     * @param totalBudgetAmps finite nonnegative shared budget
     * @return one nonnegative allocation per request
     * @throws NullPointerException if either array is null
     * @throws IllegalArgumentException for invalid lengths, values, or numeric scales
     */
    public static double[] allocate(
            double[] requestsAmps, double[] toleranceAmps, double totalBudgetAmps) {
        Objects.requireNonNull(requestsAmps, "requestsAmps");
        Objects.requireNonNull(toleranceAmps, "toleranceAmps");
        if (requestsAmps.length != toleranceAmps.length) {
            throw new IllegalArgumentException("Requests and tolerances must have equal lengths");
        }
        if (!Double.isFinite(totalBudgetAmps) || totalBudgetAmps < 0.0) {
            throw new IllegalArgumentException("Budget must be finite and nonnegative");
        }

        double largestRequest = 0.0;
        double largestTolerance = 0.0;
        for (int i = 0; i < requestsAmps.length; i++) {
            if (!Double.isFinite(requestsAmps[i]) || requestsAmps[i] < 0.0) {
                throw new IllegalArgumentException("Every request must be finite and nonnegative");
            }
            if (!Double.isFinite(toleranceAmps[i]) || toleranceAmps[i] <= 0.0) {
                throw new IllegalArgumentException("Every tolerance must be finite and positive");
            }
            largestRequest = Math.max(largestRequest, requestsAmps[i]);
            largestTolerance = Math.max(largestTolerance, toleranceAmps[i]);
        }
        for (double tolerance : toleranceAmps) {
            if (tolerance / largestTolerance < MIN_TOLERANCE_RATIO) {
                throw new IllegalArgumentException("Tolerance ratio exceeds supported 1,000,000:1");
            }
        }

        double[] result = new double[requestsAmps.length];
        if (totalBudgetAmps == 0.0 || largestRequest == 0.0) {
            return result;
        }

        // All normalized requests are <= 1, so their sum cannot overflow for a
        // realizable Java array, even when the sum of the amp-valued inputs would.
        double normalizedBudget = totalBudgetAmps / largestRequest;
        Sum requestSum = new Sum();
        for (double request : requestsAmps) {
            requestSum.add(request / largestRequest);
        }
        if (normalizedBudget >= requestSum.value()) {
            return requestsAmps.clone();
        }
        requireSupportedScale(normalizedBudget);

        Entry[] entries = new Entry[requestsAmps.length];
        for (int i = 0; i < requestsAmps.length; i++) {
            double request = requestsAmps[i] / largestRequest;
            if (requestsAmps[i] > 0.0) {
                requireSupportedScale(request);
            }
            double tolerance = toleranceAmps[i] / largestTolerance;
            double weight = tolerance * tolerance;
            entries[i] = new Entry(i, weight, request / weight);
        }
        Arrays.sort(entries, Comparator.comparingDouble(Entry::breakpoint).reversed());

        // A request becomes active when the common multiplier falls below its
        // request/weight breakpoint. Fill from the largest breakpoint downward.
        // Computing allocations above the smallest active breakpoint avoids
        // subtracting nearly equal large numbers when the budget is tiny.
        int active = 1;
        double level = entries[0].breakpoint();
        double baseline = 0.0;
        Sum activeWeights = new Sum();
        activeWeights.add(entries[0].weight());
        while (active < entries.length) {
            double nextLevel = entries[active].breakpoint();
            double needed = baseline + (level - nextLevel) * activeWeights.value();
            if (needed > normalizedBudget) {
                break;
            }
            baseline = needed;
            level = nextLevel;
            activeWeights.add(entries[active].weight());
            active++;
        }

        // Recompute rather than relying on the accumulated breakpoint descent.
        Sum baseSum = new Sum();
        for (int i = 0; i < active; i++) {
            Entry entry = entries[i];
            baseSum.add(entry.weight() * (entry.breakpoint() - level));
        }
        double extraLevel = Math.max(0.0, normalizedBudget - baseSum.value())
                / activeWeights.value();
        for (int i = 0; i < active; i++) {
            Entry entry = entries[i];
            double allocation = entry.weight()
                    * (entry.breakpoint() - level + extraLevel) * largestRequest;
            result[entry.index()] = Math.min(requestsAmps[entry.index()], Math.max(0.0, allocation));
        }

        // Bound positive roundoff on a tight budget. The final few ulps do not
        // represent additional electrical enforcement; hardware limits remain necessary.
        double remaining = totalBudgetAmps;
        for (int i = 0; i < result.length; i++) {
            result[i] = Math.min(result[i], Math.max(0.0, remaining));
            remaining -= result[i];
        }
        return result;
    }

    private static void requireSupportedScale(double value) {
        if (!Double.isFinite(value) || value < MIN_NORMALIZED_CURRENT) {
            throw new IllegalArgumentException("Current scales exceed the supported floating-point domain");
        }
    }

    private record Entry(int index, double weight, double breakpoint) {}

    /** Compensated summation for nonnegative terms. */
    private static final class Sum {
        private double sum;
        private double correction;

        void add(double value) {
            double adjusted = value - correction;
            double next = sum + adjusted;
            correction = (next - sum) - adjusted;
            sum = next;
        }

        double value() {
            return sum;
        }
    }
}
